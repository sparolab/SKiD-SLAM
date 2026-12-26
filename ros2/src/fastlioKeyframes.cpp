//
// SKiD-SLAM: FAST-LIO + SOLiD front end for one robot (frontend:=fastlio).
//
// Each robot runs SOLiD's FAST-LIO SLAM (thirdparty/SOLiD: FAST-LIO, ROS 2 branch of hku-mars/FAST_LIO,
// plus solid_node, which closes the robot's own loops with SOLiD + GICP + iSAM2). This node hands its
// keyframes to map fusion: it reads FAST-LIO's scans in the body frame and solid_node's loop-closed pose
// for every scan (solid/odometry), places a keyframe every `fastlio.keyframe_dist` m /
// `fastlio.keyframe_angle` rad, and publishes it as the CloudInfo mapOptmization would
// (<robot>/skid_slam/mapping/cloud_info: pose in initial_guess_*, keyframe index in imu_available).
//
// Intra-robot loops belong to solid_node here, so the loop constraints map fusion sends back on
// <robot>/<fusion>/loop_info are only counted; the odom->map transform (<robot>/<fusion>/trans_map) gives
// the pose in the global map (odometry_map).
//
// Clouds per keyframe: the SOLiD descriptor is taken from the keyframe's own scan, moved to the LiDAR
// origin (`fastlio.lidar_offset`, the LiDAR position in FAST-LIO's body frame) (cloud_deskewed); the
// registration cloud holds the scans of the last `fastlio.submap_dist` m of path in the keyframe's body
// frame (cloud_surface). With `fastlio.descriptor_ground_drop` >= 0 the descriptor scan is levelled on its
// RANSAC ground plane and the points within that height of the ground are dropped (InLiER-style), so the
// descriptor describes rocks and relief rather than the ground rings. Map fusion merges the registration clouds of neighbouring keyframes into a
// centered submap (mapfusion.registration.submap_keyframes).
//

#include "skid_slam/utility.hpp"
#include "skid_slam/core/stamp_pairer.hpp"
#include "skid_slam/msg/cloud_info.hpp"
#include "skid_slam/msg/context_info.hpp"

#include <gtsam/geometry/Pose3.h>
#include <Eigen/Eigenvalues>
#include <unordered_set>

#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <random>

using gtsam::Pose3;

namespace
{

Pose3 toPose3(const geometry_msgs::msg::Pose& p)
{
    return Pose3(gtsam::Rot3::Quaternion(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z),
                 gtsam::Point3(p.position.x, p.position.y, p.position.z));
}

geometry_msgs::msg::Pose toMsg(const Pose3& T)
{
    geometry_msgs::msg::Pose p;
    p.position.x = T.x(); p.position.y = T.y(); p.position.z = T.z();
    const auto q = T.rotation().toQuaternion();
    p.orientation.w = q.w(); p.orientation.x = q.x(); p.orientation.y = q.y(); p.orientation.z = q.z();
    return p;
}

pcl::PointCloud<PointType>::Ptr transformed(const pcl::PointCloud<PointType>& in, const Pose3& T)
{
    pcl::PointCloud<PointType>::Ptr out(new pcl::PointCloud<PointType>());
    out->reserve(in.size());
    const Eigen::Matrix4d M = T.matrix();
    for (const auto& p : in.points) {
        PointType q = p;
        q.x = M(0, 0) * p.x + M(0, 1) * p.y + M(0, 2) * p.z + M(0, 3);
        q.y = M(1, 0) * p.x + M(1, 1) * p.y + M(1, 2) * p.z + M(1, 3);
        q.z = M(2, 0) * p.x + M(2, 1) * p.y + M(2, 2) * p.z + M(2, 3);
        out->push_back(q);
    }
    return out;
}

// Ground plane of a scan in the LiDAR frame (RANSAC on near points below the sensor, least-squares refit):
// unit normal n (z up) and d with n.p + d = height above the ground. False if no plane was found.
bool fitGround(const pcl::PointCloud<PointType>& scan, Eigen::Vector3d& n, double& d)
{
    std::vector<Eigen::Vector3d> near;
    for (const auto& p : scan.points)
        if (std::hypot(p.x, p.y) < 15.0 && p.z < -1.0)
            near.emplace_back(p.x, p.y, p.z);
    if (near.size() < 50)
        return false;
    std::mt19937 rng(0);
    std::uniform_int_distribution<size_t> pick(0, near.size() - 1);
    size_t best = 0;
    for (int it = 0; it < 200; ++it) {
        const Eigen::Vector3d a = near[pick(rng)], b = near[pick(rng)], c = near[pick(rng)];
        Eigen::Vector3d m = (b - a).cross(c - a);
        if (m.norm() < 1e-6)
            continue;
        m.normalize();
        if (m.z() < 0)
            m = -m;
        if (m.z() < 0.8)   // steeper than ~37 deg: not ground
            continue;
        const double dm = -m.dot(a);
        size_t count = 0;
        for (const auto& q : near)
            count += std::fabs(m.dot(q) + dm) < 0.15;
        if (count > best) { best = count; n = m; d = dm; }
    }
    if (best < 30)
        return false;
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    std::vector<Eigen::Vector3d> inl;
    for (const auto& q : near)
        if (std::fabs(n.dot(q) + d) < 0.15) { inl.push_back(q); mean += q; }
    mean /= static_cast<double>(inl.size());
    Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
    for (const auto& q : inl)
        cov += (q - mean) * (q - mean).transpose();
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);
    n = es.eigenvectors().col(0);
    if (n.z() < 0)
        n = -n;
    d = -n.dot(mean);
    return true;
}

// Descriptor scan without the ground (InLiER-style): level the scan on its ground plane (sensor stays at the
// origin) and keep the points more than `drop` m above the ground. Returns the scan unchanged without a plane.
pcl::PointCloud<PointType>::Ptr dropGround(const pcl::PointCloud<PointType>& scan, double drop)
{
    Eigen::Vector3d n;
    double d;
    pcl::PointCloud<PointType>::Ptr out(new pcl::PointCloud<PointType>());
    if (!fitGround(scan, n, d)) {
        *out = scan;
        return out;
    }
    const Eigen::Matrix3d R = Eigen::Quaterniond::FromTwoVectors(n, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    out->reserve(scan.size());
    for (const auto& p : scan.points) {
        const Eigen::Vector3d v(p.x, p.y, p.z);
        if (n.dot(v) + d <= drop)
            continue;
        const Eigen::Vector3d w = R * v;
        PointType q = p;
        q.x = w.x(); q.y = w.y(); q.z = w.z();
        out->push_back(q);
    }
    return out;
}


// Height of every point above a smooth curved ground surface (LiDAR frame, z up): 10th-percentile z per
// `cell` m cell, empty cells filled from their neighbours, box-smoothed (3 passes ~ Gaussian); cells more than
// 0.5 m above the surface (rocks) are replaced by it and the surface refitted. NaN outside the grid.
std::vector<float> surfaceHeight(const pcl::PointCloud<PointType>& scan, double R, double cell = 2.0)
{
    const int n = static_cast<int>(2 * R / cell);
    std::vector<std::vector<float>> zs(n * n);
    std::vector<int> idx(scan.size(), -1);
    for (size_t i = 0; i < scan.size(); ++i) {
        const int ix = static_cast<int>((scan.points[i].x + R) / cell), iy = static_cast<int>((scan.points[i].y + R) / cell);
        if (ix < 0 || iy < 0 || ix >= n || iy >= n) continue;
        idx[i] = iy * n + ix;
        zs[idx[i]].push_back(scan.points[i].z);
    }
    std::vector<float> G(n * n, NAN);
    for (int c = 0; c < n * n; ++c)
        if (zs[c].size() >= 1) {
            auto& v = zs[c];
            std::nth_element(v.begin(), v.begin() + v.size() / 10, v.end());
            G[c] = v[v.size() / 10];
        }
    const std::vector<float> known = G;
    std::vector<float> S(n * n);
    for (int iter = 0; iter < 3; ++iter) {
        std::vector<float> F = G;
        for (int pass = 0; pass < 2 * n; ++pass) {       // fill holes from neighbours
            bool any = false;
            std::vector<float> F2 = F;
            for (int y = 0; y < n; ++y)
                for (int x = 0; x < n; ++x) {
                    if (!std::isnan(F[y * n + x])) continue;
                    float sum = 0; int cnt = 0;
                    for (int dy = -1; dy <= 1; ++dy)
                        for (int dx = -1; dx <= 1; ++dx) {
                            const int xx = x + dx, yy = y + dy;
                            if (xx < 0 || yy < 0 || xx >= n || yy >= n || std::isnan(F[yy * n + xx])) continue;
                            sum += F[yy * n + xx]; ++cnt;
                        }
                    if (cnt) { F2[y * n + x] = sum / cnt; any = true; }
                }
            F.swap(F2);
            if (!any) break;
        }
        S = F;
        for (int pass = 0; pass < 3; ++pass) {           // 3x3 box blur x3
            std::vector<float> B(n * n);
            for (int y = 0; y < n; ++y)
                for (int x = 0; x < n; ++x) {
                    float sum = 0; int cnt = 0;
                    for (int dy = -1; dy <= 1; ++dy)
                        for (int dx = -1; dx <= 1; ++dx) {
                            const int xx = x + dx, yy = y + dy;
                            if (xx < 0 || yy < 0 || xx >= n || yy >= n || std::isnan(S[yy * n + xx])) continue;
                            sum += S[yy * n + xx]; ++cnt;
                        }
                    B[y * n + x] = cnt ? sum / cnt : NAN;
                }
            S.swap(B);
        }
        bool bump = false;
        for (int c = 0; c < n * n; ++c)
            if (!std::isnan(known[c]) && !std::isnan(G[c]) && G[c] - S[c] > 0.5) { G[c] = S[c]; bump = true; }
        if (!bump) break;
    }
    std::vector<float> h(scan.size(), NAN);
    for (size_t i = 0; i < scan.size(); ++i) {
        if (idx[i] < 0) continue;
        const int ix = idx[i] % n, iy = idx[i] / n;
        const float gx = (S[iy * n + std::min(ix + 1, n - 1)] - S[iy * n + std::max(ix - 1, 0)]) / (2 * cell);
        const float gy = (S[std::min(iy + 1, n - 1) * n + ix] - S[std::max(iy - 1, 0) * n + ix]) / (2 * cell);
        h[i] = (scan.points[i].z - S[idx[i]]) / std::sqrt(1 + gx * gx + gy * gy);
    }
    return h;
}

// Descriptor scan for SOLiD with height-above-ground bins: points more than `hmin` m above the curved ground
// surface, one per (range, height, azimuth) cell, with z re-encoded so that SOLiD's elevation angle in degrees
// equals the height above ground in metres (set solid fov_down / fov_up to the height range, e.g. 0.3 / 20).
// One point per cell turns SOLiD's counts into occupied-azimuth counts, which removes the beam density.
pcl::PointCloud<PointType>::Ptr surfaceDescriptor(const pcl::PointCloud<PointType>& scan, double R, double hmin,
                                                  double hmax, double range_cell, int height_bins, int azimuth_bins)
{
    const std::vector<float> h = surfaceHeight(scan, R);
    const double h_cell = (hmax - hmin) / height_bins;
    pcl::PointCloud<PointType>::Ptr out(new pcl::PointCloud<PointType>());
    std::unordered_set<long long> seen;
    for (size_t i = 0; i < scan.size(); ++i) {
        if (std::isnan(h[i]) || h[i] <= hmin) continue;
        const auto& p = scan.points[i];
        const double r = std::hypot(p.x, p.y);
        if (r < 1e-3 || r > R) continue;
        // Heights above hmax share SOLiD's top bin (as SOLiD clips them); capping also keeps tan() finite.
        const double hh = std::min<double>(h[i], hmax - 1e-3);
        const double az = std::atan2(p.y, p.x) + M_PI;
        // cells aligned with SOLiD's: range r / range_cell, height (h - hmin) / h_cell, azimuth 360 / azimuth_bins
        const long long key = (static_cast<long long>(r / range_cell) * 100000LL
                               + static_cast<long long>((hh - hmin) / h_cell) * 1000LL
                               + static_cast<long long>(az / (2 * M_PI) * azimuth_bins));
        if (!seen.insert(key).second) continue;
        PointType q = p;
        q.z = static_cast<float>(r * std::tan(hh * M_PI / 180.0));
        out->push_back(q);
    }
    return out;
}

}  // namespace

class FastlioKeyframes : public ParamServer
{
    struct Scan
    {
        double stamp;
        Pose3 odom;                              // loop-closed pose (robot map frame <- body)
        double path;                             // path length up to this scan [m]
        pcl::PointCloud<PointType>::Ptr cloud;   // body frame, downsampled
    };

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subOdom;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subCloud;
    rclcpp::Subscription<skid_slam::msg::ContextInfo>::SharedPtr subLoop;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subOdom2Map;

    rclcpp::Publisher<skid_slam::msg::CloudInfo>::SharedPtr pubCloudInfo;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubOdometryMap;  // corrected, global map frame
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPath;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubKeyframeCloud;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubMap;

    // parameters
    std::string odomTopicIn, cloudTopicIn;
    double kfDist, kfAngle, submapDist, scanVoxel, featureVoxel, cropRange, mapVoxel;
    Pose3 lidarInv;                               // LiDAR <- body
    double groundDrop;
    std::string descMode;
    double descRange;                            // < 0: keep the ground in the descriptor scan

    std::mutex mtx;
    skid_slam::StampPairer<sensor_msgs::msg::PointCloud2::SharedPtr, nav_msgs::msg::Odometry::SharedPtr> pairer;
    std::deque<Scan> recentScans;                 // scans of the last submapDist m
    double pathLength = 0.0;
    bool havePrevOdom = false;
    Pose3 prevOdom;

    // keyframes
    std::vector<Pose3> kfPose;                    // loop-closed pose at each keyframe (when it was made)
    std::vector<double> kfStamp;
    std::vector<pcl::PointCloud<PointType>::Ptr> kfCloud;  // registration cloud, body frame
    int loopsReceived = 0;

    bool haveOdom2Map = false;
    Pose3 odom2map;                               // global map <- this robot's odom frame

    template <typename T>
    T param(const std::string& name, const T& def)
    {
        return declare_parameter<T>(name, def);
    }

    // YAML numbers without a decimal point arrive as integers.
    double number(const std::string& name, double def)
    {
        rcl_interfaces::msg::ParameterDescriptor desc;
        desc.dynamic_typing = true;
        declare_parameter(name, rclcpp::ParameterValue(def), desc);
        const rclcpp::ParameterValue v = get_parameter(name).get_parameter_value();
        return v.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER ? static_cast<double>(v.get<int64_t>())
                                                                         : v.get<double>();
    }

public:
    FastlioKeyframes(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : ParamServer("skid_slam_fastlioKeyframes", options)
    {
        odomTopicIn  = param<std::string>("fastlio.odom_topic", "solid/odometry");
        cloudTopicIn = param<std::string>("fastlio.cloud_topic", "cloud_registered_body");
        kfDist       = number("fastlio.keyframe_dist", 2.0);
        kfAngle      = number("fastlio.keyframe_angle", 0.3);
        submapDist   = number("fastlio.submap_dist", 2.0);
        scanVoxel    = number("fastlio.scan_voxel", 0.2);
        featureVoxel = number("fastlio.feature_voxel", 0.4);
        cropRange    = number("fastlio.crop_range", 60.0);
        mapVoxel     = number("fastlio.map_voxel", 0.5);
        groundDrop   = number("fastlio.descriptor_ground_drop", -1.0);
        // descriptor_mode: scan (SOLiD on the scan, default) | surface_height (height above the curved ground,
        // see surfaceDescriptor; needs mapfusion.solid fov_down/fov_up = descriptor height range in m)
        descMode     = param<std::string>("fastlio.descriptor_mode", "scan");
        descRange    = number("fastlio.descriptor_range", 80.0);
        const auto offset = param<std::vector<double>>("fastlio.lidar_offset", {0.0, 0.0, 0.0});
        if (offset.size() == 3)
            lidarInv = Pose3(gtsam::Rot3(), gtsam::Point3(-offset[0], -offset[1], -offset[2]));

        subOdom = create_subscription<nav_msgs::msg::Odometry>(odomTopicIn, rclcpp::QoS(200),
            [this](nav_msgs::msg::Odometry::SharedPtr m) {
                std::lock_guard<std::mutex> lock(mtx);
                for (const auto& [scan, odom] : pairer.addPose(stamp2Sec(m->header.stamp), m))
                    addScan(scan, odom);
            });
        subCloud = create_subscription<sensor_msgs::msg::PointCloud2>(cloudTopicIn, rclcpp::QoS(20),
            std::bind(&FastlioKeyframes::cloudHandler, this, std::placeholders::_1));
        subLoop = create_subscription<skid_slam::msg::ContextInfo>(robot_id + "/" + fusionTopic + "/loop_info",
            reliableQos(100), std::bind(&FastlioKeyframes::loopHandler, this, std::placeholders::_1));
        subOdom2Map = create_subscription<nav_msgs::msg::Odometry>(robot_id + "/" + fusionTopic + "/trans_map",
            reliableQos(10), [this](nav_msgs::msg::Odometry::SharedPtr m) {
                std::lock_guard<std::mutex> lock(mtx);
                odom2map = toPose3(m->pose.pose);
                haveOdom2Map = true;
            });

        pubCloudInfo     = create_publisher<skid_slam::msg::CloudInfo>(robot_id + "/skid_slam/mapping/cloud_info", 1);
        pubOdometryMap   = create_publisher<nav_msgs::msg::Odometry>(robot_id + "/skid_slam/mapping/odometry_map", 10);
        pubPath          = create_publisher<nav_msgs::msg::Path>(robot_id + "/skid_slam/mapping/path", 1);
        pubKeyframeCloud = create_publisher<sensor_msgs::msg::PointCloud2>(robot_id + "/skid_slam/mapping/keyframe_cloud", 1);
        pubMap           = create_publisher<sensor_msgs::msg::PointCloud2>(robot_id + "/skid_slam/mapping/map_global", 1);

        RCLCPP_INFO(get_logger(), "\033[1;32m----> FAST-LIO + SOLiD front end started (%s, pose %s, scans %s).\033[0m",
                    robot_id.c_str(), subOdom->get_topic_name(), subCloud->get_topic_name());
    }


    void cloudHandler(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(mtx);
        for (const auto& [scan, odom] : pairer.addScan(stamp2Sec(msg->header.stamp), msg))
            addScan(scan, odom);
        if (pairer.dropped() > 0 || pairer.waiting() > 30)
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "%zu scans without a pose of their own stamp dropped, %zu waiting (%s)",
                                 pairer.dropped(), pairer.waiting(), subOdom->get_topic_name());
    }

private:
    // One scan with the pose of the same stamp (FAST-LIO stamps both with the end of the scan). mtx is held.
    void addScan(const sensor_msgs::msg::PointCloud2::SharedPtr& msg, const nav_msgs::msg::Odometry::SharedPtr& odom)
    {
        const double stamp = stamp2Sec(msg->header.stamp);
        const Pose3 T = toPose3(odom->pose.pose);

        pcl::PointCloud<PointType> raw;
        pcl::fromROSMsg(*msg, raw);
        pcl::PointCloud<PointType> cropped;
        cropped.reserve(raw.size());
        for (const auto& p : raw.points)
            if (std::isfinite(p.x) && pointDistance(p) < cropRange)
                cropped.push_back(p);
        pcl::PointCloud<PointType>::Ptr scan(new pcl::PointCloud<PointType>());
        std::unordered_set<uint64_t> occupied;
        voxelDownsample(cropped, *scan, scanVoxel, occupied);

        if (havePrevOdom)
            pathLength += (prevOdom.translation() - T.translation()).norm();
        prevOdom = T;
        havePrevOdom = true;

        recentScans.push_back({stamp, T, pathLength, scan});
        while (!recentScans.empty() && pathLength - recentScans.front().path > submapDist)
            recentScans.pop_front();

        if (isKeyframe(T))
            addKeyframe(stamp, T, msg->header, *scan);

        publishOdometry(odom, T);
    }

    bool isKeyframe(const Pose3& T) const
    {
        if (kfPose.empty())
            return true;
        const Pose3 d = kfPose.back().between(T);
        return d.translation().norm() >= kfDist || d.rotation().axisAngle().second >= kfAngle;
    }

    void addKeyframe(double stamp, const Pose3& T, const std_msgs::msg::Header& header,
                     const pcl::PointCloud<PointType>& scan)
    {
        const size_t k = kfPose.size();

        // Submap: recent scans in the keyframe's body frame.
        pcl::PointCloud<PointType>::Ptr submap(new pcl::PointCloud<PointType>());
        const Pose3 Tinv = T.inverse();
        for (const auto& s : recentScans)
            *submap += *transformed(*s.cloud, Tinv.compose(s.odom));
        pcl::PointCloud<PointType>::Ptr submapDS(new pcl::PointCloud<PointType>());
        std::unordered_set<uint64_t> occ1;
        voxelDownsample(*submap, *submapDS, scanVoxel, occ1);
        pcl::PointCloud<PointType>::Ptr features(new pcl::PointCloud<PointType>());
        std::unordered_set<uint64_t> occ2;
        voxelDownsample(*submap, *features, featureVoxel, occ2);

        kfPose.push_back(T);
        kfStamp.push_back(stamp);
        kfCloud.push_back(submapDS);

        const auto ypr = T.rotation().ypr();
        skid_slam::msg::CloudInfo info;
        info.header = header;
        info.header.frame_id = robot_id + "/" + lidarFrame;
        info.initial_guess_x = T.x();
        info.initial_guess_y = T.y();
        info.initial_guess_z = T.z();
        info.initial_guess_roll  = ypr(2);
        info.initial_guess_pitch = ypr(1);
        info.initial_guess_yaw   = ypr(0);
        info.imu_available = static_cast<int64_t>(k);   // keyframe index, as mapOptmization sets it
        info.odom_available = 1;
        pcl::PointCloud<PointType>::Ptr descScan = transformed(scan, lidarInv);
        if (descMode == "surface_height")
            descScan = surfaceDescriptor(*descScan, descRange, 0.3, 20.0, descRange / 40.0, 32, 60);   // = solid fov_down/up, num_height
        else if (groundDrop >= 0.0)
            descScan = dropGround(*descScan, groundDrop);
        pcl::toROSMsg(*descScan, info.cloud_deskewed);
        info.cloud_deskewed.header = info.header;
        pcl::PointCloud<PointType> empty;
        pcl::toROSMsg(empty, info.cloud_corner);
        info.cloud_corner.header = info.header;
        pcl::toROSMsg(*features, info.cloud_surface);
        info.cloud_surface.header = info.header;
        pubCloudInfo->publish(info);

        if (pubKeyframeCloud->get_subscription_count() != 0)
            pubKeyframeCloud->publish(info.cloud_surface);
        publishPath();
        if (k % 10 == 0)
            publishMap();
    }

    // solid_node owns this robot's loops; map fusion's intra-robot constraints are only counted.
    void loopHandler(const skid_slam::msg::ContextInfo::SharedPtr msg)
    {
        if (msg->robot_id != robot_id)
            return;
        std::lock_guard<std::mutex> lock(mtx);
        ++loopsReceived;
        RCLCPP_INFO(get_logger(), "map fusion loop %d-%d received (not applied: solid_node owns intra-robot loops; %d so far)",
                    static_cast<int>(msg->num_ring), static_cast<int>(msg->num_sector), loopsReceived);
    }

    // Pose in the global map once map fusion has aligned this robot.
    void publishOdometry(const nav_msgs::msg::Odometry::SharedPtr& in, const Pose3& T)
    {
        if (!haveOdom2Map)
            return;
        nav_msgs::msg::Odometry out = *in;
        out.header.frame_id = mapFrame;
        out.child_frame_id = robot_id + "/" + baselinkFrame;
        out.pose.pose = toMsg(odom2map.compose(T));
        pubOdometryMap->publish(out);
    }

    void publishPath()
    {
        if (pubPath->get_subscription_count() == 0)
            return;
        nav_msgs::msg::Path path;
        path.header.stamp = sec2Stamp(kfStamp.back());
        path.header.frame_id = robot_id + "/" + odometryFrame;
        for (size_t k = 0; k < kfPose.size(); ++k) {
            geometry_msgs::msg::PoseStamped ps;
            ps.header.stamp = sec2Stamp(kfStamp[k]);
            ps.header.frame_id = path.header.frame_id;
            ps.pose = toMsg(kfPose[k]);
            path.poses.push_back(ps);
        }
        pubPath->publish(path);
    }

    void publishMap()
    {
        if (pubMap->get_subscription_count() == 0)
            return;
        pcl::PointCloud<PointType> map;
        std::unordered_set<uint64_t> occ;
        const Pose3 G = haveOdom2Map ? odom2map : Pose3();
        for (size_t k = 0; k < kfCloud.size(); ++k)
            voxelDownsample(*transformed(*kfCloud[k], G.compose(kfPose[k])), map, mapVoxel, occ);
        sensor_msgs::msg::PointCloud2 msg;
        pcl::toROSMsg(map, msg);
        msg.header.stamp = sec2Stamp(kfStamp.back());
        msg.header.frame_id = haveOdom2Map ? mapFrame : robot_id + "/" + odometryFrame;
        pubMap->publish(msg);
    }

public:
    // Keyframe poses (TUM): in this robot's map frame, and in the global map frame when map fusion has
    // sent the odom->map transform.
    void saveResults()
    {
        std::lock_guard<std::mutex> lock(mtx);
        if (!savePoses || kfPose.empty())
            return;
        std::filesystem::create_directories(saveDirectory);
        auto write = [&](const std::string& name, const Pose3& G) {
            std::ofstream f(saveDirectory + "/" + robot_id + "_" + name + ".txt");
            f << std::fixed << std::setprecision(9);
            for (size_t k = 0; k < kfPose.size(); ++k) {
                const Pose3 T = G.compose(kfPose[k]);
                const auto q = T.rotation().toQuaternion();
                f << kfStamp[k] << " " << T.x() << " " << T.y() << " " << T.z() << " "
                  << q.x() << " " << q.y() << " " << q.z() << " " << q.w() << "\n";
            }
        };
        write("keyframes", Pose3());
        if (haveOdom2Map)
            write("keyframes_map", odom2map);
        RCLCPP_INFO(get_logger(), "saved %zu keyframe poses to %s (map fusion sent %d intra-robot loops)",
                    kfPose.size(), saveDirectory.c_str(), loopsReceived);
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<FastlioKeyframes>();
    rclcpp::executors::MultiThreadedExecutor exec;
    exec.add_node(node);
    exec.spin();
    node->saveResults();
    rclcpp::shutdown();
    return 0;
}
