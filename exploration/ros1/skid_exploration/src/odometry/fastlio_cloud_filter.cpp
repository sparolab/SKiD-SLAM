#include <cmath>
#include <deque>
#include <stdexcept>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <memory>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include "skid_exploration/stationary_variation.hpp"

// Gazebo's organized VLP cloud contains NaNs for missing rays. FAST-LIO's
// snapshot (MARSIM) handler expects finite XYZI, with no synthetic scan times.
// The FAST-LIO process may already be waiting, but receives neither sensor
// until spawn completion, a settling delay, and measured IMU stationarity.
// No model pose/velocity or gravity-subtracted acceleration is used here.
class FastlioCloudFilter {
 public:
  FastlioCloudFilter() {
    ros::NodeHandle private_node("~");
    std::string input_topic("velodyne_points"), output_topic("fastlio/points");
    private_node.param("input_topic", input_topic, input_topic);
    private_node.param("output_topic", output_topic, output_topic);
    std::string imu_input("imu/data"), imu_output("fastlio/imu");
    private_node.param("input_imu_topic", imu_input, imu_input);
    private_node.param("output_imu_topic", imu_output, imu_output);
    private_node.param("spawn_ready_param", spawn_ready_param_,
                       std::string("/skid_exploration/spawn_ready"));
    private_node.param("minimum_spawn_settle_duration_s", settle_duration_, 3.0);
    private_node.param("initial_stationary_duration_s", stationary_duration_, 1.0);
    private_node.param("initial_acceleration_tolerance_mps2", acceleration_tolerance_, 0.5);
    private_node.param("initial_angular_speed_max_radps", angular_speed_max_, 0.05);
    private_node.param("startup_min_specific_force_mps2", minimum_specific_force_, 1.0);
    private_node.param("maximum_initial_imu_gap_s", maximum_imu_gap_, 0.05);
    private_node.param("maximum_source_age_s", maximum_source_age_, 0.5);
    // How standstill is judged: "offset" (default, the check above) or "variation" (stationary_variation.hpp), which accepts a
    // still robot with a large constant gyro bias. With "variation" initial_angular_speed_max_radps is not used.
    std::string stationary_check("offset");
    private_node.param("stationary_check", stationary_check, stationary_check);
    variation_check_ = stationary_check == "variation";
    private_node.param("variation_gyro_std_max_radps", variation_limits_.gyro_std, variation_limits_.gyro_std);
    private_node.param("variation_gyro_offset_max_radps", variation_limits_.gyro_offset, variation_limits_.gyro_offset);
    private_node.param("variation_direction_drift_max_rad", variation_limits_.direction_drift, variation_limits_.direction_drift);
    // Drop returns within this distance of the sensor: the robot's own body
    // (a Go1 LiDAR sees its trunk). 0 keeps every point.
    private_node.param("self_filter_radius_m", self_filter_radius_, 0.0);
    // Sensor mounted rolled about x (pi for an upside-down Mid-360). Points are
    // rotated back so every consumer sees a level sensor frame.
    private_node.param("mount_roll_rad", mount_roll_, 0.0);
    private_node.param("require_beam_status", require_beam_status_, false);
    private_node.param<std::string>("output_frame", output_frame_, "");
    cos_roll_ = std::cos(mount_roll_); sin_roll_ = std::sin(mount_roll_);
    if (spawn_ready_param_.empty() || !std::isfinite(settle_duration_) ||
        settle_duration_ < 0.0 || !std::isfinite(stationary_duration_) ||
        stationary_duration_ <= 0.0 || !std::isfinite(acceleration_tolerance_) ||
        acceleration_tolerance_ <= 0.0 || !std::isfinite(angular_speed_max_) ||
        angular_speed_max_ <= 0.0 || !std::isfinite(minimum_specific_force_) ||
        minimum_specific_force_ <= 0.0 ||
        minimum_specific_force_ >= 9.81 - acceleration_tolerance_ ||
        !std::isfinite(maximum_imu_gap_) ||
        maximum_imu_gap_ <= 0.0 || !std::isfinite(maximum_source_age_) ||
        maximum_source_age_ <= 0.0 ||
        (!variation_check_ && stationary_check != "offset") ||
        !(variation_limits_.gyro_std > 0.0) || !(variation_limits_.gyro_offset > 0.0) ||
        !(variation_limits_.direction_drift > 0.0)) {
      throw std::invalid_argument("Invalid FAST-LIO startup admission parameters");
    }
    output_ = node_.advertise<sensor_msgs::PointCloud2>(output_topic, 2);
    imu_output_ = node_.advertise<sensor_msgs::Imu>(imu_output, 200);
    input_ = node_.subscribe(input_topic, 2, &FastlioCloudFilter::Cloud, this);
    imu_input_ = node_.subscribe(imu_input, 200, &FastlioCloudFilter::Imu, this);
  }

 private:
  bool SourceTimeValid(double stamp, double now) {
    if (!std::isfinite(now) || now <= 0.0) return false;
    if (last_ros_time_ > 0.0 && now < last_ros_time_) {
      // Reusing an initialized estimator after a clock/session reset would
      // mix unrelated histories. Fail closed rather than silently reopening.
      ROS_FATAL("ROS time regressed; restart the FAST-LIO session");
      ros::shutdown();
      return false;
    }
    last_ros_time_ = now;
    if (!std::isfinite(stamp) || stamp <= 0.0) return false;
    // Startup freshness prevents queued insertion samples initializing SLAM.
    // Once admitted, preserve the original streaming behavior: ROS /clock
    // and sensor callbacks can arrive in a different order. Their delivery
    // skew must not become a new runtime sensor cutoff.
    return ready_ || (stamp <= now + 1e-6 && now - stamp <= maximum_source_age_);
  }

  bool Settled(double now, double stamp) {
    bool spawned = false;
    if (!node_.getParamCached(spawn_ready_param_, spawned) || !spawned) {
      spawn_ready_stamp_ = 0.0;
      startup_.clear();
      ROS_INFO_THROTTLE(5.0, "FAST-LIO inputs waiting for robot spawn/controller readiness");
      return false;
    }
    if (spawn_ready_stamp_ <= 0.0) {
      // Observation is conservative: if readiness predates this node, wait
      // the entire delay again. Missing readiness never defaults to true.
      spawn_ready_stamp_ = now;
      ROS_INFO("FAST-LIO spawn readiness observed at %.3f; settling for %.3f simulation seconds",
               now, settle_duration_);
    }
    const double earliest = spawn_ready_stamp_ + settle_duration_;
    // Source time is also gated so queued pre-settling samples cannot count.
    return now >= earliest && stamp >= earliest;
  }

  void Imu(const sensor_msgs::ImuConstPtr& input) {
    const double now = ros::Time::now().toSec();
    if (ready_ && pending_imu_.empty()) {
      ProcessImu(input, now);
      return;
    }
    // Gazebo can deliver an IMU just before /clock for the same physics step.
    // Keep source order and use the sample only when simulated time reaches it.
    const double stamp = input->header.stamp.toSec();
    if (now <= 0. || stamp <= 0. || stamp - now > maximum_imu_gap_ ||
        now - stamp > maximum_source_age_) {
      pending_imu_.clear();
      startup_.clear();
      return;
    }
    if (!pending_imu_.empty() && input->header.stamp <= pending_imu_.back()->header.stamp) {
      ROS_FATAL("Buffered IMU source time regressed; restart the SLAM session");
      ros::shutdown();
      return;
    }
    if (pending_imu_.size() >= 200) {
      pending_imu_.clear();
      startup_.clear();
    }
    pending_imu_.push_back(input);
    DrainImu(now);
  }
  void DrainImu(double now) {
    while (!pending_imu_.empty() && pending_imu_.front()->header.stamp.toSec() <= now) {
      auto input = pending_imu_.front();
      pending_imu_.pop_front();
      ProcessImu(input, now);
    }
  }
  void ProcessImu(const sensor_msgs::ImuConstPtr& input, double now) {
    const auto& a = input->linear_acceleration;
    const auto& g = input->angular_velocity;
    const double stamp = input->header.stamp.toSec();
    const double acceleration = std::sqrt(a.x*a.x + a.y*a.y + a.z*a.z);
    const double angular_speed = std::sqrt(g.x*g.x + g.y*g.y + g.z*g.z);
    if (!SourceTimeValid(stamp, now) || !std::isfinite(acceleration) ||
        !std::isfinite(angular_speed)) {
      if (!ready_) startup_.clear();
      return;
    }
    if (last_imu_stamp_ > 0.0 && stamp <= last_imu_stamp_) {
      ROS_FATAL("IMU source time regressed; restart the SLAM session");
      ros::shutdown();
      return;
    }
    const double gap = last_imu_stamp_ > 0.0 ? stamp - last_imu_stamp_ : 0.0;
    last_imu_stamp_ = stamp;
    if (!ready_) {
      if (!Settled(now, stamp)) return;
      // One second of samples must be continuous, not sparse endpoints. A
      // rotation/free-fall event resets the interval instead of being diluted
      // by older stationary measurements. IMU alone cannot rule out steady
      // translational velocity; navigation remains held by pose readiness.
      if (gap > maximum_imu_gap_) startup_.clear();
      // A free-fall IMU can contain Gaussian sensor noise rather than exact
      // zero. This startup-only floor detects near-freefall, not vibration.
      if ((!variation_check_ && angular_speed > angular_speed_max_) || acceleration < minimum_specific_force_) {
        startup_.clear();
        return;
      }
      startup_.push_back({stamp, a.x, a.y, a.z, angular_speed, g.x, g.y, g.z});
      while (startup_.size() > 1 && stamp-startup_[1].stamp >= stationary_duration_) {
        startup_.pop_front();
      }
      if (startup_.size() < 20 || stamp-startup_.front().stamp < stationary_duration_) return;
      double ax=0.0, ay=0.0, az=0.0, gyro=0.0;
      for (const auto& sample : startup_) {
        ax+=sample.ax; ay+=sample.ay; az+=sample.az; gyro+=sample.gyro;
      }
      const double count = static_cast<double>(startup_.size());
      const double mean_acceleration = std::sqrt(ax*ax+ay*ay+az*az)/count;
      // Ground-contact vibration is not free fall. Initialize from a complete
      // measured interval, rather than requiring every noisy sample near g.
      if (std::abs(mean_acceleration-9.81) > acceleration_tolerance_ ||
          (!variation_check_ && gyro/count > angular_speed_max_)) {
        startup_.clear();
        return;
      }
      if (variation_check_) {
        const auto result = skid_exploration::CheckVariation(startup_, variation_limits_);
        if (result != skid_exploration::VariationResult::kStill) {
          // The window slides on: a robot that comes to rest is accepted one full window later.
          ROS_WARN_THROTTLE(5.0, "FAST-LIO inputs stay closed: %s", skid_exploration::VariationResultName(result));
          return;
        }
      }
      ready_ = true;
      first_admitted_stamp_ = stamp;
      startup_.clear();
      ROS_INFO("FAST-LIO sensor inputs ready at %.3f after %.3f s spawn settling and %.3f s continuous stationary IMU interval",
               stamp, settle_duration_, stationary_duration_);
    }
    imu_output_.publish(input);
  }
  void Cloud(const sensor_msgs::PointCloud2ConstPtr& input) {
    const double stamp = input->header.stamp.toSec();
    const double now = ros::Time::now().toSec();
    DrainImu(now);
    if (!SourceTimeValid(stamp, now) || !ready_ ||
        stamp < first_admitted_stamp_) return;
    pcl::PointCloud<pcl::PointXYZI> source, finite;
    bool has_status = false;
    for (const auto& field : input->fields)
      if (field.name == "beam_status" && field.datatype == sensor_msgs::PointField::UINT8 && field.count == 1)
        has_status = true;
    if (require_beam_status_ && !has_status) {
      ROS_WARN_THROTTLE(5.0, "Aerial MID360 registration input lacks beam_status; skipping scan");
      return;
    }
    std::unique_ptr<sensor_msgs::PointCloud2ConstIterator<uint8_t>> status;
    if (has_status) status.reset(new sensor_msgs::PointCloud2ConstIterator<uint8_t>(*input, "beam_status"));
    pcl::fromROSMsg(*input, source);
    finite.reserve(source.size());
    for (const auto& point : source) {
      // A completed no-hit ray is useful for occupancy clearing, but its max
      // range endpoint is not a surface and must never enter odometry/Commerge.
      const uint8_t validity = status ? **status : 1;
      if (status) ++(*status);
      if (validity != 1) continue;
      if (std::isfinite(point.x) && std::isfinite(point.y) &&
          std::isfinite(point.z) && std::isfinite(point.intensity) &&
          point.x * point.x + point.y * point.y + point.z * point.z >=
              self_filter_radius_ * self_filter_radius_) {
        finite.push_back(point);
        if (mount_roll_ != 0.0) {
          auto& q = finite.back();
          const float y = q.y, z = q.z;
          q.y = cos_roll_ * y - sin_roll_ * z;
          q.z = sin_roll_ * y + cos_roll_ * z;
        }
      }
    }
    if (finite.empty()) {
      ROS_WARN_THROTTLE(5.0, "FAST-LIO input has no finite points; skipping scan");
      return;
    }
    finite.is_dense = true;
    sensor_msgs::PointCloud2 output;
    pcl::toROSMsg(finite, output);
    output.header = input->header;
    if (!output_frame_.empty()) output.header.frame_id = output_frame_;
    output_.publish(output);
  }
  double self_filter_radius_ = 0.0;
  bool require_beam_status_ = false;
  std::string output_frame_;
  double mount_roll_ = 0.0, cos_roll_ = 1.0, sin_roll_ = 0.0;
  ros::NodeHandle node_;
  ros::Subscriber input_;
  ros::Subscriber imu_input_;
  ros::Publisher output_;
  ros::Publisher imu_output_;
  bool ready_{false};
  struct StartupSample { double stamp, ax, ay, az, gyro, gx, gy, gz; };
  bool variation_check_{false};
  skid_exploration::VariationLimits variation_limits_;
  std::deque<StartupSample> startup_;
  std::deque<sensor_msgs::ImuConstPtr> pending_imu_;
  double last_imu_stamp_{0.0};
  std::string spawn_ready_param_;
  double spawn_ready_stamp_{0.0}, last_ros_time_{0.0}, first_admitted_stamp_{0.0};
  double settle_duration_{3.0}, stationary_duration_{1.0};
  double acceleration_tolerance_{0.5}, angular_speed_max_{0.05};
  double minimum_specific_force_{1.0};
  double maximum_imu_gap_{0.05}, maximum_source_age_{0.5};
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "fastlio_cloud_filter");
  FastlioCloudFilter filter;
  ros::spin();
}
