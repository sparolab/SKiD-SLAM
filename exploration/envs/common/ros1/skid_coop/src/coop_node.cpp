// Region agreement after the merge, one robot (SKID_COOP_CBBA=on; part C of the cooperative exploration, DESIGN.md).
// A thin ROS 1 wrapper of SKiD core's coop library (core/include/skid_slam/coop): the terrain layer (terrain.hpp),
// the regions and bids (regions.hpp), the agreement (cbba.hpp) and who steers (steer.hpp). The planner only obeys
// gbplanner/coop_target and gbplanner/coop_assign (gbplanner_ros.patch, PlanningParams/coop_cbba).
//
// Params:  ~robot (default: the namespace), ~mates (list or comma-separated), ~platform (scout | anymal_c | drone),
//          ~config_dir (skid_hardware/config/coop), ~log_dir ('' = none), ~enabled (default true; false = the node
//          publishes nothing, as if absent), ~plan_period_s (5), ~terrain_period_s (2), ~tick_s (0.2)
// In  (/<robot>/...): registered_scan (PointCloud2, map frame), gbplanner/odometry, gbplanner/coop/known (own cells),
//          gbplanner/coop/self (announced speed), gbplanner/coop/team_known, gbplanner/coop/mate_frame,
//          gbplanner/coop/mate, coop/joined, rf_arrival_hold, rssi_post_join_guidance, rssi_guidance_active
//          (Bool, optional), rendezvous/wait_phase (String, optional: WaitExcursion's phase, branch m3-wait),
//          skid/link/<mate>/coop_auction, skid/link/<mate>/coop_terrain (UInt8MultiArray)
// Out: skid/out/coop_auction, skid/out/coop_terrain (UInt8MultiArray, for the link relay),
//      gbplanner/coop_target (PointStamped; NaN point = none), gbplanner/coop_assign (PointCloud2 x y z intensity:
//      centres of the regions every robot holds, intensity 1 = this robot's, 0 = a teammate's; empty = rule 2),
//      coop/cbba_status (String, JSON events)
// Log: <log_dir>/coop_cbba_<robot>.jsonl: rounds and their reasons, the assigned region (key, centre, way, gain,
//      predicted arrival = way / announced speed, which includes turning and stops), arrival (within 10 m), every
//      change with its reason, and on leaving a region the predicted gain against the part of it the team has seen.
#include <ros/ros.h>

#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/TransformStamped.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <std_msgs/Bool.h>
#include <std_msgs/String.h>
#include <std_msgs/UInt8MultiArray.h>

#include <Eigen/Geometry>

#include <array>
#include <cmath>
#include <cstdio>
#include <optional>
#include <fstream>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <unordered_set>
#include <vector>

#include "skid_slam/coop/cbba.hpp"
#include "skid_slam/coop/regions.hpp"
#include "skid_slam/coop/steer.hpp"
#include "skid_slam/coop/bidlog.hpp"
#include "skid_slam/coop/terrain.hpp"
#include "skid_slam/coop/wire.hpp"

using namespace skid_slam::coop;

namespace {

std::vector<std::string> namesOf(XmlRpc::XmlRpcValue v)
{
    std::vector<std::string> out;
    if (v.getType() == XmlRpc::XmlRpcValue::TypeArray) {
        for (int i = 0; i < v.size(); ++i) out.push_back(static_cast<std::string>(v[i]));
    } else if (v.getType() == XmlRpc::XmlRpcValue::TypeString) {
        std::stringstream ss(static_cast<std::string>(v));
        for (std::string s; std::getline(ss, s, ',');) {
            s.erase(0, s.find_first_not_of(" \t"));
            s.erase(s.find_last_not_of(" \t") + 1);
            if (!s.empty()) out.push_back(s);
        }
    }
    return out;
}

std::string robotOfFrame(const std::string& frame)
{
    std::string f = frame;
    if (!f.empty() && f[0] == '/') f = f.substr(1);
    return f.substr(0, f.find('/'));
}

Eigen::Matrix4d matrixOf(const geometry_msgs::Transform& t)
{
    Eigen::Quaterniond q(t.rotation.w, t.rotation.x, t.rotation.y, t.rotation.z);
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    T.block<3, 3>(0, 0) = q.normalized().toRotationMatrix();
    T.block<3, 1>(0, 3) = Eigen::Vector3d(t.translation.x, t.translation.y, t.translation.z);
    return T;
}

std::string num(double v)
{
    if (!std::isfinite(v)) return "null";
    char b[32];
    std::snprintf(b, sizeof(b), "%.2f", v);
    return b;
}

std::int64_t cellKey3(double x, double y, double z, double c)
{
    const std::int64_t a = std::int64_t(std::floor(x / c)) & 0x1fffff, b = std::int64_t(std::floor(y / c)) & 0x1fffff,
                       d = std::int64_t(std::floor(z / c)) & 0x1fffff;
    return (a << 42) | (b << 21) | d;
}

}  // namespace

class CoopNode
{
public:
    CoopNode() : pn_("~"), layer_(P_)
    {
        robot_ = pn_.param<std::string>("robot", ros::this_node::getNamespace());
        while (!robot_.empty() && robot_[0] == '/') robot_ = robot_.substr(1);
        XmlRpc::XmlRpcValue mv;
        if (pn_.getParam("mates", mv))
            for (const auto& m : namesOf(mv))
                if (m != robot_) mates_.push_back(m);
        const std::string platform = pn_.param<std::string>("platform", "");
        const std::string dir = pn_.param<std::string>("config_dir", "");
        enabled_ = pn_.param("enabled", true);
        plan_period_ = pn_.param("plan_period_s", 5.0);
        terrain_period_ = pn_.param("terrain_period_s", 2.0);
        const double tick = pn_.param("tick_s", 0.2);
        const std::string log_dir = pn_.param<std::string>("log_dir", "");
        if (robot_.empty() || platform.empty() || dir.empty()) throw std::runtime_error("coop_node: ~robot, ~platform, ~config_dir needed");
        cfg_ = readRobotConfig(dir + "/" + platform + ".yaml");
        // the terrain plane every robot fits and sends: the one the ANYmal's limits are defined on
        P_.terrain_fit = readRobotConfig(dir + "/anymal_c.yaml").fit;
        // part C option (a), SKID_COOP_KEEP (default off): the same region keeps its assignment across rounds
        P_.keep_while_progressing = pn_.param("keep_while_progressing", false);
        P_.no_exhausted_pin = pn_.param("no_exhausted_pin", false);
        P_.way_progress = pn_.param("way_progress", false);
        // SKID_COOP_AGREED_REGION (default off): hold the agreed region itself (steer.hpp), and tell the planner bridge
        // at once when the assignment changes (coop/assigned), so the planner does not finish its old path first
        P_.agreed_region = pn_.param("agreed_region", false);
        steer_ = Steer(P_);
        layer_ = TerrainLayer(P_);
        if (!log_dir.empty()) log_.open(log_dir + "/coop_cbba_" + robot_ + ".jsonl", std::ios::app);
        agent_ = std::make_unique<Agent>(robot_, P_, cfg_.body, [this]() { return computeRegions(); });

        const std::string r = "/" + robot_ + "/";
        subs_.push_back(nh_.subscribe(r + "registered_scan", 5, &CoopNode::onScan, this));
        subs_.push_back(nh_.subscribe(r + "gbplanner/odometry", 20, &CoopNode::onOdom, this));
        subs_.push_back(nh_.subscribe(r + "gbplanner/coop/known", 200, &CoopNode::onOwnKnown, this));
        subs_.push_back(nh_.subscribe(r + "gbplanner/coop/self", 5, &CoopNode::onSelf, this));
        subs_.push_back(nh_.subscribe(r + "gbplanner/coop/team_known", 200, &CoopNode::onTeamKnown, this));
        subs_.push_back(nh_.subscribe(r + "gbplanner/coop/mate_frame", 20, &CoopNode::onMateFrame, this));
        subs_.push_back(nh_.subscribe(r + "gbplanner/coop/mate", 20, &CoopNode::onMate, this));
        subs_.push_back(nh_.subscribe<std_msgs::Bool>(r + "rf_arrival_hold", 2, [this](const std_msgs::Bool::ConstPtr& m) { hold_ = m->data; }));
        subs_.push_back(nh_.subscribe<std_msgs::Bool>(r + "rssi_post_join_guidance", 2, [this](const std_msgs::Bool::ConstPtr& m) { post_join_guidance_ = m->data; }));
        subs_.push_back(nh_.subscribe<std_msgs::Bool>(r + "rssi_guidance_active", 2, [this](const std_msgs::Bool::ConstPtr& m) { guidance_active_ = m->data; }));
        subs_.push_back(nh_.subscribe<std_msgs::String>(r + "rendezvous/wait_phase", 5, [this](const std_msgs::String::ConstPtr& m) { wait_ = waitPhaseOf(m->data); }));
        for (const auto& m : mates_) {
            subs_.push_back(nh_.subscribe<std_msgs::UInt8MultiArray>(r + "skid/link/" + m + "/coop_auction", 50,
                [this](const std_msgs::UInt8MultiArray::ConstPtr& msg) { onAuction(*msg); }));
            subs_.push_back(nh_.subscribe<std_msgs::UInt8MultiArray>(r + "skid/link/" + m + "/coop_terrain", 50,
                [this, m](const std_msgs::UInt8MultiArray::ConstPtr& msg) { onTerrain(m, *msg); }));
        }
        auction_pub_ = nh_.advertise<std_msgs::UInt8MultiArray>(r + "skid/out/coop_auction", 50);
        terrain_pub_ = nh_.advertise<std_msgs::UInt8MultiArray>(r + "skid/out/coop_terrain", 50);
        target_pub_ = nh_.advertise<geometry_msgs::PointStamped>(r + "gbplanner/coop_target", 2, true);
        assign_pub_ = nh_.advertise<sensor_msgs::PointCloud2>(r + "gbplanner/coop_assign", 2, true);
        status_pub_ = nh_.advertise<std_msgs::String>(r + "coop/cbba_status", 50);
        assigned_pub_ = nh_.advertise<std_msgs::String>(r + "coop/assigned", 2, true);
        timer_ = nh_.createTimer(ros::Duration(tick), &CoopNode::onTick, this);
        event("start", "{\"platform\":\"" + cfg_.platform + "\",\"enabled\":" + (enabled_ ? "true" : "false") +
                         ",\"keep_while_progressing\":" + (P_.keep_while_progressing ? "true" : "false") +
                         ",\"no_exhausted_pin\":" + (P_.no_exhausted_pin ? "true" : "false") +
                         ",\"way_progress\":" + (P_.way_progress ? "true" : "false") +
                         ",\"agreed_region\":" + (P_.agreed_region ? "true" : "false") + "}");
    }

private:
    // ---- inputs ------------------------------------------------------------------------------------------------
    void onScan(const sensor_msgs::PointCloud2::ConstPtr& msg)
    {
        std::lock_guard<std::mutex> lock(mu_);
        if (!have_pose_) return;
        std::vector<Eigen::Vector3f> pts;
        pts.reserve(msg->width * msg->height);
        sensor_msgs::PointCloud2ConstIterator<float> x(*msg, "x"), y(*msg, "y"), z(*msg, "z");
        for (; x != x.end(); ++x, ++y, ++z)
            if (std::isfinite(*x) && std::isfinite(*y) && std::isfinite(*z)) pts.emplace_back(*x, *y, *z);
        std::vector<Eigen::Vector2d> bodies{pos_.head<2>()};
        for (const auto& kv : mate_pos_) bodies.push_back(kv.second.head<2>());
        layer_.addScan(pts, pos_, bodies);
    }
    void onOdom(const nav_msgs::Odometry::ConstPtr& m)
    {
        std::lock_guard<std::mutex> lock(mu_);
        pos_ = {m->pose.pose.position.x, m->pose.pose.position.y, m->pose.pose.position.z};
        if (!have_pose_ || (pos_ - track_.p.back()).norm() >= 0.4) track_.p.push_back(pos_);
        const double t = m->header.stamp.toSec();
        if (have_pose_ && (pos_ - last_pos_).norm() > 0.05 * std::max(1e-3, t - last_t_)) moving_s_ += t - last_t_;
        last_pos_ = pos_;
        last_t_ = t;
        have_pose_ = true;
    }
    void onSelf(const nav_msgs::Odometry::ConstPtr& m)
    {
        std::lock_guard<std::mutex> lock(mu_);
        if (m->twist.twist.linear.x > 0.01) speed_ = m->twist.twist.linear.x;
    }
    static void cellsOf(const sensor_msgs::PointCloud2& msg, std::vector<KnownCell>& out)
    {
        bool has_i = false;
        for (const auto& f : msg.fields) has_i |= f.name == "intensity";
        if (!has_i) return;
        sensor_msgs::PointCloud2ConstIterator<float> x(msg, "x"), y(msg, "y"), z(msg, "z"), i(msg, "intensity");
        for (; x != x.end(); ++x, ++y, ++z, ++i)
            if (std::isfinite(*x + *y + *z + *i)) out.push_back({*x, *y, *z, *i});
    }
    void onOwnKnown(const sensor_msgs::PointCloud2::ConstPtr& m)
    {
        std::lock_guard<std::mutex> lock(mu_);
        cellsOf(*m, own_cells_);
    }
    void onTeamKnown(const sensor_msgs::PointCloud2::ConstPtr& m)
    {
        std::lock_guard<std::mutex> lock(mu_);
        cellsOf(*m, mate_cells_[robotOfFrame(m->header.frame_id)]);
    }
    void onMateFrame(const geometry_msgs::TransformStamped::ConstPtr& m)
    {
        std::lock_guard<std::mutex> lock(mu_);
        // T = mate's frame <- own frame
        T_own_mate_[robotOfFrame(m->header.frame_id)] = matrixOf(m->transform).inverse();
    }
    void onMate(const nav_msgs::Odometry::ConstPtr& m)
    {
        std::lock_guard<std::mutex> lock(mu_);
        const std::string mate = robotOfFrame(m->child_frame_id);
        Eigen::Vector3d p(m->pose.pose.position.x, m->pose.pose.position.y, m->pose.pose.position.z);
        mate_pos_[mate] = p;
        auto& tr = mate_track_[mate];
        if (tr.p.empty() || (p - tr.p.back()).norm() >= 0.4) tr.p.push_back(p);
    }
    void onAuction(const std_msgs::UInt8MultiArray& msg)
    {
        std::lock_guard<std::mutex> lock(mu_);
        try {
            AuctionMsg a = decodeAuction(msg.data);
            mate_body_[a.sender] = a.body;
            if (enabled_) agent_->receive(a, ros::Time::now().toSec());
        } catch (const std::exception& e) {
            ROS_WARN_THROTTLE(5, "[coop] bad auction message: %s", e.what());
        }
    }
    void onTerrain(const std::string& mate, const std_msgs::UInt8MultiArray& msg)
    {
        std::lock_guard<std::mutex> lock(mu_);
        try {
            std::string sender;
            TerrainCells c = decodeTerrain(msg.data, &sender);
            auto& L = mate_layer_[sender.empty() ? mate : sender];
            for (const auto& kv : c) L[kv.first] = kv.second;
            terrain_in_bytes_ += msg.data.size();
        } catch (const std::exception& e) {
            ROS_WARN_THROTTLE(5, "[coop] bad terrain message: %s", e.what());
        }
    }

    // ---- regions -----------------------------------------------------------------------------------------------
    Snapshot snapshot()
    {
        Snapshot s;
        s.pos = pos_;
        s.speed = speed_;
        s.rate = moving_s_ > 1.0 ? std::max(1.0, own_cells_.size() * std::pow(P_.cell_m, 3) / moving_s_) : 50.0;
        s.own_cells = &own_cells_;
        s.own_terrain = &layer_.cells();
        s.own_track = track_;
        for (const auto& kv : T_own_mate_) {
            Mate m;
            m.name = kv.first;
            m.T_own_mate = kv.second;
            auto c = mate_cells_.find(kv.first);
            m.cells = c == mate_cells_.end() ? nullptr : &c->second;
            auto l = mate_layer_.find(kv.first);
            m.terrain = l == mate_layer_.end() ? nullptr : &l->second;
            auto b = mate_body_.find(kv.first);
            if (b != mate_body_.end()) m.body = b->second;
            else m.body.air = true;  // unknown body: its track is never taken as passable
            auto t = mate_track_.find(kv.first);
            if (t != mate_track_.end()) m.track = t->second;
            s.mates.push_back(m);
        }
        return s;
    }
    OwnRegions computeRegions()  // called by the agent at every new round (mu_ held)
    {
        round_pl_ = std::make_unique<RegionPlanner>(P_, cfg_);
        round_res_ = std::make_shared<RoundResult>(round_pl_->plan(snapshot()));
        round_value_ = std::make_shared<BundleValue>(P_, cfg_, *round_res_, speed_, snapshot().rate);
        OwnRegions o;
        for (const auto& g : round_res_->regions) {
            o.centre.push_back(g.centre);
            o.gain_m3.push_back(g.gain_m3);
        }
        auto v = round_value_;
        o.value = [v](const std::vector<int>& p) { return (*v)(p); };
        o.lift = [v]() { return v->lift(); };
        std::ostringstream e;
        e << "{\"round\":" << agent_->round() << ",\"reason\":\"" << agent_->lastTrigger() << "\",\"regions\":"
          << round_res_->regions.size() << ",\"plan_ms\":" << num(round_res_->timing.total_ms()) << ",\"speed\":"
          << num(speed_) << "}";
        event("round", e.str());
        return o;
    }
    void replan()
    {
        fresh_pl_ = std::make_unique<RegionPlanner>(P_, cfg_);
        fresh_res_ = std::make_shared<RoundResult>(fresh_pl_->plan(snapshot()));
        fresh_t_ = ros::Time::now().toSec();
        // the held region's seen part, once per plan (agreed_region: "done" and progress after arrival)
        cur_seen_ = (P_.agreed_region && !cur_.key.empty() && !cur_.gain_pts.empty()) ? seenOf(cur_.gain_pts) : -1.0;
    }
    // the assigned region in the latest plan: nearest centre within match_radius_m
    int freshRegion(const Eigen::Vector2d& c) const
    {
        if (!fresh_res_) return -1;
        int best = -1;
        double bd = P_.match_radius_m;
        for (std::size_t i = 0; i < fresh_res_->regions.size(); ++i) {
            double d = (fresh_res_->regions[i].centre - c).norm();
            if (d <= bd) { bd = d; best = int(i); }
        }
        return best;
    }
    Eigen::Vector2d aheadOnWay(int region) const
    {
        std::vector<Eigen::Vector2d> w = fresh_pl_->wayTo(region);
        if (w.empty()) return fresh_res_->regions[region].centre;
        double s = 0;
        for (std::size_t i = 1; i < w.size(); ++i) {
            s += (w[i] - w[i - 1]).norm();
            if (s >= P_.target_ahead_m) return w[i];
        }
        return w.back();
    }
    double seenOf(const std::vector<Eigen::Vector3d>& gain_pts)
    {
        std::unordered_set<std::int64_t> known;
        const double c = P_.cell_m;
        for (const auto& k : own_cells_) known.insert(cellKey3(k.x, k.y, k.z, c));
        for (const auto& kv : mate_cells_) {
            auto T = T_own_mate_.find(kv.first);
            if (T == T_own_mate_.end()) continue;
            for (const auto& k : kv.second) {
                Eigen::Vector4d p = T->second * Eigen::Vector4d(k.x, k.y, k.z, 1);
                known.insert(cellKey3(p.x(), p.y(), p.z(), c));
            }
        }
        std::size_t n = 0;
        for (const auto& p : gain_pts) n += known.count(cellKey3(p.x(), p.y(), p.z(), c));
        return n * c * c * c;
    }

    // ---- the tick ----------------------------------------------------------------------------------------------
    void onTick(const ros::TimerEvent&)
    {
        std::lock_guard<std::mutex> lock(mu_);
        const double now = ros::Time::now().toSec();
        if (!enabled_ || !have_pose_) return;
        // team: the teammates with a frame
        std::set<std::string> team;
        for (const auto& kv : T_own_mate_) team.insert(kv.first);
        if (team != team_ || now - team_sent_ > 2.0) {
            if (team != team_) event("team", "{\"mates\":" + std::to_string(team.size()) + "}");
            team_ = team;
            team_sent_ = now;
            if (!team.empty()) agent_->setTeam(now, T_own_mate_);
        }
        // terrain
        if (now - terrain_t_ >= terrain_period_) {
            terrain_t_ = now;
            TerrainCells ch = layer_.update();
            if (!ch.empty() && !team_.empty()) {
                std_msgs::UInt8MultiArray out;
                out.data = encodeTerrain(robot_, now, ch);
                terrain_out_bytes_ += out.data.size();
                terrain_pub_.publish(out);
            }
        }
        if (team_.empty()) return;
        if (now - plan_t_ >= plan_period_) {
            plan_t_ = now;
            replan();
        }
        if (auto m = agent_->poll(now)) {
            std_msgs::UInt8MultiArray out;
            out.data = encodeAuction(*m);
            auction_pub_.publish(out);
        }
        // who steers
        SteerInput in;
        in.now = now;
        in.pos = pos_.head<2>();
        in.option = true;
        in.joined = true;
        in.guided_to_anchor = guidance_active_ || post_join_guidance_;
        in.hold = hold_;
        in.wait = wait_;
        in.speed_mps = speed_;  // as the "assigned" line's predicted_arrival_s (way_progress deadline)
        std::optional<Agent::Target> t;
        if (!Steer::rendezvousOwns(in)) t = agent_->target(now);  // driving starts only on the release
        int fr = -1;
        if (t) {
            in.assigned = true;
            in.key = t->key;
            in.region = t->centre;
            fr = freshRegion(t->centre);
            in.exhausted = fresh_res_ && fr < 0;
            in.matched = !fresh_res_ || fr >= 0;
            in.plan_t = fresh_res_ ? fresh_t_ : -std::numeric_limits<double>::infinity();
            if (round_res_ && t->region >= 0 && t->region < int(round_res_->regions.size()))
                in.agreed_gain_m3 = round_res_->regions[t->region].gain_m3;
            in.seen_m3 = (!cur_.key.empty() && cur_.key == t->key) ? cur_seen_ : -1.0;
            if (fr >= 0) {
                in.way_m = fresh_res_->regions[fr].way_m;
                in.gain_m3 = fresh_res_->regions[fr].gain_m3;
                in.ahead = aheadOnWay(fr);
            } else {
                in.way_m = std::numeric_limits<double>::infinity();
            }
        }
        const std::string before = steer_.key();
        SteerOutput o = steer_.step(in);
        logSteer(now, in, o, before, t);
        if (o.give_back) agent_->trigger(now, o.reason);
        publishTarget(o);
        logBids();
        publishAssign(o.assigned_rule);
        if (now - status_t_ >= 1.0) {
            status_t_ = now;
            std::ostringstream s;
            s << "{\"owner\":" << int(o.owner) << ",\"key\":\"" << steer_.key() << "\",\"target\":" << (o.target ? 1 : 0)
              << ",\"x\":" << num(pos_.x()) << ",\"y\":" << num(pos_.y())
              << ",\"way\":" << num(in.way_m) << ",\"gain\":" << num(in.gain_m3);
            // logging only: the region of the latest plan the steer uses, and how far its centre is from the agreed one
            if (in.assigned && fr >= 0 && fresh_res_) {
                const Eigen::Vector2d mc = fresh_res_->regions[fr].centre;
                s << ",\"matched_centre\":[" << num(mc.x()) << "," << num(mc.y()) << "],\"matched_offset_m\":"
                  << num((mc - in.region).norm());
            } else if (in.assigned) {
                s << ",\"matched_centre\":null";
            }
            if (in.assigned)
                s << ",\"agreed_centre\":[" << num(in.region.x()) << "," << num(in.region.y()) << "],\"dist_m\":"
                  << num((in.pos - in.region).norm()) << ",\"seen_m3\":" << num(in.seen_m3);
            s << ",\"wait\":\"" << waitPhaseName(wait_)
              << "\",\"hold\":" << (hold_ ? 1 : 0) << ",\"guided\":" << (in.guided_to_anchor ? 1 : 0)
              << ",\"round\":" << agent_->round() << ",\"terrain_out_bytes\":" << terrain_out_bytes_
              << ",\"terrain_in_bytes\":" << terrain_in_bytes_ << "}";
            event("state", s.str(), false);
        }
    }

    // logging only (no decision reads it): this round's bundle and bids, when they change
    void logBids()
    {
        if (!round_res_ || !round_value_ || !log_.is_open()) return;
        std::vector<double> way, gain;
        for (const auto& g : round_res_->regions) {
            way.push_back(g.way_m);
            gain.push_back(g.gain_m3);
        }
        auto v = round_value_;
        const std::string line = bidsJson(*agent_, way, gain, [v](int i) { return (*v)({i}); });
        if (line == last_bids_) return;
        last_bids_ = line;
        event("bids", line, false);
    }
    void logSteer(double now, const SteerInput& in, const SteerOutput& o, const std::string& before,
                  const std::optional<Agent::Target>& t)
    {
        for (const auto& e : o.events) {
            std::ostringstream s;
            s << "{\"what\":\"" << e << "\",\"key\":\"" << (e.rfind("give_back", 0) == 0 || e == "changed" ? before : in.key)
              << "\",\"x\":" << num(in.pos.x()) << ",\"y\":" << num(in.pos.y());
            if (e == "assigned" || e == "changed") {
                if (e == "changed") closeRegion(now, "changed");
                if (P_.agreed_region) {  // the planner bridge restarts the planner on a new key (coop/assigned)
                    std_msgs::String a;
                    a.data = in.key;
                    assigned_pub_.publish(a);
                    cur_seen_ = -1.0;
                }
                cur_ = Cur{in.key, now, in.way_m, in.gain_m3, in.way_m / std::max(0.05, speed_), {}};
                if (t && round_res_ && t->region >= 0 && t->region < int(round_res_->regions.size()))
                    for (int v : round_res_->regions[t->region].gain_cells) cur_.gain_pts.push_back(round_pl_->voxelCentre(v));
                s << ",\"centre\":[" << num(in.region.x()) << "," << num(in.region.y()) << "],\"way_m\":" << num(in.way_m)
                  << ",\"gain_m3\":" << num(in.gain_m3) << ",\"speed\":" << num(speed_) << ",\"predicted_arrival_s\":"
                  << num(cur_.predicted_s) << ",\"agreed\":" << (t && t->agreed ? 1 : 0)
                  << ",\"pinned\":" << (t && !t->key.empty() && t->key == agent_->pinned() ? 1 : 0);
            } else if (e == "near") {
                s << ",\"arrival_s\":" << num(now - cur_.t0) << ",\"predicted_arrival_s\":" << num(cur_.predicted_s);
            } else if (e.rfind("give_back", 0) == 0) {
                closeRegion(now, o.reason);
            }
            s << "}";
            event("steer", s.str());
        }
    }
    void closeRegion(double now, const std::string& why)
    {
        if (cur_.key.empty()) return;
        std::ostringstream s;
        s << "{\"key\":\"" << cur_.key << "\",\"why\":\"" << why << "\",\"held_s\":" << num(now - cur_.t0)
          << ",\"predicted_gain_m3\":" << num(cur_.gain_m3) << ",\"seen_m3\":" << num(seenOf(cur_.gain_pts)) << "}";
        event("region_end", s.str());
        cur_ = Cur();
    }

    void publishTarget(const SteerOutput& o)
    {
        const double now = ros::Time::now().toSec();
        const bool same = o.target == target_on_ && (!o.target || (o.target_xy - target_xy_).norm() < 0.5);
        if (same && now - target_t_ < 1.0) return;
        target_on_ = o.target;
        target_xy_ = o.target_xy;
        target_t_ = now;
        geometry_msgs::PointStamped p;
        p.header.stamp = ros::Time::now();
        p.header.frame_id = robot_ + "/map";
        const double nan = std::numeric_limits<double>::quiet_NaN();
        p.point.x = o.target ? o.target_xy.x() : nan;
        p.point.y = o.target ? o.target_xy.y() : nan;
        p.point.z = o.target ? pos_.z() : nan;
        target_pub_.publish(p);
    }
    void publishAssign(bool on)
    {
        const double now = ros::Time::now().toSec();
        std::vector<std::array<float, 4>> pts;
        if (on)
            for (const auto& k : agent_->keys()) {
                const std::string w = agent_->winner(k);
                if (w.empty()) continue;
                auto c = agent_->keyCentre(k);
                if (!c) continue;
                pts.push_back({float(c->x()), float(c->y()), float(pos_.z()), w == robot_ ? 1.f : 0.f});
            }
        if (pts == assign_last_ && now - assign_t_ < 1.0) return;
        assign_last_ = pts;
        assign_t_ = now;
        sensor_msgs::PointCloud2 msg;
        msg.header.stamp = ros::Time::now();
        msg.header.frame_id = robot_ + "/map";
        sensor_msgs::PointCloud2Modifier mod(msg);
        mod.setPointCloud2Fields(4, "x", 1, sensor_msgs::PointField::FLOAT32, "y", 1, sensor_msgs::PointField::FLOAT32,
                                 "z", 1, sensor_msgs::PointField::FLOAT32, "intensity", 1, sensor_msgs::PointField::FLOAT32);
        mod.resize(pts.size());
        sensor_msgs::PointCloud2Iterator<float> x(msg, "x"), y(msg, "y"), z(msg, "z"), i(msg, "intensity");
        for (const auto& p : pts) {
            *x = p[0]; *y = p[1]; *z = p[2]; *i = p[3];
            ++x; ++y; ++z; ++i;
        }
        assign_pub_.publish(msg);
    }

    void event(const std::string& name, const std::string& body, bool publish = true)
    {
        std::ostringstream s;
        s << "{\"event\":\"" << name << "\",\"robot\":\"" << robot_ << "\",\"stamp_s\":" << num(ros::Time::now().toSec())
          << ",\"data\":" << body << "}";
        if (log_.is_open()) log_ << s.str() << "\n" << std::flush;
        if (publish) {
            std_msgs::String m;
            m.data = s.str();
            status_pub_.publish(m);
        }
    }

    ros::NodeHandle nh_, pn_;
    std::vector<ros::Subscriber> subs_;
    ros::Publisher auction_pub_, terrain_pub_, target_pub_, assign_pub_, status_pub_, assigned_pub_;
    ros::Timer timer_;
    std::mutex mu_;
    std::string robot_;
    std::vector<std::string> mates_;
    bool enabled_ = true;
    double plan_period_ = 5, terrain_period_ = 2;
    Params P_;
    RobotConfig cfg_;
    TerrainLayer layer_;
    std::unique_ptr<Agent> agent_;
    Steer steer_{P_};
    std::string last_bids_;
    std::ofstream log_;
    // own state
    Eigen::Vector3d pos_ = Eigen::Vector3d::Zero(), last_pos_ = Eigen::Vector3d::Zero();
    bool have_pose_ = false;
    double last_t_ = 0, moving_s_ = 0, speed_ = 0.3;
    Track track_;
    std::vector<KnownCell> own_cells_;
    // teammates
    std::map<std::string, Eigen::Matrix4d> T_own_mate_;
    std::map<std::string, std::vector<KnownCell>> mate_cells_;
    std::map<std::string, TerrainCells> mate_layer_;
    std::map<std::string, Body> mate_body_;
    std::map<std::string, Eigen::Vector3d> mate_pos_;
    std::map<std::string, Track> mate_track_;
    std::set<std::string> team_;
    // rendezvous
    bool hold_ = false, post_join_guidance_ = false, guidance_active_ = false;
    WaitPhase wait_ = WaitPhase::kNone;
    // plans
    std::unique_ptr<RegionPlanner> round_pl_, fresh_pl_;
    std::shared_ptr<RoundResult> round_res_, fresh_res_;
    double fresh_t_ = 0, cur_seen_ = -1.0;  // when fresh_res_ was made; the held region's seen part then
    std::shared_ptr<BundleValue> round_value_;
    struct Cur
    {
        std::string key;
        double t0 = 0, way_m = 0, gain_m3 = 0, predicted_s = 0;
        std::vector<Eigen::Vector3d> gain_pts;
    } cur_;
    // timers and outputs
    double team_sent_ = -1e9, terrain_t_ = -1e9, plan_t_ = -1e9, status_t_ = -1e9, target_t_ = -1e9, assign_t_ = -1e9;
    bool target_on_ = false;
    Eigen::Vector2d target_xy_ = Eigen::Vector2d::Zero();
    std::vector<std::array<float, 4>> assign_last_;
    std::uint64_t terrain_out_bytes_ = 0, terrain_in_bytes_ = 0;
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "coop_node");
    try {
        CoopNode node;
        ros::AsyncSpinner spinner(2);
        spinner.start();
        ros::waitForShutdown();
    } catch (const std::exception& e) {
        ROS_FATAL("coop_node: %s", e.what());
        return 1;
    }
    return 0;
}
