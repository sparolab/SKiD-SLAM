// ROS 2 port of exploration/envs/common/ros1/skid_rendezvous/src/rssi_planner_inlet_node.cpp (node
// rssi_planner_inlet). Same parameters, topics, log and behaviour; what differs is ROS itself: latched publishers are
// transient_local (depth = ROS 1 queue size), queue sizes are QoS depths, times are ROS 1 toSec() seconds
// (sec + 1e-9 nsec) of the node clock (sim time with use_sim_time) and stamps are made as ros::Time::fromSec
// (skid_rendezvous/stamp.hpp), the 0.1 s timer runs on the node clock, one thread as ros::spin(). The state
// estimation subscription has no tcpNoDelay hint (no ROS 2 equivalent). rf_arrival_hold_dbm / rf_arrival_touch_dbm
// are read as strings as in ROS 1 (empty = off) and also accept a number.
//
// ROS 1 header comment:
// RSSI inlet of one robot whose exploration planner is GBPlanner 3 or CUTE (SKID_RSSI_GBPLANNER=true).
//
// The guidance itself is inside the planner (gbplanner/rssi_guidance.h: the RSSI term of the local path choice
// and of the global frontier choice). This node is what must stay outside of it:
//
//   1. the cue's consumer contract. /<robot>/rssi_viewpoint_cue is JSON with a source, frame and origin
//      contract that TARE checks in RssiCueCallback. The same checks run here, and the planner receives the
//      accepted cue as one typed message (geometry_msgs/Vector3Stamped: (x, y) = direction of growing signal
//      scaled by signal_confidence, z = progress_reference_m, stamp = time of the RF measurement). An
//      unusable cue is forwarded as a zero vector.
//   2. the arrival judge. With TARE it is part of the planner node (rf_arrival_state.h). Here the same
//      class judges the same /<robot>/rf_arrival_sample and publishes /<robot>/rf_arrival_hold as TARE
//      does: rssi_gradient_exploration ends the robot's task on it and stops the robot through final_stop.
//   3. the return to the arrival point after the touch (SKID_TOUCH_DBM): a drive to a known point, not a
//      preference among exploration paths. As in TARE the point itself is the waypoint;
//      /<robot>/rf_arrival_retreat carries it while the judge asks for it and gbplanner_robot_bridge.py
//      publishes it in place of the planner's look-ahead point.
//
//   4. with target_enabled (SKID_RSSI_ANCHOR_ESTIMATE): the RSSI node's estimate of where the RF source is
//      (/<robot>/rssi_anchor_estimate, rssi_anchor_estimate_v1), checked like the cue and handed to the planner
//      as /<robot>/gbplanner/rssi_target (PointStamped: x, y, z = radius of the estimate in metres).
//
//   5. with whole_team_rendezvous (SKID_WHOLE_TEAM_RENDEZVOUS, default false = none of this): after this robot's
//      join, the guidance toward the anchor goes on until its own merge holds the whole team (the planner keeps the
//      anchor side eligible: gbplanner rssi_whole_team); at the hold level the robot holds (rf_arrival_hold) until
//      the whole team is joined or whole_team_max_wait_s has passed, then explores and never returns by itself;
//      a joined teammate closer than whole_team_spacing_m at the hold is kept at a distance (skid_rendezvous/
//      whole_team_hold.hpp). Events whole_team_* in the log.
//
//   6. with whole_team_rendezvous and whole_team_wait explore (the default under it; hold = the standing hold
//      before): a robot held at the hold level, before or after its join, waits by nearby exploration bounded by
//      return time instead of standing (skid_rendezvous/wait_excursion.hpp): the arrival judge is paused, not
//      released, during a trip; the way back and the ring fallback go out on rf_arrival_retreat; teammates'
//      arrival messages come from skid_merge (/<robot>/skid/mate_anchor_level, from the keyframes the link
//      delivers). Events wait_* in the log.
//
//   log  <log_dir>/<robot>_rssi_inlet.jsonl: judge transitions, a state line per second, and the planner's
//        own report of every local planning step (/<robot>/gbplanner/rssi_status).
//
// TARE's headers are compiled in unchanged (rf_arrival_state.h, rssi_viewpoint_scoring.h): one judge and one
// cue contract for every planner.

#include "local_coverage_planner/rf_arrival_state.h"
#include "local_coverage_planner/rssi_viewpoint_scoring.h"
#include "skid_rendezvous/wait_excursion.hpp"
#include "skid_rendezvous/whole_team_hold.hpp"

#include "skid_rendezvous/stamp.hpp"

#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <json/json.h>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

#include <cstring>
#include <algorithm>
#include <deque>
#include <map>
#include <fstream>
#include <sstream>
#include <cstdint>
#include <limits>
#include <memory>
#include <set>
#include <string>
#include <type_traits>
#include <vector>

namespace {
bool Parse(const std::string& text, Json::Value* value) {
  Json::CharReaderBuilder reader;
  reader["rejectDupKeys"] = true;
  reader["failIfExtra"] = true;
  std::string errors;
  std::istringstream stream(text);
  return Json::parseFromStream(reader, stream, value, &errors) && value->isObject();
}
// Seconds as ROS 1's ros::Time::toSec() computes them (sec + 1e-9 nsec), not rclcpp's (1e-9 ns).
double RosSec(std::int64_t ns) {
  const std::int64_t sec = ns >= 0 ? ns / 1000000000 : -((-ns + 999999999) / 1000000000);
  return double(sec) + 1e-9 * double(ns - sec * 1000000000);
}
std::string Encode(const Json::Value& value) {
  Json::StreamWriterBuilder writer;
  writer["indentation"] = "";
  writer["precision"] = 9;
  return Json::writeString(writer, value);
}
}  // namespace

class RssiPlannerInlet : public rclcpp::Node {
 public:
  RssiPlannerInlet() : rclcpp::Node("rssi_planner_inlet") {
    Param("robot", robot_, std::string());
    if (robot_.empty()) throw std::invalid_argument("~robot is required");
    Param("frame_id", frame_, robot_ + "/map");
    Param("rssi_source_mode", source_mode_, "fixed_anchor");
    Param("rssi_source_id", source_id_, "anchor_1");
    Param("independent_rssi", independent_, false);
    Param("target_enabled", target_enabled_, false);
    Param("fixed_target_enabled", fixed_target_enabled_, false);
    Param("fixed_target_x", fixed_target_x_, 0.0);
    Param("fixed_target_y", fixed_target_y_, 0.0);
    Param("clock_tolerance_s", clock_tolerance_, 0.0);
    Param("cue_hold_s", cue_hold_, 2.0);
    Param("cue_min_signal_confidence", cue_min_signal_confidence_, 0.0);
    // The shared cue contract keeps a 0.5 s pose-freshness check.  In the
    // simulation, however, a valid RF sample can arrive after one overloaded
    // planner tick while still being well inside the 10 s RF validity window.
    // Pre-fusion may use that causal cue; it must not fall back to exploration
    // merely because the consumer tick lagged by a short amount.
    Param("premerge_pose_tolerance_s", premerge_pose_tolerance_, 2.0);

    // The arrival thresholds, read exactly as tare_planner reads them: an empty value disables the phase.
    rf_arrival::Config arrival;
    // ROS 1 read them as strings (type="str" in the launch files); a number is taken as well.
    auto dbm = [this](const char* name) {
      rcl_interfaces::msg::ParameterDescriptor any;
      any.dynamic_typing = true;
      const auto value = declare_parameter(name, rclcpp::ParameterValue(std::string()), any);
      if (value.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) return value.get<double>();
      if (value.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) return double(value.get<std::int64_t>());
      const std::string text = value.get_type() == rclcpp::ParameterType::PARAMETER_STRING ? value.get<std::string>() : "";
      return text.empty() ? std::numeric_limits<double>::quiet_NaN() : std::atof(text.c_str());
    };
    arrival.hold_dbm = dbm("rf_arrival_hold_dbm");
    arrival.touch_dbm = dbm("rf_arrival_touch_dbm");
    Param("rf_arrival_touch_timeout_s", arrival.touch_timeout_s, 25.0);
    Param("rf_arrival_release_timeout_s", arrival.release_timeout_s,
             std::numeric_limits<double>::infinity());
    arrival_ = rf_arrival::State(arrival);
    hold_dbm_ = arrival.hold_dbm;
    // After this robot joins the team, its guidance toward the anchor goes on while a teammate is not joined yet
    // and until this robot has reached the hold level once: a robot waiting at the anchor is merged only when a
    // joined robot drives past it, which without this was left to the robot's momentum (a recorded run: the
    // Scout passed 7.4 m from the waiting drone and the drone never joined). No hold after the join.
    Param("guide_until_team_joined", guide_until_team_joined_, false);
    std::string team;
    Param("team", team, "");
    for (std::size_t start = 0; start <= team.size();) {
      const auto end = std::min(team.find(',', start), team.size());
      if (end > start) team_joined_[team.substr(start, end - start)] = false;
      start = end + 1;
    }
    // Whole-team rendezvous (off by default; off = this node as before).
    Param("whole_team_rendezvous", whole_team_, false);
    skid_rendezvous::WholeTeamConfig whole_team;
    whole_team.hold_dbm = arrival.hold_dbm;
    Param("whole_team_max_wait_s", whole_team.max_wait_s, 200.0);
    Param("whole_team_spacing_m", whole_team.spacing_m, 2.0);
    Param("whole_team_spacing_timeout_s", whole_team.spacing_timeout_s, 30.0);
    whole_team_hold_ = skid_rendezvous::WholeTeamHold(whole_team);
    // How a held robot waits (whole-team rendezvous only): explore (default) = nearby trips bounded by return time;
    // hold = the standing hold before. Development selector for the before/after comparison.
    std::string wait_mode;
    Param("whole_team_wait", wait_mode, "explore");
    if (wait_mode != "explore" && wait_mode != "hold") throw std::invalid_argument("~whole_team_wait: explore or hold");
    wait_on_ = whole_team_ && !independent_ && wait_mode == "explore";
    skid_rendezvous::WaitConfig wait;
    wait.hold_dbm = arrival.hold_dbm;
    wait.limit_s = whole_team.max_wait_s;
    Param("wait_return_s", wait.return_s, 45.0);
    Param("wait_dwell_s", wait.dwell_s, 10.0);
    Param("wait_check_s", wait.check_s, 15.0);
    Param("wait_revisit_s", wait.revisit_s, 100.0);
    Param("wait_prior_speed", wait.prior_speed, 0.3);
    Param("wait_ring_max_m", wait.ring_max_m, 6.0);
    wait_ = skid_rendezvous::WaitExcursion(wait, robot_);

    std::string log_dir;
    Param("log_dir", log_dir, "");
    if (!log_dir.empty()) {
      log_.open(log_dir + "/" + robot_ + "_rssi_inlet.jsonl", std::ios::app);
      if (!log_) RCLCPP_ERROR_STREAM(get_logger(), "rssi_planner_inlet: cannot open the log in " << log_dir);
    }

    const std::string ns = "/" + robot_;
    cue_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(ns + "/gbplanner/rssi_cue", rclcpp::QoS(1).transient_local());
    // Let the cooperative steering layer know when RSSI guidance is really
    // available.  Without this signal it cannot distinguish an active RSSI
    // rendezvous from the fixed meeting-point fallback.
    guidance_active_pub_ = create_publisher<std_msgs::msg::Bool>(ns + "/rssi_guidance_active", rclcpp::QoS(1).transient_local());
    hold_pub_ = create_publisher<std_msgs::msg::Bool>(ns + "/rf_arrival_hold", rclcpp::QoS(1).transient_local());
    // Latched: true while this robot's guidance goes on after its join; false from its join (or once that guidance
    // ends, or when the pre-merge phase ends without a join) on; nothing before. heha_robot_bridge.py
    // (SKID_HEHA_GUIDE_UNTIL_TEAM_JOINED) follows it.
    guidance_pub_ = create_publisher<std_msgs::msg::Bool>(ns + "/rssi_post_join_guidance", rclcpp::QoS(1).transient_local());
    retreat_pub_ = create_publisher<geometry_msgs::msg::PointStamped>(ns + "/rf_arrival_retreat", rclcpp::QoS(1));
    if (target_enabled_) {
      target_pub_ = create_publisher<geometry_msgs::msg::PointStamped>(ns + "/gbplanner/rssi_target", rclcpp::QoS(1));
      Subscribe(ns + "/rssi_anchor_estimate", 2, &RssiPlannerInlet::OnAnchorEstimate, true);  // latched
    }
    Subscribe(ns + "/rssi_viewpoint_cue", 5, &RssiPlannerInlet::OnCue, true);  // latched
    Subscribe(ns + "/rf_arrival_sample", 512, &RssiPlannerInlet::OnSample);
    Subscribe(ns + "/state_estimation", 5, &RssiPlannerInlet::OnOdometry);   // ROS 1: tcpNoDelay
    Subscribe(ns + "/gbplanner/rssi_status", 50, &RssiPlannerInlet::OnPlannerStatus);
    if (!independent_)
      Subscribe(ns + "/gradient_only_premerge_active", 1, &RssiPlannerInlet::OnPremerge, true);  // latched
    // Cooperative stage of the GBPlanner family (SKID_GB_COOP): the team node says when this robot's frame is
    // joined to the team's; that ends its pre-merge phase like the verified joint map does.
    if (!independent_) Subscribe(ns + "/coop/joined", 1, &RssiPlannerInlet::OnJoined, true);  // latched (coop_view)
    if (!independent_ && (guide_until_team_joined_ || whole_team_))
      for (const auto& mate : team_joined_)
        if (mate.first != robot_)
          subs_.push_back(create_subscription<std_msgs::msg::Bool>("/" + mate.first + "/coop/joined", rclcpp::QoS(1).transient_local(),
              [this, name = mate.first](const std_msgs::msg::Bool::ConstSharedPtr& m) { if (m->data) team_joined_[name] = true; }));

    // The joined teammates' poses in this robot's frame (coop_view, from what they share over the link): the
    // spacing at the hold.
    if (!independent_ && whole_team_ && whole_team.spacing_m > 0)
      Subscribe(ns + "/gbplanner/coop/mate", 20, &RssiPlannerInlet::OnMate);
    if (wait_on_)
      Subscribe(ns + "/skid/mate_anchor_level", 50, &RssiPlannerInlet::OnMateLevel);

    Json::Value started;
    started["event"] = "started";
    started["independent_rssi"] = independent_;
    started["hold_dbm"] = arrival_.Enabled() ? Json::Value(arrival.hold_dbm) : Json::Value();
    started["touch_dbm"] = arrival_.TouchEnabled() ? Json::Value(arrival.touch_dbm) : Json::Value();
    if (whole_team_) {
      Json::Value config;
      config["max_wait_s"] = whole_team.max_wait_s;
      config["spacing_m"] = whole_team.spacing_m;
      config["spacing_timeout_s"] = whole_team.spacing_timeout_s;
      config["wait"] = wait_mode;
      if (wait_on_) {
        config["wait_return_s"] = wait.return_s;
        config["wait_dwell_s"] = wait.dwell_s;
        config["wait_check_s"] = wait.check_s;
        config["wait_revisit_s"] = wait.revisit_s;
        config["wait_prior_speed"] = wait.prior_speed;
        config["wait_ring_max_m"] = wait.ring_max_m;
        config["wait_limit_s"] = wait.limit_s;
      }
      started["whole_team_rendezvous"] = config;
    }
    Log(started, 0.);
    timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(0.1), [this] { Tick(); });
  }

 private:
  void OnCue(const std_msgs::msg::String::ConstSharedPtr& message) {
    // The consumer contract of tare_planner's RssiCueCallback: an invalid message invalidates the cue.
    const rssi_viewpoint::Cue held = cue_;
    cue_.usable = false;
    Json::Value value;
    if (!Parse(message->data, &value) || !value["schema"].isString() ||
        value["schema"].asString() != "rssi_viewpoint_cue_v1" || !value["frame_id"].isString() ||
        !value["origin_epoch"].isUInt64() || !value["usable"].isBool() ||
        !value["origin_source_stamp_s"].isNumeric() || !value["stamp_s"].isNumeric()) return;
    const bool fixed = source_mode_ == "fixed_anchor";
    if (fixed && (!value["rf_source_mode"].isString() || value["rf_source_mode"].asString() != "fixed_anchor" ||
                  !value["rf_source_id"].isString() || value["rf_source_id"].asString() != source_id_)) return;
    const double publish_stamp = value["stamp_s"].asDouble();
    // The RSSI node stamps the cue with its own simulation clock; TARE's contract drops a cue stamped ahead of
    // the consumer's clock. Counted in the state record (measured: 1 of 1166 messages under load); a lead of up
    // to clock_tolerance_s can be accepted as clock lag (default 0 = TARE's contract).
    const double clock = RosNow();
    ++cue_messages_;
    if (std::isfinite(publish_stamp) && publish_stamp > clock) {
      ++cue_ahead_;
      cue_ahead_max_ = std::max(cue_ahead_max_, publish_stamp - clock);
      if (publish_stamp - clock <= clock_tolerance_) clock_floor_ = std::max(clock_floor_, publish_stamp);
    }
    const double now = Now();
    const double origin_stamp = value["origin_source_stamp_s"].asDouble();
    const auto origin_epoch = value["origin_epoch"].asUInt64();
    if (value["frame_id"].asString() != frame_ || origin_epoch == 0 || !std::isfinite(publish_stamp) ||
        !std::isfinite(origin_stamp) || origin_stamp <= 0 || origin_stamp > publish_stamp || publish_stamp > now ||
        publish_stamp < cue_last_publish_ || origin_stamp < cue_last_origin_ ||
        (origin_stamp == cue_last_origin_ && origin_epoch != cue_last_epoch_)) return;
    if (origin_stamp > cue_last_origin_) cue_last_source_ = 0;
    cue_last_publish_ = publish_stamp; cue_last_origin_ = origin_stamp; cue_last_epoch_ = origin_epoch;
    if (!value["usable"].asBool()) {
      // Between two RF samples the RSSI node republishes the cue on every pose update, and from the second or
      // third of them on as unusable (no current history context) until the next sample: at 2.5 samples per
      // second or fewer the cue is then missing for about half of the time, whenever the planner happens to
      // plan. The last usable cue is kept for cue_hold_s after its RF measurement (0 = TARE's contract: gone
      // at once); its age still lowers its weight in the planner.
      if (held.usable && now - held.source_stamp <= cue_hold_) { cue_ = held; cue_denied_ = true; ++cue_held_; }
      return;
    }
    if (!value["source_stamp_s"].isNumeric() ||
        !value["own_pose_source_stamp_s"].isNumeric() ||
        (!fixed && !value["peer_pose_source_stamp_s"].isNumeric()) || !value["vector_xy"].isArray() ||
        value["vector_xy"].size() != 2 || !value["vector_xy"][0].isNumeric() || !value["vector_xy"][1].isNumeric())
      return;
    rssi_viewpoint::Cue cue;
    double progress_reference = 3.;
    if (fixed && value.isMember("progress_reference_m")) {
      if (!value["progress_reference_m"].isNumeric()) return;
      progress_reference = value["progress_reference_m"].asDouble();
      if (!std::isfinite(progress_reference) || progress_reference < .5 || progress_reference > 3.) return;
    }
    if (value.isMember("signal_confidence")) {
      if (!value["signal_confidence"].isNumeric()) return;
      cue.signal_confidence = value["signal_confidence"].asDouble();
      if (!std::isfinite(cue.signal_confidence) || cue.signal_confidence < 0 || cue.signal_confidence > 1) return;
    }
    cue.source_mode = source_mode_;
    cue.source_id = fixed ? source_id_ : value.get("rf_source_id", "").asString();
    cue.usable = true;
    cue.frame = value["frame_id"].asString();
    cue.origin_epoch = std::to_string(origin_epoch);
    cue.origin_stamp = origin_stamp;
    cue.source_stamp = value["source_stamp_s"].asDouble();
    cue.publish_stamp = publish_stamp;
    cue.own_pose_stamp = value["own_pose_source_stamp_s"].asDouble();
    if (!fixed) cue.peer_pose_stamp = value["peer_pose_source_stamp_s"].asDouble();
    cue.gx = value["vector_xy"][0].asDouble();
    cue.gy = value["vector_xy"][1].asDouble();
    if (cue.source_stamp < cue_last_source_) return;
    if (rssi_viewpoint::AgeDecay(cue, frame_, now) > 0) {
      cue_last_source_ = cue.source_stamp;
      progress_reference_ = progress_reference;
      cue_ = cue;
      cue_denied_ = false;
    }
  }

  void OnAnchorEstimate(const std_msgs::msg::String::ConstSharedPtr& message) {
    Json::Value value;
    if (!Parse(message->data, &value) || !value["schema"].isString() ||
        value["schema"].asString() != "rssi_anchor_estimate_v1" || !value["frame_id"].isString() ||
        value["frame_id"].asString() != frame_ || !value["usable"].isBool() || !value["stamp_s"].isNumeric() ||
        !value["xy"].isArray() || value["xy"].size() != 2 || !value["xy"][0].isNumeric() ||
        !value["xy"][1].isNumeric() || !value["radius_m"].isNumeric()) return;
    if (source_mode_ == "fixed_anchor" &&
        (!value["rf_source_id"].isString() || value["rf_source_id"].asString() != source_id_)) return;
    const double now = RosNow(), stamp = value["stamp_s"].asDouble();
    const double x = value["xy"][0].asDouble(), y = value["xy"][1].asDouble(), radius = value["radius_m"].asDouble();
    if (!std::isfinite(stamp) || stamp > now + 0.5 || !std::isfinite(x) || !std::isfinite(y) || !(radius >= 0)) return;
    const bool usable = value["usable"].asBool();
    // Like the cue, the target ends with the pre-merge phase (fleet); the planner drops it when it gets no more.
    const bool relayed = usable && (independent_ || premerge_active_ || post_join_guidance_);
    if (relayed) {
      geometry_msgs::msg::PointStamped target;
      target.header.frame_id = frame_;
      target.header.stamp = skid_rendezvous::stampFromSec(stamp);
      target.point.x = x; target.point.y = y; target.point.z = radius;
      target_pub_->publish(target);
    }
    Json::Value event;
    event["event"] = "target";
    event["usable"] = usable;
    event["relayed"] = relayed;
    event["xy"] = Point(x, y);
    event["radius_m"] = radius;
    event["samples"] = value["samples"]; event["baseline_m"] = value["baseline_m"];
    event["rms_db"] = value["rms_db"]; event["p0_dbm"] = value["p0_dbm"];
    event["pose"] = Point(x_, y_);
    Log(event, now);
  }

  void OnSample(const std_msgs::msg::String::ConstSharedPtr& message) {
    // tare_planner's RefreshArrivalSamples, sample by sample.
    Json::Value value;
    if (!Parse(message->data, &value) || value["schema"] != "rf_arrival_sample_v1" || value["frame_id"] != frame_ ||
        !value["origin_epoch"].isUInt64() || !value["origin_source_stamp_s"].isNumeric() ||
        !value["source_stamp_s"].isNumeric() || !value["rssi_dbm"].isNumeric() ||
        value["rf_source_mode"] != source_mode_ || !value["rf_source_id"].isString() ||
        (source_mode_ == "fixed_anchor" && value["rf_source_id"] != source_id_)) return;
    const double now = RosNow();
    const double origin = value["origin_source_stamp_s"].asDouble();
    const double stamp = value["source_stamp_s"].asDouble(), level = value["rssi_dbm"].asDouble();
    const auto epoch = value["origin_epoch"].asUInt64();
    if (!std::isfinite(origin) || !std::isfinite(stamp) || !std::isfinite(level) || epoch == 0 || origin <= 0 ||
        origin > stamp || stamp > now || now - stamp > arrival_.GetConfig().max_sample_age_s ||
        origin < sample_origin_ || (origin == sample_origin_ && epoch != sample_epoch_)) return;
    if (origin > sample_origin_) {
      arrival_ = rf_arrival::State(arrival_.GetConfig());
      sample_stamp_ = 0; sample_origin_ = origin; sample_epoch_ = epoch;
      levels_.clear();
    }
    if (stamp <= sample_stamp_) return;
    sample_stamp_ = stamp;
    arrival_.AddSample(level, stamp);
    levels_.push_back(level);
    while (levels_.size() > 5) levels_.pop_front();
  }

  void OnOdometry(const nav_msgs::msg::Odometry::ConstSharedPtr& message) {
    const auto& p = message->pose.pose.position;
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) return;
    x_ = p.x; y_ = p.y; z_ = p.z;
    pose_stamp_ = skid_rendezvous::stampSec(message->header.stamp);
  }


  void OnJoined(const std_msgs::msg::Bool::ConstSharedPtr& message) {
    if (message->data && premerge_active_) {   // one-way as well
      premerge_active_ = false;
      ClearRssiTarget();
      post_join_guidance_ = (guide_until_team_joined_ || whole_team_) && !TeamJoined();
      Json::Value event;
      event["event"] = "joined_team";
      event["guidance_continues"] = post_join_guidance_;
      if (whole_team_) {
        whole_team_hold_.Start(RosNow(), TeamJoined());
        event["whole_team_rendezvous"] = true;
        event["mates_joined"] = MatesJoined();
      }
      Log(event, RosNow());
      PublishPostJoinGuidance();
    }
  }

  void OnMate(const nav_msgs::msg::Odometry::ConstSharedPtr& message) {
    const auto& p = message->pose.pose.position;
    if (message->child_frame_id.empty() || message->header.frame_id != frame_ ||
        !std::isfinite(p.x + p.y + p.z)) return;
    skid_rendezvous::MatePose& mate = mates_[message->child_frame_id];
    mate.name = message->child_frame_id;
    mate.x = p.x; mate.y = p.y; mate.z = p.z;
    mate.stamp = skid_rendezvous::stampSec(message->header.stamp);
  }

  // A teammate's own anchor level at its keyframe (skid_merge, from the keyframes the link delivers).
  void OnMateLevel(const std_msgs::msg::String::ConstSharedPtr& message) {
    Json::Value value;
    if (!Parse(message->data, &value) || value["schema"] != "mate_anchor_level_v1" || !value["robot"].isString() ||
        !value["stamp_s"].isNumeric() || !value["level_dbm"].isNumeric()) return;
    const std::string mate = value["robot"].asString();
    if (mate == robot_ || !team_joined_.count(mate)) return;
    wait_.MateLevel(mate, value["stamp_s"].asDouble(), value["level_dbm"].asDouble());
  }

  // The teammates not joined to this robot in its view: before its join all of them; after it, those whose own
  // join (coop/joined) has not come.
  std::set<std::string> Unjoined() const {
    std::set<std::string> out;
    for (const auto& mate : team_joined_)
      if (mate.first != robot_ && (premerge_active_ || !mate.second)) out.insert(mate.first);
    return out;
  }

  void LogWait(const skid_rendezvous::WaitExcursion::Output& out, double now) {
    for (const auto& e : out.events) {
      Json::Value event;
      event["event"] = e.name;
      if (!e.cause.empty()) event["cause"] = e.cause;
      event["value"] = Number(e.value);
      event["pose"] = Point(x_, y_);
      event["anchor"] = Point(wait_.anchor_x(), wait_.anchor_y());
      event["phase"] = skid_rendezvous::WaitExcursion::Name(wait_.phase());
      event["speed"] = wait_.Speed();
      event["joined"] = !premerge_active_;
      event["rssi_dbm"] = Number(Level());
      if (out.goal) event["goal"] = Point(out.gx, out.gy);
      RCLCPP_WARN_STREAM(get_logger(), robot_ << ": wait " << e.name << (e.cause.empty() ? "" : " (" + e.cause + ")"));
      Log(event, now);
    }
  }

  Json::Value MatesJoined() const {
    Json::Value list(Json::arrayValue);
    for (const auto& mate : team_joined_)
      if (mate.first != robot_ && mate.second) list.append(mate.first);
    return list;
  }

  // Whole-team rendezvous, once per tick after the join: the hold state machine and its log.
  bool WholeTeamStep(double now, bool* hold, bool* goal, double* gx, double* gy, double* gz) {
    std::vector<skid_rendezvous::MatePose> mates;
    for (const auto& item : mates_) mates.push_back(item.second);
    const double level = Level();
    const auto out = whole_team_hold_.Step(now, level, TeamJoined(), x_, y_, z_, mates);
    using Event = skid_rendezvous::WholeTeamHold::Event;
    for (const Event e : out.events) {
      Json::Value event;
      event["pose"] = Point(x_, y_);
      event["rssi_dbm"] = Number(level);
      event["mates_joined"] = MatesJoined();
      if (e == Event::kArrival) {
        event["event"] = "whole_team_arrival";
        event["hold_dbm"] = hold_dbm_;
      } else if (e == Event::kSpacingStart) {
        event["event"] = "whole_team_spacing";
        event["mate"] = whole_team_hold_.nearest();
        event["distance_m"] = whole_team_hold_.spacing_from();
        event["goal"] = Point(out.gx, out.gy);
      } else if (e == Event::kHoldStart) {
        event["event"] = "whole_team_hold_start";
        event["max_wait_s"] = whole_team_hold_.config().max_wait_s;
        event["spacing_timed_out"] = whole_team_hold_.spacing_timed_out();
        const double nearest = whole_team_hold_.Nearest(now, x_, y_, z_, mates, nullptr, nullptr, nullptr);
        event["nearest_mate_m"] = Number(nearest);
      } else {
        event["event"] = "whole_team_release";
        event["cause"] = e == Event::kReleaseMaxWait ? "max_wait" : "team_joined";
        event["held_s"] = whole_team_hold_.hold_since() >= 0 ? Json::Value(now - whole_team_hold_.hold_since())
                                                             : Json::Value();
      }
      RCLCPP_WARN_STREAM(get_logger(), robot_ << ": whole-team rendezvous " << event["event"].asString());
      Log(event, now);
    }
    *hold = out.hold;
    *goal = out.goal;
    *gx = out.gx; *gy = out.gy; *gz = out.gz;
    return out.guidance;
  }

  void OnPremerge(const std_msgs::msg::Bool::ConstSharedPtr& message) {
    // One-way, as in tare_planner: only the verified joint map sends false.
    if (!message->data && premerge_active_) {
      premerge_active_ = false;
      ClearRssiTarget();
      Json::Value event;
      event["event"] = "premerge_ended";
      if (wait_on_) {
        // Waiting by exploration (whole_team_wait explore): the verified joint map can end the pre-merge phase
        // before this robot's coop/joined comes (the robot whose join completes the team). As OnJoined does, the
        // whole-team hold starts here (released at once when the team is joined), so that its release ends the
        // wait; without it the wait went on after the join (anchor_run_qe2h41, drone). hold: unchanged (nothing
        // to hold once the team is joined).
        post_join_guidance_ = !TeamJoined();
        whole_team_hold_.Start(RosNow(), TeamJoined());
        event["whole_team_rendezvous"] = true;
        event["mates_joined"] = MatesJoined();
      }
      Log(event, RosNow());
      PublishPostJoinGuidance();   // false unless waiting (above): the phase ended before a join
    }
  }

  void ClearRssiTarget() {
    if (!target_enabled_) return;
    geometry_msgs::msg::PointStamped target;
    target.header.frame_id = frame_;
    // rssiTargetFresh() rejects this immediately, while keeping the message
    // finite for the ROS callback contract.
    target.header.stamp = skid_rendezvous::stampFromSec(0.0);
    target.point.x = x_;
    target.point.y = y_;
    target.point.z = 0.0;
    target_pub_->publish(target);
  }

  void OnPlannerStatus(const std_msgs::msg::String::ConstSharedPtr& message) {
    Json::Value value;
    if (!Parse(message->data, &value) || value["schema"] != "gbplanner_rssi_status_v1") return;
    ++steps_;
    if (value["active"].asBool()) ++steps_active_;
    if (value["changed"].asBool()) ++steps_changed_;
    if (value["rescued"].asBool()) ++steps_rescued_;
    Json::Value event;
    event["event"] = "planner_step";
    event["step"] = value;
    event["pose"] = Point(x_, y_);
    event["rssi_dbm"] = Number(Level());
    Log(event, RosNow());
  }

  double Level() const {
    if (levels_.empty()) return std::numeric_limits<double>::quiet_NaN();
    std::vector<double> sorted(levels_.begin(), levels_.end());
    std::sort(sorted.begin(), sorted.end());
    return sorted[sorted.size() / 2];
  }

  void Tick() {
    const double now = Now();
    if (now <= 0) return;
    const bool judged = independent_ || premerge_active_;   // the arrival judge (hold) ends at the join
    bool whole_team_hold = false, whole_team_goal = false;
    double goal_x = 0, goal_y = 0, goal_z = 0;
    if (whole_team_ && post_join_guidance_) {
      if (!WholeTeamStep(now, &whole_team_hold, &whole_team_goal, &goal_x, &goal_y, &goal_z)) {
        post_join_guidance_ = false;   // released: never again
        PublishPostJoinGuidance();
      }
    } else if (post_join_guidance_) {
      const double level = Level();
      const char* why = TeamJoined() ? "team_joined" : (std::isfinite(level) && std::isfinite(hold_dbm_) &&
                                                         level >= hold_dbm_) ? "hold_level_reached" : nullptr;
      if (why) {
        post_join_guidance_ = false;
        PublishPostJoinGuidance();
        Json::Value event;
        event["event"] = "post_join_guidance_ended";
        event["why"] = why;
        event["pose"] = Point(x_, y_);
        event["rssi_dbm"] = Number(level);
        Log(event, now);
      }
    }
    // after a wait that ended before the join (limit): normal exploration, without the cue (wait_excursion.hpp
    // brings the robot back to the anchor point it keeps)
    const bool active = (judged && !(wait_on_ && wait_.released())) || post_join_guidance_;

    // 1. The cue for the planner; the guidance ends with the pre-merge phase, as TARE's.
    const char* rejection = rssi_viewpoint::CueRejectionReason(cue_, frame_, now);
    const bool delayed_premerge_pose = premerge_active_ && std::strcmp(rejection, "own_pose_stale") == 0 &&
        std::isfinite(premerge_pose_tolerance_) && now - cue_.own_pose_stamp <= premerge_pose_tolerance_;
    if (cue_denied_ && now - cue_.source_stamp > cue_hold_) cue_.usable = false;   // the hold has run out
    // A held cue is useful to the GBPlanner for continuity, but it must not
    // make cooperative steering believe that fresh RF guidance still owns
    // the pre-fusion rendezvous.  Once admission rejects the current RF
    // sample, let the fixed initial meeting fallback take over until a new
    // causal cue arrives.
    const bool usable = active && !cue_denied_ && cue_.usable &&
                        (std::strcmp(rejection, "none") == 0 || delayed_premerge_pose) &&
                        cue_.signal_confidence >= cue_min_signal_confidence_;
    geometry_msgs::msg::Vector3Stamped cue;
    cue.header.frame_id = frame_;
    cue.header.stamp = skid_rendezvous::stampFromSec(usable ? cue_.source_stamp : now);
    if (usable) {
      const double norm = std::hypot(cue_.gx, cue_.gy);
      cue.vector.x = cue_.signal_confidence * cue_.gx / norm;
      cue.vector.y = cue_.signal_confidence * cue_.gy / norm;
      cue.vector.z = progress_reference_;
    }
    if (usable || cue_sent_usable_ || now - cue_sent_ >= 1.0) {
      cue_pub_->publish(cue);
      cue_sent_usable_ = usable;
      cue_sent_ = now;
    }
    // This is a latched state contract consumed by skid_coop.  Publish the
    // current value on every tick, rather than only on transitions: under
    // load a transition to an invalid/stale cue can otherwise be missed and
    // the cooperative layer keeps believing that RSSI owns the steering.
    // In that case the robot never returns to its fixed pre-fusion meeting
    // target after RF admission fails.
    std_msgs::msg::Bool guidance_active;
    // During the pre-fusion rendezvous phase the RSSI layer owns navigation
    // even when the latest gradient is temporarily unavailable.  This keeps
    // the planner alive for a short measurement probe; it must not be
    // confused with a usable gradient cue (the Point/Vector message remains
    // zero and cue_forwarded stays false in that case).
    guidance_active.data = active && (usable || premerge_active_);
    guidance_active_pub_->publish(guidance_active);
    guidance_active_sent_ = usable;

    // 2. The arrival judge; paused (not updated, its state kept) while a waiting robot is on a trip, and for good
    // once the wait has ended before the join (released: the robot is no longer held at the anchor).
    double tx = 0, ty = 0, tz = 0;
    using WaitPhase = skid_rendezvous::WaitExcursion::Phase;
    const auto wait_phase = wait_.phase();
    const bool judge_paused = wait_on_ && judged &&
        (wait_.released() || wait_phase == WaitPhase::kOut || wait_phase == WaitPhase::kRing ||
         wait_phase == WaitPhase::kBack);
    auto mode = judge_paused ? (wait_.released() ? rf_arrival::Mode::kPlan : judge_mode_)
                             : arrival_.Update(now, judged, x_, y_, z_, &tx, &ty, &tz);
    // A known team is not the same as a completed natural registration.  In the
    // exploration-only rendezvous mode, do not let an anchor hold park a robot
    // forever just because the team roster is already populated.
    if (!judge_paused && mode == rf_arrival::Mode::kHold) {
      if (arrival_hold_start_ < 0) arrival_hold_start_ = now;
      if (arrival_.GetConfig().release_timeout_s > 0 &&
          std::isfinite(arrival_.GetConfig().release_timeout_s) &&
          now - arrival_hold_start_ >= arrival_.GetConfig().release_timeout_s) {
        arrival_.ForceRelease();
        mode = rf_arrival::Mode::kPlan;
        arrival_hold_start_ = -1;
      }
    } else if (mode != rf_arrival::Mode::kHold) {
      arrival_hold_start_ = -1;
    }
    if (!judge_paused) judge_mode_ = mode;
    for (const auto& transition : judge_paused ? std::vector<std::string>() : arrival_.Transitions()) {
      RCLCPP_WARN_STREAM(get_logger(), robot_ << ": RF arrival " << transition);
      Json::Value event;
      event["event"] = "rf_arrival_transition";
      event["transition"] = transition;
      event["measurement_stamp_s"] = sample_stamp_;
      event["pose"] = Point(x_, y_);
      event["rssi_dbm"] = Number(Level());
      Log(event, now);
    }
    // 2b. Waiting at the anchor (whole_team_wait explore): begins when the robot is held there (the judge before
    // the join, the whole-team hold after it), ends as a release when the whole-team hold releases.
    skid_rendezvous::WaitExcursion::Output wait_out;
    if (wait_on_) {
      if (!post_join_guidance_ && !premerge_active_ && whole_team_hold_.phase() == skid_rendezvous::WholeTeamHold::Phase::kReleased)
        wait_.Release(now, whole_team_hold_.release_cause(), &wait_out);
      if (wait_.phase() == WaitPhase::kIdle &&
          ((judged && mode == rf_arrival::Mode::kHold) || whole_team_hold))
        wait_.Begin(now, x_, y_, z_, &wait_out);
      const auto step = wait_.Step(now, x_, y_, z_, !premerge_active_, Unjoined());
      wait_out.active = step.active; wait_out.hold = step.hold; wait_out.goal = step.goal;
      wait_out.gx = step.gx; wait_out.gy = step.gy; wait_out.gz = step.gz;
      wait_out.events.insert(wait_out.events.end(), step.events.begin(), step.events.end());
      LogWait(wait_out, now);
    }
    const int hold = wait_out.active ? (wait_out.hold ? 1 : 0)
                     : (mode == rf_arrival::Mode::kHold && !judge_paused) || whole_team_hold ? 1 : 0;
    if (hold != hold_last_) {
      std_msgs::msg::Bool message;
      message.data = hold;
      hold_pub_->publish(message);
      hold_last_ = hold;
    }

    // 3. The return to the arrival point.
    if (wait_out.goal) {   // waiting: the way back, a ring point or the release goal, driven to as the return point is
      geometry_msgs::msg::PointStamped target;
      target.header.frame_id = frame_;
      target.header.stamp = skid_rendezvous::stampFromSec(now);
      target.point.x = wait_out.gx; target.point.y = wait_out.gy; target.point.z = wait_out.gz;
      retreat_pub_->publish(target);
    } else if (mode == rf_arrival::Mode::kRetreat) {
      geometry_msgs::msg::PointStamped target;
      target.header.frame_id = frame_;
      target.header.stamp = skid_rendezvous::stampFromSec(now);
      target.point.x = tx; target.point.y = ty; target.point.z = tz;
      retreat_pub_->publish(target);
    } else if (whole_team_goal) {   // whole-team rendezvous: the spacing point, driven to as the return point is
      geometry_msgs::msg::PointStamped target;
      target.header.frame_id = frame_;
      target.header.stamp = skid_rendezvous::stampFromSec(now);
      target.point.x = goal_x; target.point.y = goal_y; target.point.z = goal_z;
      retreat_pub_->publish(target);
    }

    if (now - last_state_log_ >= 1.0) {
      last_state_log_ = now;
      Json::Value state;
      state["event"] = "state";
      state["arrival_mode"] = static_cast<int>(mode);
      state["pose"] = Point(x_, y_);
      state["cue"] = rejection;
      state["cue_forwarded"] = usable;
      state["cue_messages"] = Json::UInt64(cue_messages_);
      state["cue_held"] = Json::UInt64(cue_held_);
      state["cue_ahead_of_clock"] = Json::UInt64(cue_ahead_);
      state["cue_ahead_max_s"] = cue_ahead_max_;
      state["signal_confidence"] = cue_.usable ? cue_.signal_confidence : 0.;
      state["progress_reference_m"] = progress_reference_;
      state["rssi_dbm"] = Number(Level());
      state["planner_steps"] = steps_;
      state["planner_steps_rssi_active"] = steps_active_;
      state["planner_steps_rssi_changed"] = steps_changed_;
      state["planner_steps_rssi_rescued"] = steps_rescued_;
      if (whole_team_) state["whole_team_phase"] = skid_rendezvous::WholeTeamHold::Name(whole_team_hold_.phase());
      if (wait_on_) state["wait_phase"] = skid_rendezvous::WaitExcursion::Name(wait_.phase());
      Log(state, now);
    }
  }

  static Json::Value Point(double x, double y) {
    Json::Value point(Json::arrayValue);
    point.append(x); point.append(y);
    return point;
  }
  static Json::Value Number(double value) { return std::isfinite(value) ? Json::Value(value) : Json::Value(); }

  void Log(Json::Value& value, double now) {
    if (!log_) return;
    value["robot"] = robot_;
    value["sim_s"] = now;
    log_ << Encode(value) << '\n';
    log_.flush();
  }

  std::string robot_, frame_, source_mode_, source_id_;
  bool independent_ = false;
  rf_arrival::State arrival_;
  rssi_viewpoint::Cue cue_;
  double progress_reference_ = 3.;
  double cue_last_publish_ = 0, cue_last_origin_ = 0, cue_last_source_ = 0;
  Json::UInt64 cue_last_epoch_ = 0;
  bool cue_sent_usable_ = false;
  double cue_sent_ = -1e9;
  double sample_stamp_ = 0, sample_origin_ = 0;
  Json::UInt64 sample_epoch_ = 0;
  std::deque<double> levels_;
  double x_ = 0, y_ = 0, z_ = 0, pose_stamp_ = 0;
  double premerge_pose_tolerance_ = 2.0;
  double cue_min_signal_confidence_ = 0.0;
  bool premerge_active_ = true;
  bool guide_until_team_joined_ = false, post_join_guidance_ = false;
  bool whole_team_ = false;
  skid_rendezvous::WholeTeamHold whole_team_hold_;
  bool wait_on_ = false;
  skid_rendezvous::WaitExcursion wait_;
  rf_arrival::Mode judge_mode_ = rf_arrival::Mode::kPlan;
  std::map<std::string, skid_rendezvous::MatePose> mates_;
  double hold_dbm_ = std::numeric_limits<double>::quiet_NaN();
  double arrival_hold_start_ = -1;
  std::map<std::string, bool> team_joined_;
  bool TeamJoined() const {
    for (const auto& mate : team_joined_) if (mate.first != robot_ && !mate.second) return false;
    return true;
  }
  int hold_last_ = -1;
  int steps_ = 0, steps_active_ = 0, steps_changed_ = 0, steps_rescued_ = 0;
  double last_state_log_ = -1e9;
  std::ofstream log_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr cue_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr guidance_active_pub_, hold_pub_, guidance_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr retreat_pub_, target_pub_;
  bool guidance_active_sent_ = false;
  void PublishPostJoinGuidance() {
    std_msgs::msg::Bool message;
    message.data = post_join_guidance_;
    guidance_pub_->publish(message);
  }
  bool target_enabled_ = false;
  bool fixed_target_enabled_ = false;
  double fixed_target_x_ = 0.0, fixed_target_y_ = 0.0;
  // This node's clock, not behind an accepted cue's stamp (see OnCue).
  double Now() const { return std::max(RosNow(), clock_floor_); }
  double clock_tolerance_ = 0.0, clock_floor_ = 0, cue_ahead_max_ = 0, cue_hold_ = 2.0;
  unsigned long long cue_messages_ = 0, cue_ahead_ = 0, cue_held_ = 0;
  bool cue_denied_ = false;   // the newest message said unusable; cue_ is the one before it, kept for cue_hold_s
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  rclcpp::TimerBase::SharedPtr timer_;
  double RosNow() const { return RosSec(rclcpp::Node::now().nanoseconds()); }
  // A ROS 1 parameter read, Param(name, variable, default): the variable's type decides the parameter's; a double
  // also takes an integer (YAML 5 for 5.0), as ROS 1 did.
  template <typename T, typename D>
  void Param(const std::string& name, T& out, const D& def) {
    if constexpr (std::is_same_v<T, double>) {
      rcl_interfaces::msg::ParameterDescriptor any;
      any.dynamic_typing = true;
      const auto v = declare_parameter(name, rclcpp::ParameterValue(double(def)), any);
      out = v.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER ? double(v.get<std::int64_t>()) : v.get<double>();
    } else {
      out = declare_parameter<T>(name, T(def));
    }
  }
  template <typename M>
  // latched: the topic's publisher is latched (transient_local); so is the subscription, so that it gets the last
  // message when it starts after it, as a ROS 1 subscriber of a latched topic does (docs: exploration/ros2/QOS.md)
  void Subscribe(const std::string& topic, int depth, void (RssiPlannerInlet::*callback)(const std::shared_ptr<const M>&),
                 bool latched = false) {
    rclcpp::QoS qos(depth);
    if (latched) qos.transient_local();
    subs_.push_back(create_subscription<M>(topic, qos,
        [this, callback](const std::shared_ptr<const M>& message) { (this->*callback)(message); }));
  }
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    rclcpp::spin(std::make_shared<RssiPlannerInlet>());   // ROS 1: ros::spin()
  } catch (const std::exception& error) {
    RCLCPP_FATAL_STREAM(rclcpp::get_logger("rssi_planner_inlet"), "rssi_planner_inlet: " << error.what());
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
