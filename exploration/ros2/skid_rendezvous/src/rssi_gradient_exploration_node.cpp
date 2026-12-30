// ROS 2 port of exploration/ros1/skid_rendezvous/src/rssi_gradient_exploration_node.cpp (node
// rssi_gradient_exploration). The policy, the events, the logs and every check are the ROS 1 node's, line for line;
// what differs is ROS itself:
//   - latched publishers are transient_local with the ROS 1 queue size as depth; queue sizes are QoS depths;
//   - parameters are this node's: ROS 1 ~name is name. ROS 1 also read four parameters of other nodes; they are
//     parameters of this node here: /official_commerge_server/minimum_kiss_inliers ->
//     official_commerge_server.minimum_kiss_inliers, /<robot>/aerial_mode -> <robot>.aerial_mode,
//     /<robot>/pathFollower/sensorOffsetX|Y|observationEnabled -> <robot>.pathFollower.sensorOffsetX|Y|
//     observationEnabled, /run_id -> run_id;
//   - times in seconds as ROS 1's toSec() (sec + 1e-9 nsec, stamp.hpp and rosSec below), on the node clock (sim time
//     with use_sim_time); the 0.2 s timer runs on that clock; one thread as ros::spin();
//   - a publish on a publisher the ROS 1 node never advertised did nothing there and does nothing here (send()).
// The merge messages and the active-merge policy are this package's ROS 2 copies (active_merge_policy.hpp/.cpp,
// own_merge_check.hpp); fleet_merge_evidence.hpp is the ROS 1 package's, and every other
// skid_rendezvous header is the common one (exploration/common/skid_rendezvous), read in place.
//
// The node owns the exploration policy of the RSSI rendezvous and ends it once the maps are merged. RF sensor simulation and transport are external;
// it uses no absolute RSSI range model and no ground truth.
#include <algorithm>
#include <cmath>
#include <deque>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <chrono>
#include <cstdint>
#include <functional>
#include <optional>
#include <set>
#include <string>
#include <type_traits>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include <std_msgs/msg/int8.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <skid_msgs/msg/pose_reference_status.hpp>
#include <skid_aerial_navigation/msg/aerial_status.hpp>
#include <skid_rf_sim/msg/sionna_link_observation.hpp>
#include "skid_rendezvous/rssi_gradient.hpp"
#include "skid_rendezvous/rssi_grid.hpp"
#include "skid_rendezvous/rssi_viewpoint_cue.hpp"
#include "skid_rendezvous/radio_map_patch.hpp"
#include "skid_rendezvous/gradient_paths.hpp"
#include "skid_rendezvous/active_merge_policy.hpp"
#include "skid_rendezvous/fleet_merge_evidence.hpp"
#include "skid_rendezvous/experiment_controls.hpp"
#include "skid_rendezvous/controlled_measurement_route.hpp"
#include "skid_rendezvous/controller_log_guard.hpp"
#include "skid_rendezvous/rssi_anchor_fit.hpp"
#include "skid_rendezvous/own_merge_check.hpp"
#include "skid_rendezvous/stamp.hpp"

namespace skid_rendezvous {
namespace {
namespace gp = gradient_paths;
// Seconds as ROS 1's ros::Time::toSec() computes them (sec + 1e-9 nsec), not rclcpp's (1e-9 ns): every comparison
// of times in this node then falls exactly as in the ROS 1 node (as skid_coop's coop_node does).
double rosSec(std::int64_t ns) {
  const std::int64_t sec = ns >= 0 ? ns / 1000000000 : -((-ns + 999999999) / 1000000000);
  return double(sec) + 1e-9 * double(ns - sec * 1000000000);
}
namespace am = active_merge;
Json::Value pointValue(const gp::Point& p) {
  Json::Value out(Json::arrayValue); for (int i=0;i<3;++i) out.append(p[i]); return out;
}
std::string encoded(const Json::Value& value) {
  Json::StreamWriterBuilder b; b["indentation"]=""; return Json::writeString(b,value);
}
double yaw(const geometry_msgs::msg::Quaternion& q) {
  const double norm=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
  if (!std::isfinite(norm) || std::abs(norm-1.)>.05) return NAN;
  return std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));
}
struct Robot {
  std::string id, frame;
  rssi::FrameIdentity origin;
  bool origin_valid{false}, pose_valid{false}, energy{false}, local_valid{false};
  // RF samples stay at the physical LiDAR pose. Body/map evidence is used
  // only for aerial feasibility and navigation progress, never RF estimation.
  bool aerial_mode{false};
  double navigation_sensor_offset_x{0}, navigation_sensor_offset_y{0};
  skid_aerial_navigation::msg::AerialStatus aerial_status;
  double aerial_status_receipt{0};
  gp::Point position=gp::Point::Zero(), segment_start=gp::Point::Zero();
  double stamp{0}, receipt{0}, heading{0}, travel{0}, task_travel_start{0}, terrain_stamp{0};
  std::map<std::string,gp::Route> paths;
  std::unique_ptr<gp::TerrainSupport> terrain;
  geometry_msgs::msg::PointStamped local_waypoint;  // the local planner's latest own waypoint (way_point_raw)
  gp::Route active;
  std::size_t next{1};
  double issued_at{0}, progress_at{0}, best_remaining{0};
  bool moving_seen{false};
  bool latest_rf_valid{false};
  bool latest_rf_safe_absence{false};
  std::string latest_rf_status{"NO_MEASUREMENT"}, latest_rf_session;
  double latest_rf_attempt_s{0}, segment_travel_start{0};
  std::uint64_t estimate_id{0}, segment_id{0}, active_decision_id{0};
  std::string active_mode, display_mode{"LOCAL_PLANNER"};
  int base_stop{2}; double base_stop_receipt{-1};
  bool cooperative_motion_authorized{false}; double cooperative_authorization_receipt{-1};
  bool cooperative_observation_enabled{false}, cooperative_observation_authorized{false};
  double cooperative_observation_receipt{-1};
  std::vector<std::pair<double,gp::Point>> failed_goals;
  rssi::DirectionResult direction;
  rssi::ViewpointCueCache viewpoint_cue_cache;
  Json::Value viewpoint_cue;
  Json::Value radio_map_patch;
  // Independent mission accounting; the estimator and its cue cache are shared with the fleet mode.
  std::ofstream receiver_log;
  std::deque<double> recent_power;
  double last_power_stamp{0}, progress_reference_m{3.}, signal_span_db{0}, spatial_excitation_ratio{0};
  std::optional<double> ready_at;
  std::string outcome;
  bool source_failed{false};
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr nominal;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr start, premerge_active_publisher;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr chosen_path;
  rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr final_stop;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr viewpoint_cue_publisher, arrival_sample_publisher;
  bool selected_path_visible{false};  // Visualization latch only; not motion state.
  // anchor_estimate_enabled: the robot's own (position, RSSI) samples, one per metre, for rssi_anchor_fit.hpp.
  std::vector<skid_rendezvous::anchor_fit::Sample> fit_samples;
  double fit_sample_stamp{0}, fit_stamp{-1e9}, fit_origin_stamp{0};
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr anchor_estimate_publisher;
};
}

class GradientExplorationNode : public rclcpp::Node {
 public:
  // robot1 .. robot9
  static bool robotName(const std::string& id) {
    return id.size()==6 && id.compare(0,5,"robot")==0 && id[5]>='1' && id[5]<='9';
  }
  GradientExplorationNode(): rclcpp::Node("rssi_gradient_exploration") {
    bool enabled=false; param("enabled",enabled,false);
    if (!enabled) throw std::invalid_argument("C++ gradient mode requires explicit enabled:=true");
    param("run_until_merged",controls_.run_until_merged,false);
    // Merge descriptors kept per robot for admitting later requests and results (about 1 per second of driving).
    int descriptor_cache_per_robot=4096; param("descriptor_cache_per_robot",descriptor_cache_per_robot,4096);
    descriptor_cache_per_robot_=std::size_t(std::max(1,descriptor_cache_per_robot));
    param("log_dir",log_dir_,"");
    if (log_dir_.empty()) throw std::invalid_argument("log_dir is required");
    // Per-robot mode (~robot_id set): one instance per robot, deciding only for that robot, with the same logic as the
    // fleet controller. Every fleet-wide input is replaced by this robot's own view: the roster is this robot alone (so
    // the start readiness, the RF source check and every stop concern only it), and the post-merge transition follows
    // this robot's own merge state (~merge_state_topic, CommergeMapMergeState, default /<robot>/skid/map_merge/state,
    // published by its own skid_merge) instead of the server's fleet map evidence (/fleet/*). Empty = the fleet
    // controller.
    param("robot_id",per_robot_id_,"");
    const std::string log_suffix=per_robot_id_.empty()?"":"_"+per_robot_id_;
    if(controls_.run_until_merged) {
      std::error_code error;std::filesystem::create_directories(log_dir_,error);
      if(error)RCLCPP_WARN(get_logger(),"Could not create diagnostic directory; run-until-merged will use live ROS status");
    } else std::filesystem::create_directories(log_dir_);
    const auto log_path=std::filesystem::path(log_dir_)/("cpp_controller"+log_suffix+".jsonl");
    if (std::filesystem::exists(log_path)) throw std::runtime_error("refusing existing controller log");
    log_.open(log_path);
    if (!log_ && !controls_.run_until_merged) throw std::runtime_error("cannot create controller log");
    if (!log_) {controller_log_suspended_=true;RCLCPP_ERROR(get_logger(),"Controller diagnostic file unavailable; run-until-merged motion continues");}
    param("controller_log_size_stop_enabled",controller_log_size_stop_enabled_,true);
    param("task_time_limit_s",task_limit_,180.);
    param("task_distance_limit_m",distance_limit_,16.);
    if (!std::isfinite(task_limit_) || task_limit_<=0 || !std::isfinite(distance_limit_) || distance_limit_<=0)
      throw std::invalid_argument("task budgets must be positive finite");
    param("gradient_guidance_enabled",controls_.gradient_guidance_enabled,true);
    param("active_observation_enabled",controls_.active_observation_enabled,true);
    param("official_commerge_enabled",official_commerge_enabled_,false);
    if(official_commerge_enabled_ && controls_.active_observation_enabled)
      throw std::invalid_argument("official Commerge AC requires the legacy active-observation policy OFF");
    param("pre_overlap_guidance_only",controls_.pre_overlap_guidance_only,false);
    param("stop_on_first_merged_map",controls_.stop_on_first_merged_map,true);
    param("gradient_only_premerge",controls_.gradient_only_premerge,false);
    param("independent_rssi",independent_rssi_,false);
    param("rssi_cue_mix_premerge",rssi_cue_mix_premerge_,false);
    param("independent_rssi_q_spatial_support",independent_q_spatial_support_,false);
    if(independent_q_spatial_support_ && !independent_rssi_)
      throw std::invalid_argument("spatial q support requires independent RSSI exploration");
    // ROS 1 read touch_dbm as a string first (empty = no touch stage), else as a number (default -34).
    {
      rcl_interfaces::msg::ParameterDescriptor any;any.dynamic_typing=true;
      const auto touch=declare_parameter("touch_dbm",rclcpp::ParameterValue(-34.),any);
      if(touch.get_type()==rclcpp::ParameterType::PARAMETER_STRING) {
        const std::string touch_level=touch.get<std::string>();
        touch_stage_enabled_=!touch_level.empty();
        if(touch_stage_enabled_)touch_dbm_=std::stod(touch_level);
      } else if(touch.get_type()==rclcpp::ParameterType::PARAMETER_INTEGER) touch_dbm_=double(touch.get<std::int64_t>());
      else touch_dbm_=touch.get<double>();
    }
    param("skid_wait_for_cooperative_plan",skid_wait_for_cooperative_plan_,false);
    param("skid_gradient_retire_on_start",skid_gradient_retire_on_start_,false);
    if(skid_gradient_retire_on_start_ && !skid_wait_for_cooperative_plan_)
      throw std::invalid_argument("persisted gradient retirement requires cooperative preparation mode");
    if(skid_wait_for_cooperative_plan_ && (!controls_.gradient_only_premerge ||
        controls_.stop_on_first_merged_map || controls_.run_until_merged))
      throw std::invalid_argument("Cooperative plan preparation requires continuing gradient-only exploration");
    // Per-robot mode: after the merge this robot's own local planner explores with the coop rules of its own merge; the
    // central mode that hands motion to a cooperative fleet plan is not run.
    if(!per_robot_id_.empty() && skid_wait_for_cooperative_plan_)
      throw std::invalid_argument("per-robot mode runs no cooperative fleet plan");
    param("gradient_estimator",controls_.gradient_estimator,"gls");
    param("stationary_robot_id",controls_.stationary_robot_id,"");
    param("stationary_hold_until_s",controls_.stationary_hold_until_s,0.);
    param("startup_hold_s",controls_.startup_hold_s,0.);
    param("moving_peer_cue_enabled",moving_peer_cue_enabled_,false);
    param("robot_ids",robot_ids_,robot_ids_);
    if(!per_robot_id_.empty()) {
      if(!robotName(per_robot_id_))
        throw std::invalid_argument("robot_id must be robot1 .. robot9");
      if(independent_rssi_) throw std::invalid_argument("per-robot mode is the merge mode, not independent RSSI");
      robot_ids_={per_robot_id_};
    } else if(!(independent_rssi_ && robot_ids_==std::vector<std::string>{"robot1"}) &&
       robot_ids_!=std::vector<std::string>{"robot1","robot2"} &&
       robot_ids_!=std::vector<std::string>{"robot1","robot2","robot3"})
      throw std::invalid_argument("Select robot1 for a single independent run, or the two/three-robot roster");
    param("rf_source_mode",gradient_config_.rf_source_mode,"moving_peer");
    param("rf_source_id",gradient_config_.rf_source_id,"");
    // Scene-tunable estimator window (defaults are the struct defaults).
    param("gradient_history_window_s",gradient_config_.history_window_s,gradient_config_.history_window_s);
    param("gradient_local_radius_m",gradient_config_.local_radius_m,gradient_config_.local_radius_m);
    param("gradient_noise_floor_db",gradient_config_.noise_floor_db,gradient_config_.noise_floor_db);
    param("gradient_correlation_length_m",gradient_config_.correlation_length_m,gradient_config_.correlation_length_m);
    param("gradient_lack_of_fit_alpha",gradient_config_.lack_of_fit_alpha,gradient_config_.lack_of_fit_alpha);
    param("gradient_minimum_directional_resultant",gradient_config_.minimum_directional_resultant,gradient_config_.minimum_directional_resultant);
    if ((gradient_config_.rf_source_mode!="moving_peer" && !fixedAnchor()) ||
        (fixedAnchor() && (gradient_config_.rf_source_id.empty() ||
          robotName(gradient_config_.rf_source_id))) ||
        (!fixedAnchor() && !gradient_config_.rf_source_id.empty()) ||
        (fixedAnchor() && moving_peer_cue_enabled_))
      throw std::invalid_argument("invalid explicit RF source contract: fixed_anchor requires an anchor ID and no moving-peer cue");
    if(independent_rssi_ && (!fixedAnchor() || official_commerge_enabled_ || controls_.gradient_only_premerge ||
                             controls_.active_observation_enabled || !std::isfinite(touch_dbm_)))
      throw std::invalid_argument("independent RSSI requires a fixed anchor and independent local planning");
    if(rssi_cue_mix_premerge_ &&
       (independent_rssi_ || !fixedAnchor() || !official_commerge_enabled_ || !controls_.gradient_only_premerge))
      throw std::invalid_argument("RSSI cue mix requires fixed-anchor official Commerge premerge mode");
    if(robot_ids_.size()==3 && !independent_rssi_) {
      if(!fixedAnchor() || !official_commerge_enabled_ || controls_.active_observation_enabled ||
         !controls_.gradient_only_premerge || !controls_.stationary_robot_id.empty())
        throw std::invalid_argument("three-Scout mode requires fixed anchor, official Commerge, gradient-only and no legacy active observation/hold");
      am::PolicyConfig geometry_contract;
      param("official_commerge_server.minimum_kiss_inliers",geometry_contract.minimum_kiss_inliers,10);
      fleet_=std::make_unique<am::FleetMergeEvidence>(robot_ids_,geometry_contract);
    }
    param("raw_gradient_guidance",raw_gradient_guidance_,false);
    param("cue_requires_identifiable",cue_requires_identifiable_,false);
    param("raw_gradient_score_weight",raw_gradient_score_weight_,2.);
    param("rssi_viewpoint_guidance_enabled",rssi_viewpoint_guidance_enabled_,false);
    param("rssi_viewpoint_cue_enabled",rssi_viewpoint_cue_enabled_,false);
    // Additional output next to the cue (default off: the node's output is unchanged): where the RF source is,
    // estimated from the receiver's own positions and RSSI levels. /<robot>/rssi_anchor_estimate.
    param("anchor_estimate_enabled",anchor_estimate_enabled_,false);
    param("anchor_estimate_path_loss_exponent",anchor_estimate_exponent_,2.);
    param("anchor_estimate_max_dbm",anchor_estimate_max_dbm_,-46.);
    param("anchor_estimate_min_baseline_m",anchor_estimate_min_baseline_m_,20.);
    param("anchor_estimate_min_samples",anchor_estimate_min_samples_,30);
    param("gradient_input",gradient_input_,"rssi_history");
    param("prior_radio_map_id",prior_radio_map_id_,"");
    if(gradient_input_!="rssi_history" && gradient_input_!="prior_radio_map")
      throw std::invalid_argument("unknown gradient_input");
    if(gradient_input_=="prior_radio_map" && (!fixedAnchor() || !controls_.gradient_only_premerge ||
        !raw_gradient_guidance_ || !rssi_viewpoint_cue_enabled_ || prior_radio_map_id_.empty()))
      throw std::invalid_argument("prior radio map requires explicit map ID, fixed anchor and Raw gradient-only mode");
    if(rssi_viewpoint_guidance_enabled_)rssi_viewpoint_cue_enabled_=true;
    if(controls_.gradient_only_premerge && (!rssi_viewpoint_cue_enabled_ ||
        !raw_gradient_guidance_ || (!fixedAnchor() && !moving_peer_cue_enabled_)))
      throw std::invalid_argument("gradient-only premerge requires local planner viewpoint cue and Raw grid moving-peer computation");
    if(controls_.gradient_only_premerge &&
        (rssi_viewpoint_guidance_enabled_ || controls_.gradient_guidance_enabled))
      throw std::invalid_argument("gradient-only premerge forbids legacy weighted-RSSI and external waypoint guidance");
    const bool external_guidance_requested=controls_.gradient_guidance_enabled;
    if(rssi_viewpoint_cue_enabled_) {
      if(!raw_gradient_guidance_ || controls_.gradient_estimator!="grid")
        throw std::invalid_argument("local planner viewpoint cue requires the existing C++ Raw grid computation");
      // Both comparison arms publish identical cues; neither applies the external
      // raw waypoint scorer, whatever the launch arguments say.
      controls_.gradient_guidance_enabled=false;
      if(external_guidance_requested)
        RCLCPP_WARN(get_logger(),"local planner viewpoint cue mode disables external gradient waypoint override");
    }
    if(raw_gradient_guidance_ && (controls_.gradient_estimator!="grid" ||
        !std::isfinite(raw_gradient_score_weight_) || raw_gradient_score_weight_!=2.))
      throw std::invalid_argument("raw gradient requires grid estimator and predeclared fixed score weight2.0");
    gradient_config_.allow_moving_peer_cue=!fixedAnchor() && (moving_peer_cue_enabled_ || raw_gradient_guidance_);
    gradient_config_.enforce_source_age_limit=!raw_gradient_guidance_;
    history_=rssi::DirectedRssiHistory(gradient_config_);
    controls_.validate();
    param("controlled_route_enabled",controlled_config_.enabled,false);
    param("controlled_route_start_s",controlled_config_.start_s,25.);
    param("controlled_route_side_m",controlled_config_.side_m,2.);
    param("controlled_route_dwell_s",controlled_config_.dwell_s,3.);
    controlled_config_.validate(controls_.gradient_guidance_enabled,controls_.active_observation_enabled);
    if(fixedAnchor() && controlled_config_.enabled)
      throw std::invalid_argument("fixed_anchor mode does not use the moving-peer controlled measurement route");
    if(controlled_config_.enabled && (controls_.stationary_robot_id!="robot2" ||
        controls_.stationary_hold_until_s<=controlled_config_.start_s || controls_.stop_on_first_merged_map))
      throw std::invalid_argument("controlled route requires Robot2 hold beyond start and no map-triggered early finish");
    if(controls_.gradient_only_premerge && controlled_config_.enabled)
      throw std::invalid_argument("gradient-only premerge cannot override exploration with a controlled route");
    controlled_route_=ControlledMeasurementRoute(controlled_config_);
    param("run_id",run_id_,run_id_);
    const std::string events_prefix=per_robot_id_.empty()?"":"/"+per_robot_id_;
    events_=create_publisher<std_msgs::msg::String>(events_prefix+"/rssi_gradient/events",rclcpp::QoS(100));
    status_=create_publisher<std_msgs::msg::String>(events_prefix+"/rssi_gradient/status",rclcpp::QoS(1).transient_local());
    // The first verified complete map fixes the registration graph for this
    // run. A latched signal also reaches a server that starts a little later.
    if(!independent_rssi_ && per_robot_id_.empty())
      registration_locked_=create_publisher<std_msgs::msg::Bool>("/fleet/map_merge/registration_locked",rclcpp::QoS(1).transient_local());
    for (const auto& id : robot_ids_) {
      auto& s=robots_[id]; s.id=id; s.frame=id+"/map";
      if(independent_rssi_) {
        const auto path=std::filesystem::path(log_dir_)/(id+"_rssi.jsonl");
        if(std::filesystem::exists(path)) throw std::runtime_error("refusing existing receiver log: "+path.string());
        s.receiver_log.open(path);
        if(!s.receiver_log) throw std::runtime_error("cannot open receiver log: "+path.string());
        subscribe<std_msgs::msg::Bool>("/"+id+"/rf_arrival_hold",1,[this,id](const std_msgs::msg::Bool::ConstSharedPtr& m) {
          if(touch_stage_enabled_ && m->data && robots_.at(id).origin_valid) endIndependent(robots_.at(id),"rf_hold",now());
        },true);  // latched (the inlet's rf_arrival_hold)
      }
      param(id+".aerial_mode",s.aerial_mode,false);
      param(id+".pathFollower.sensorOffsetX",s.navigation_sensor_offset_x,0.0);
      param(id+".pathFollower.sensorOffsetY",s.navigation_sensor_offset_y,0.0);
      param(id+".pathFollower.observationEnabled",s.cooperative_observation_enabled,false);
      if(!std::isfinite(s.navigation_sensor_offset_x)||!std::isfinite(s.navigation_sensor_offset_y))
        throw std::invalid_argument("Navigation sensor offsets must be finite");
      if(s.aerial_mode) subscribe<skid_aerial_navigation::msg::AerialStatus>("/"+id+"/aerial/status",10,
        [this,id](const skid_aerial_navigation::msg::AerialStatus::ConstSharedPtr& m) {
          auto& r=robots_.at(id);
          if(m->header.frame_id==r.frame && stampSec(m->header.stamp)<=now()) {
            r.aerial_status=*m;r.aerial_status_receipt=now();
          }
        });
      if(!independent_rssi_)s.nominal=create_publisher<geometry_msgs::msg::PointStamped>("/"+id+"/gradient_nominal_waypoint",rclcpp::QoS(10));
      s.start=create_publisher<std_msgs::msg::Bool>("/"+id+"/start_exploration",rclcpp::QoS(1).transient_local());
      s.markers=create_publisher<visualization_msgs::msg::MarkerArray>("/rssi_gradient/"+id+"/markers",rclcpp::QoS(1).transient_local());
      // Receiver-local visualization: each robot RViz resolves its own path.
      s.chosen_path=create_publisher<nav_msgs::msg::Path>("/"+id+"/rssi_gradient/selected_path",rclcpp::QoS(1).transient_local());
      s.final_stop=create_publisher<std_msgs::msg::Int8>("/"+id+"/final_stop",rclcpp::QoS(1).transient_local());
      if(rssi_viewpoint_cue_enabled_)
        s.viewpoint_cue_publisher=create_publisher<std_msgs::msg::String>("/"+id+"/rssi_viewpoint_cue",rclcpp::QoS(1).transient_local());
      if(anchor_estimate_enabled_)
        s.anchor_estimate_publisher=create_publisher<std_msgs::msg::String>("/"+id+"/rssi_anchor_estimate",rclcpp::QoS(1).transient_local());
      if(controls_.gradient_only_premerge || independent_rssi_)
        s.arrival_sample_publisher=create_publisher<std_msgs::msg::String>("/"+id+"/rf_arrival_sample",rclcpp::QoS(64));
      if(controls_.gradient_only_premerge) {
        s.premerge_active_publisher=create_publisher<std_msgs::msg::Bool>("/"+id+"/gradient_only_premerge_active",rclcpp::QoS(1).transient_local());
        std_msgs::msg::Bool active;active.data=!skid_gradient_retire_on_start_;send(s.premerge_active_publisher,active);
      }
      subscribe<std_msgs::msg::Int8>("/"+id+"/gradient_base_stop",10,
        [this,id](const std_msgs::msg::Int8::ConstSharedPtr& m){auto& s=robots_.at(id);s.base_stop=std::clamp<int>(m->data,0,2);s.base_stop_receipt=now();});
      if(skid_wait_for_cooperative_plan_) subscribe<std_msgs::msg::Bool>("/"+id+"/mtare/motion_authorized",1,
        [this,id](const std_msgs::msg::Bool::ConstSharedPtr& m) {
          auto& s=robots_.at(id);
          s.cooperative_motion_authorized=skid_gradient_retired_ && m->data;
          s.cooperative_authorization_receipt=now();
          if(skid_gradient_retired_) publishCooperativeStop(s,now());
        });
      if(skid_wait_for_cooperative_plan_ && s.cooperative_observation_enabled && !s.aerial_mode)
        subscribe<std_msgs::msg::Bool>("/"+id+"/mtare/observation_authorized",1,
          [this,id](const std_msgs::msg::Bool::ConstSharedPtr& m) {
            auto& s=robots_.at(id);
            s.cooperative_observation_authorized=skid_gradient_retired_ && m->data;
            s.cooperative_observation_receipt=now();
            if(skid_gradient_retired_) publishCooperativeStop(s,now());
          });
      subscribe<skid_msgs::msg::PoseReferenceStatus>("/"+id+"/pose_reference_status",10,
        [this,id](const skid_msgs::msg::PoseReferenceStatus::ConstSharedPtr& m){origin(id,*m);});
      subscribe<nav_msgs::msg::Odometry>("/"+id+"/state_estimation",100,
        [this,id](const nav_msgs::msg::Odometry::ConstSharedPtr& m){pose(id,*m);});
      if(independent_rssi_)continue;
      if(gradient_input_=="prior_radio_map")
        subscribe<std_msgs::msg::String>("/"+id+"/radio_map_patch",2,
          [this,id](const std_msgs::msg::String::ConstSharedPtr& m){radioMapPatch(id,m->data);});
      subscribe<geometry_msgs::msg::PointStamped>("/"+id+"/way_point_raw",10,
        [this,id](const geometry_msgs::msg::PointStamped::ConstSharedPtr& m){auto& s=robots_.at(id);
          if(skid_gradient_retired_)return;
          if (m->header.frame_id==s.frame && std::isfinite(m->point.x) && std::isfinite(m->point.y) && std::isfinite(m->point.z)) {
            s.local_waypoint=*m; s.local_valid=true;
          }});
      subscribe<sensor_msgs::msg::PointCloud2>("/"+id+"/terrain_map",2,
        [this,id](const sensor_msgs::msg::PointCloud2::ConstSharedPtr& m){terrain(id,*m);});
      subscribe<std_msgs::msg::Bool>("/"+id+"/energy_return_active",10,
        [this,id](const std_msgs::msg::Bool::ConstSharedPtr& m){robots_.at(id).energy=m->data;});
      if(per_robot_id_.empty()) subscribe<CommergeDescriptor>("/"+id+"/commerge_transport/adapter/descriptors_out",50,
        [this,id](const CommergeDescriptor::ConstSharedPtr& m){descriptor(id,*m);});
      for (const std::string name : {"local_path","global_path"})
        subscribe<nav_msgs::msg::Path>("/"+id+"/sensor_coverage_planner/"+name,3,
          [this,id,name](const nav_msgs::msg::Path::ConstSharedPtr& m){path(id,name,*m);});
      for (const std::string sink : {"way_point_selected","way_point"})
        subscribe<geometry_msgs::msg::PointStamped>("/"+id+"/"+sink,10,
          [this,id,sink](const geometry_msgs::msg::PointStamped::ConstSharedPtr& m){
            const auto& s=robots_.at(id);
            if (s.active.points.empty() || s.next>=s.active.points.size()) return;
            const gp::Point p(m->point.x,m->point.y,m->point.z);
            if (m->header.frame_id==s.frame && (p-s.active.points[s.next]).norm()<1e-5) {
              const std::string key=id+sink+s.active.id+std::to_string(s.issued_at)+std::to_string(s.next);
              if (acks_.insert(key).second) { Json::Value v; v["robot_id"]=id;v["sink"]=sink;v["candidate_id"]=s.active.id;
                v["segment_id"]=Json::UInt64(s.segment_id);v["decision_id"]=Json::UInt64(s.active_decision_id);emit("waypoint_ack",v); }
            }});
    }
    if(skid_wait_for_cooperative_plan_) {
      gradient_retired_ack_=create_publisher<std_msgs::msg::Bool>("/fleet/mtare/gradient_retired",rclcpp::QoS(1).transient_local());
      std_msgs::msg::Bool initial;initial.data=false;send(gradient_retired_ack_,initial);
      subscribe<std_msgs::msg::Bool>("/fleet/mtare/retire_gradient",1,
        [this](const std_msgs::msg::Bool::ConstSharedPtr& m) {
          if(!m->data || skid_gradient_retired_)return;
          if(!mergedMapVerified() || terminal_) {
            RCLCPP_WARN(get_logger(),"Cannot retire gradient before a verified merged map and an active mission");return;
          }
          retireGradient("coordinator_request");
        });
      // A coordinator must persist this parameter before requesting the
      // one-way transition, so a controller restart cannot revive gradient.
      if(skid_gradient_retire_on_start_)retireGradient("persisted_on_start");
    }
    subscribe<skid_rf_sim::msg::SionnaLinkObservation>("/sionna_observation/links",100,
      [this](const skid_rf_sim::msg::SionnaLinkObservation::ConstSharedPtr& m){rf(*m);});
    if(!independent_rssi_ && !per_robot_id_.empty()) {
      // This robot's own merge state (from skid_merge) replaces the fleet map evidence:
      // the fleet controller's "verified joint map of all robots" becomes "this robot's own merge holds every
      // teammate of the configured team in this robot's frame, with this robot's current origin".
      std::string topic;param("merge_state_topic",topic,"/"+per_robot_id_+"/skid/map_merge/state");
      std::string team;param("team",team,"robot1,robot2,robot3");
      for(std::size_t start=0;start<=team.size();) {
        const auto end=std::min(team.find(',',start),team.size());
        if(end>start)team_.insert(team.substr(start,end-start));
        start=end+1;
      }
      if(!team_.count(per_robot_id_))throw std::invalid_argument("team must contain robot_id");
      subscribe<CommergeMapMergeState>(topic,5,[this,topic](const CommergeMapMergeState::ConstSharedPtr& m) {
        if(own_merge_complete_ || terminal_)return;
        const auto why=ownMergeHoldsTeam(*m);
        if(!why.empty()) {
          if(why!=last_own_merge_reason_){last_own_merge_reason_=why;Json::Value v;v["reason"]=why;emit("own_merge_state_pending",v);}
          return;
        }
        own_merge_complete_=true;joint_map_seen_=true;
        Json::Value v;v["source"]=topic;v["source_stamp_s"]=stampSec(m->header.stamp);
        v["accepted_alignment_count"]=Json::UInt64(m->accepted_alignment_count);emit("actual_joint_map",v);
        if(controls_.gradient_only_premerge && !skid_gradient_retired_) enterPostMergeLocal(0);
        if(controls_.stop_on_first_merged_map)finish("native_merged_correctness_requires_posthoc_GT");
      });
    }
    if(!independent_rssi_ && per_robot_id_.empty()) {
      subscribe<std_msgs::msg::String>("/fleet/commerge_transport/server/native_sequence_state",30,
        [this](const std_msgs::msg::String::ConstSharedPtr& m){native(*m);});
      subscribe<CommergeScanRequest>("/fleet/commerge_transport/server/scan_requests",30,
        [this](const CommergeScanRequest::ConstSharedPtr& m){request(*m);});
      subscribe<CommergeRegistrationResult>("/fleet/commerge_transport/server/registration_results",30,
        [this](const CommergeRegistrationResult::ConstSharedPtr& m){result(*m);});
      subscribe<CommergeMapMergeState>("/fleet/map_merge/state",5,
        [this](const CommergeMapMergeState::ConstSharedPtr& m){const auto why=fleet_?fleet_->observeRelation(*m,ownStates(now())):policy_.observeRelation(*m,ownStates(now()));
          if (why.empty()) {Json::Value v;v["source_stamp_s"]=stampSec(m->header.stamp);emit("accepted_map_relation",v);}});
      subscribe<CommergeMapDisplaySnapshot>("/fleet/map_merge/display_snapshot",2,
        [this](const CommergeMapDisplaySnapshot::ConstSharedPtr& m){const auto why=fleet_?fleet_->observeMap(*m,ownStates(now()),run_id_):policy_.observeMap(*m,ownStates(now()),run_id_);
          if (mergedMapVerified() && !terminal_ && !joint_map_seen_) {Json::Value v;v["point_count"]=Json::UInt64(m->cloud.width)*m->cloud.height;
            joint_map_seen_=true;
            last_verified_cooperative_snapshot_=m->snapshot_id;
            std_msgs::msg::Bool locked;locked.data=true;send(registration_locked_,locked);
            v["snapshot_id"]=Json::UInt64(m->snapshot_id);emit("actual_joint_map",v);
            if(controls_.gradient_only_premerge && !skid_gradient_retired_) enterPostMergeLocal(m->snapshot_id);
            if(controls_.stop_on_first_merged_map)finish("native_merged_correctness_requires_posthoc_GT");}
          else if (skid_wait_for_cooperative_plan_ && fleet_ && joint_map_seen_ && !terminal_ &&
                   m->snapshot_id>last_verified_cooperative_snapshot_) {
            // Revalidate the new snapshot, including its own transforms and
            // origins, against the accepted edges; never rely on complete() here.
            const auto updated=fleet_->verifyMap(*m,ownStates(now()),run_id_);
            if(updated.empty()) {last_verified_cooperative_snapshot_=m->snapshot_id;
              Json::Value v;v["snapshot_id"]=Json::UInt64(m->snapshot_id);
              emit("actual_joint_map_update_verified",v);}
          }
          else if (approval_at_>0 && !joint_map_seen_) {Json::Value v;v["reason"]=why;emit("map_verification_pending",v);}});
    }
    timer_=rclcpp::create_timer(this,get_clock(),rclcpp::Duration::from_seconds(.2),[this]{tick();});
    Json::Value contract; contract["online_policy_language"]="C++";
    contract["controller_log_size_stop_enabled"]=controller_log_size_stop_enabled_ && !controls_.run_until_merged;
    contract["controller_log_size_stop_bytes"]=Json::UInt64(controller_log::kSizeStopBytes);
    contract["controller_log_io_failure_stop_enabled"]=!controls_.run_until_merged;
    contract["run_until_merged"]=controls_.run_until_merged;
    contract["controller_log_resource_behavior"]=controls_.run_until_merged?
      "suspend_diagnostic_file_only_keep_ROS_events_and_motion":"legacy_terminal_stop";
    contract["task_budgets_enforced"]=!controls_.run_until_merged;
    contract["map_wait_deadline_enforced"]=false;
    contract["map_wait_timeout_diagnostic_enabled"]=!controls_.run_until_merged;
    contract["registration_wait_blocks_motion"]=false;
    contract["rf_source"]="Sionna simulated received power, actual directed records, not hardware RSSI";
    contract["link_A"]=rfSource("robot1")+"->robot1";
    if(robot_ids_.size()>1)contract["link_B"]=rfSource("robot2")+"->robot2";
    for(const auto& id:robot_ids_) {contract["robot_ids"].append(id);contract["directed_links"].append(rfSource(id)+"->"+id);}
    contract["transmitter_coordinates_used"]=!fixedAnchor(); // Moving-peer mode uses its own-local pose only.
    contract["transmitter_world_coordinates_used"]=false;
    contract["peer_motion_guard_applied"]=!fixedAnchor();
    contract["fallback"]="normal local planner, no mandatory probe";
    contract["gradient_config"]=rssi::gradientConfigValue(gradient_config_);
    contract["gradient_input"]=gradient_input_;
    contract["prior_radio_map_id"]=prior_radio_map_id_;
    contract["prior_map_semantics"]=gradient_input_=="prior_radio_map"?
      "unvisited_RF_cells_supplied_by_simulated_sensor_GT_crop;not_measured_RSSI":"disabled";
    contract["prior_map_pose_lifetime_s"]=radio_map::kPatchLifetimeS;
    contract["moving_peer_cue_enabled"]=moving_peer_cue_enabled_;
    contract["raw_gradient_guidance"]=raw_gradient_guidance_;
    contract["raw_gradient_score_weight"]=raw_gradient_score_weight_;
    contract["raw_gradient_score"]="native_local_planner_direction_continuity_minus_0.05_length_plus_fixed2_times_normalized_raw_alignment";
    contract["raw_gradient_statistical_or_moving_cue_gates_used"]=false;
    contract["raw_gradient_reverse_local_planner_candidates_allowed"]=true;
    contract["raw_gradient_application_control"]="gradient_guidance_enabled; raw computation and hypothetical candidate scores remain logged in baseline";
    contract["rssi_viewpoint_cue_enabled"]=rssi_viewpoint_cue_enabled_;
    contract["rssi_viewpoint_guidance_enabled"]=rssi_viewpoint_guidance_enabled_;
    contract["gradient_only_premerge"]=controls_.gradient_only_premerge;
    if(controls_.gradient_only_premerge) {
      phase_=controls_.explorationPhase(false);
      contract["premerge_motion_owner"]="local_planner_gradient_only_viewpoint_selection; no_external_waypoint_or_observation_override";
      contract["postmerge_transition_evidence"]=mergeEvidenceName()+"; not_GT_correctness";
      contract["postmerge_motion_owner"]="normal_local_planner; fulfilled_observation_budgets_released; upstream_safety_preserved";
    }
    contract["external_gradient_guidance_requested"]=external_guidance_requested;
    contract["external_gradient_waypoint_override_enabled"]=controls_.gradient_guidance_enabled;
    contract["rssi_viewpoint_lambda_rf"]=rssi::ViewpointCueCache::kLambdaRf;
    contract["rssi_viewpoint_cue_validity_s"]=rssi::ViewpointCueCache::kValidityS;
    contract["rssi_viewpoint_cue_decay"]="0.5*max(0,1-age_since_actual_valid_RF_source/10)";
    contract["rssi_viewpoint_no_double_bias_invariant"]=rssi_viewpoint_cue_enabled_;
    contract["moving_cue_semantics"]="mixed_motion_received_power_cue_not_validated_peer_bearing";
    contract["moving_cue_local_planner_score"]="native_waypoint_direction_continuity_minus_0.05_length; not_local_planner_internal_gain";
    contract["moving_cue_score_cap_multiplier"]=.35;
    rssi::GridConfig grid_config;grid_config.raw_gradient_guidance=raw_gradient_guidance_;
    contract["grid_config"]=rssi::gridConfigValue(grid_config);
    contract["task_time_limit_s"]=task_limit_;contract["task_distance_limit_m"]=distance_limit_;
    contract["gradient_guidance_enabled"]=controls_.gradient_guidance_enabled;
    contract["active_observation_enabled"]=controls_.active_observation_enabled;
    contract["pre_overlap_guidance_only"]=controls_.pre_overlap_guidance_only;
    contract["stop_on_first_merged_map"]=controls_.stop_on_first_merged_map;
    contract["gradient_estimator"]=controls_.gradient_estimator;
    contract["independent_rssi"]=independent_rssi_;
    contract["stationary_robot_id"]=controls_.stationary_robot_id;
    contract["stationary_hold_until_s"]=controls_.stationary_hold_until_s;
    contract["startup_hold_s"]=controls_.startup_hold_s;
    contract["controlled_route_enabled"]=controlled_config_.enabled;
    contract["controlled_route_start_s"]=controlled_config_.start_s;
    contract["controlled_route_side_m"]=controlled_config_.side_m;
    contract["controlled_route_dwell_s"]=controlled_config_.dwell_s;
    contract["controlled_route_axes"]="fixed_robot1_local_map_axes; no_RSSI_or_GT_selection";
    contract["motion_chain"]=independent_rssi_?"independent local planner waypoint -> energy mux -> vehicle controller":
      "gradient_nominal_waypoint -> energy mux -> finite guard -> AEDE";
    emit("controller_started",contract);
  }
 private:
  // latched: the topic's publisher is latched (transient_local); the subscription is too, so that it gets the last
  // message when it starts after it, as a ROS 1 subscriber of a latched topic does (docs: exploration/ros2/QOS.md)
  template<typename M,typename F> void subscribe(const std::string& topic,int queue,F f,bool latched=false) {
    rclcpp::QoS qos(queue);
    if(latched) qos.transient_local();
    subscriptions_.push_back(create_subscription<M>(topic,qos,
      std::function<void(const typename M::ConstSharedPtr&)>(f)));
  }
  // ROS 1's ros::Time::now().toSec() (sec + 1e-9 nsec) on the node clock (sim time with use_sim_time).
  double now() const {return rosSec(rclcpp::Node::now().nanoseconds());}
  // A ROS 1 parameter read, param(name, variable, default): the variable's type decides the parameter's. A double
  // also takes an integer (YAML 5 for 5.0), as ROS 1 did; ROS 1 int is a ROS 2 integer.
  template<typename T,typename D> void param(const std::string& name,T& out,const D& def) {
    if constexpr (std::is_same_v<T,double>) {
      rcl_interfaces::msg::ParameterDescriptor any;any.dynamic_typing=true;
      const auto v=declare_parameter(name,rclcpp::ParameterValue(double(def)),any);
      out=v.get_type()==rclcpp::ParameterType::PARAMETER_INTEGER?double(v.get<std::int64_t>()):v.get<double>();
    } else if constexpr (std::is_same_v<T,int>) {
      out=int(declare_parameter<std::int64_t>(name,std::int64_t(def)));
    } else {
      out=declare_parameter<T>(name,T(def));
    }
  }
  // ROS 1 publish() on a publisher that was never advertised did nothing; so does this.
  template<typename P,typename M> static void send(const P& publisher,const M& message) {
    if(publisher)publisher->publish(message);
  }
  bool fixedAnchor() const {return gradient_config_.rf_source_mode=="fixed_anchor";}
  // Receiver-local estimate of the RF source's position (rssi_anchor_fit.hpp): own positions in the robot's own
  // frame and own RSSI levels only. Levels above anchor_estimate_max_dbm are left out: that close to the source the
  // antenna height difference, which the planar model does not have, bends the level; the cue leads there.
  void updateAnchorEstimate(Robot& s,const Json::Value& xy,double dbm,double stamp) {
    namespace fit=skid_rendezvous::anchor_fit;
    if(!xy.isArray() || xy.size()!=2 || !xy[0].isNumeric() || !xy[1].isNumeric() || !std::isfinite(dbm) ||
       stamp<=s.fit_sample_stamp)return;
    if(s.fit_origin_stamp!=s.origin.origin_source_stamp_s) {   // a new origin: the old positions do not belong to it
      s.fit_samples.clear();s.fit_origin_stamp=s.origin.origin_source_stamp_s;
    }
    s.fit_sample_stamp=stamp;
    const double x=xy[0].asDouble(),y=xy[1].asDouble();
    if(dbm<=anchor_estimate_max_dbm_ &&
       (s.fit_samples.empty() || std::hypot(x-s.fit_samples.back().x,y-s.fit_samples.back().y)>=1.)) {
      s.fit_samples.push_back({x,y,dbm});
      if(s.fit_samples.size()>400) {   // keep the newest half, thin the oldest
        std::vector<fit::Sample> kept;
        for(std::size_t i=0;i<s.fit_samples.size();++i)if(i>=200 || i%2==0)kept.push_back(s.fit_samples[i]);
        s.fit_samples.swap(kept);
      }
    }
    if(stamp-s.fit_stamp<5. || s.fit_samples.size()<static_cast<std::size_t>(anchor_estimate_min_samples_))return;
    s.fit_stamp=stamp;
    double cx=0,cy=0;
    for(const auto& p:s.fit_samples) {cx+=p.x/s.fit_samples.size();cy+=p.y/s.fit_samples.size();}
    const auto e=fit::Fit(s.fit_samples,cx,cy,300.,anchor_estimate_exponent_,10.,2.,
                          static_cast<std::size_t>(anchor_estimate_min_samples_));
    const double baseline=fit::Baseline(s.fit_samples);
    Json::Value out;
    out["schema"]="rssi_anchor_estimate_v1";
    out["frame_id"]=s.frame;
    out["origin_epoch"]=Json::UInt64(s.origin.origin_epoch);
    out["origin_source_stamp_s"]=s.origin.origin_source_stamp_s;
    out["stamp_s"]=stamp;
    out["rf_source_mode"]=gradient_config_.rf_source_mode;
    out["rf_source_id"]=rfSource(s.id);
    out["method"]="level_fit";
    out["path_loss_exponent"]=anchor_estimate_exponent_;
    out["usable"]=e.valid && baseline>=anchor_estimate_min_baseline_m_;
    out["xy"].append(e.x);out["xy"].append(e.y);
    out["radius_m"]=e.spread;
    out["samples"]=Json::UInt64(s.fit_samples.size());
    out["baseline_m"]=baseline;
    out["rms_db"]=e.rms;
    out["p0_dbm"]=e.p0;
    std_msgs::msg::String message;message.data=encoded(out);send(s.anchor_estimate_publisher,message);
  }
  void recordIndependent(Robot& s,const char* event,double stamp,Json::Value data=Json::Value(Json::objectValue)) {
    data["event"]=event;
    data["stamp"]=stamp;
    s.receiver_log<<encoded(data)<<std::endl;
  }
  void endIndependent(Robot& s,const char* outcome,double t) {
    if(!s.outcome.empty())return;
    s.outcome=outcome;
    Json::Value data;data["travel_m"]=s.travel;
    recordIndependent(s,outcome,t,data);
  }
  // Per-robot mode: does this robot's own merge state hold the whole team in its own frame?
  std::string ownMergeHoldsTeam(const CommergeMapMergeState& m) const {
    const auto& s=robots_.at(per_robot_id_);
    return rssi::ownMergeHoldsTeam(m,per_robot_id_,team_,s.origin_valid,s.origin,s.frame);
  }
  bool mergedMapVerified() const {
    if(!per_robot_id_.empty())return own_merge_complete_;
    return fleet_?fleet_->complete():policy_.complete();
  }
  // No cooperative commit is connected yet. In preparation mode the
  // gradient planner goes on after the verification until a real plan is ready.
  bool mergeComplete() const {return mergedMapVerified() && (!skid_wait_for_cooperative_plan_ || skid_gradient_retired_);}
  bool retainInFlightFleetEvidence() const {return skid_wait_for_cooperative_plan_ && bool(fleet_);}
  std::string explorationPhase() const {
    return skid_wait_for_cooperative_plan_ && mergedMapVerified() ?
      "MERGED_COOPERATIVE_PREPARING_GRADIENT" : controls_.explorationPhase(mergeComplete());
  }
  std::string mergeEvidenceName() const {
    if(!per_robot_id_.empty())return "own_merge_state_holds_the_team";
    return fleet_?"connected_accepted_same_origin_relations_and_actual_three_robot_joint_map":
      "accepted_registration_same_origin_relation_and_actual_two_robot_joint_map";
  }
  bool admitOfficialRequest(const CommergeScanRequest& q,double t) {
    return fleet_?fleet_->observeOfficialRequest(q,ownStates(t),descriptors_,t):
      policy_.observeOfficialRequest(q,ownStates(t),descriptors_,t);
  }
  bool admitResult(const CommergeRegistrationResult& r,double t) {
    const bool admitted=fleet_?fleet_->observeResult(r,t):policy_.observeResult(r,t);
    // One accepted pair cannot start a fleet-wide map timeout or end guidance.
    if(admitted && r.accepted && approval_at_==0 && (!fleet_||fleet_->acceptedConnected()))approval_at_=t;
    return admitted;
  }
  std::string rfSource(const std::string& receiver) const {
    return fixedAnchor()?gradient_config_.rf_source_id:(receiver=="robot1"?"robot2":"robot1");
  }
  bool rfSourceReady() const {
    return !rf_source_contract_failed_ && (gradient_input_=="prior_radio_map"?
      radio_map_receivers_seen_.size()==robot_ids_.size():
      (!fixedAnchor() || rf_source_receivers_seen_.size()==robot_ids_.size()));
  }
  void sourceFields(Json::Value& value) const {
    value["rf_source_mode"]=gradient_config_.rf_source_mode;
    if(!value.isMember("tx_source_type"))value["tx_source_type"]=gradient_config_.rf_source_mode;
    // Moving-peer mode has a receiver-specific source, never a global fake ID.
    if(!value.isMember("rf_source_id")) value["rf_source_id"]=fixedAnchor()?Json::Value(gradient_config_.rf_source_id):Json::Value();
    value["rf_source_contract_ready"]=rfSourceReady();
    value["rf_source_contract_failed"]=rf_source_contract_failed_;
    value["gradient_input"]=gradient_input_;
  }
  void emit(const std::string& event,Json::Value v=Json::Value(Json::objectValue)) {
    v["event"]=event;v["stamp_s"]=now();v["phase"]=phase_;
    sourceFields(v);
    const auto line=encoded(v);
    if(!controller_log_suspended_) {log_<<line<<'\n'; log_.flush();}
    std_msgs::msg::String m;m.data=line;send(events_,m);
    const auto action=controller_log_suspended_?controller_log::Action::Continue:
      controller_log::action(log_,controller_log_size_stop_enabled_,controls_.run_until_merged);
    if(action==controller_log::Action::SuspendDiagnosticFile) {
      controller_log_suspended_=true;log_.close();
      RCLCPP_WARN(get_logger(),"Controller diagnostic file suspended at capacity or IO failure; exploration continues until verified merge");
      Json::Value notice;notice["event"]="controller_diagnostic_file_suspended";
      notice["stamp_s"]=now();notice["phase"]=phase_;notice["motion_unchanged"]=true;
      std_msgs::msg::String notification;notification.data=encoded(notice);send(events_,notification);
    } else if (action==controller_log::Action::StopController) {
      terminal_=true;terminal_reason_="controller_log_resource_or_io_failure";phase_="DONE";policy_.finish(terminal_reason_);
      if(fleet_)fleet_->finish(terminal_reason_);
      for(auto& item:robots_)clearSelectedPath(item.second);
    }
  }
  bool freshPose(const Robot& s,double t) const {
    return s.origin_valid && s.pose_valid && t>=s.stamp && t-s.stamp<=.5 && t>=s.receipt && t-s.receipt<=.5;
  }
  bool freshTerrain(const Robot& s,double t) const {
    return s.terrain && s.terrain_stamp>=s.origin.origin_source_stamp_s && t>=s.terrain_stamp && t-s.terrain_stamp<=2.;
  }
  bool freshNavigationMap(const Robot& s,double t) const {
    if(!s.aerial_mode)return freshTerrain(s,t);
    const auto& m=s.aerial_status;
    // SKID_DRONE_NEARBY_GROUND: the ground its heights count from is enough; from high above a car nothing is measured straight below.
    const bool ground=m.nearby_ground ? m.range_known && std::isfinite(m.range_ground) : m.ground_known && std::isfinite(m.ground_height);
    const double scan=stampSec(m.last_scan_stamp), receipt=s.aerial_status_receipt;
    return s.origin_valid && m.header.frame_id==s.frame && m.origin_epoch==s.origin.origin_epoch &&
      stampSec(m.origin_source_stamp)==s.origin.origin_source_stamp_s && m.map_ready && m.body_state==1 && ground && m.map_revision>0 &&
      scan>=s.origin.origin_source_stamp_s && t>=scan && t-scan<=1.5 &&
      receipt>0 && t>=receipt && t-receipt<=1.5;
  }
  void invalidateViewpointCues(const std::string& reason,const std::string& receiver="") {
    if(!rssi_viewpoint_cue_enabled_ || skid_gradient_retired_)return;
    for(auto& item:robots_) {
      if(!receiver.empty() && item.first!=receiver)continue;
      auto& s=item.second;s.viewpoint_cue_cache.clear();
      s.viewpoint_cue["schema"]="rssi_viewpoint_cue_v1";
      s.viewpoint_cue["frame_id"]=s.frame;
      s.viewpoint_cue["origin_epoch"]=Json::UInt64(s.origin.origin_epoch);
      s.viewpoint_cue["origin_source_stamp_s"]=s.origin.origin_source_stamp_s;
      s.viewpoint_cue["stamp_s"]=now();s.viewpoint_cue["usable"]=false;
      s.viewpoint_cue["vector_xy"]=Json::Value();s.viewpoint_cue["effective_lambda"]=0.;
      s.viewpoint_cue["reason"]=reason;
      std_msgs::msg::String message;message.data=encoded(s.viewpoint_cue);send(s.viewpoint_cue_publisher,message);
    }
  }
  void origin(const std::string& id,const skid_msgs::msg::PoseReferenceStatus& m) {
    auto& s=robots_.at(id);
    const bool valid=m.robot_id==id && m.pose_reference_mode=="local_origin" && !m.global_pose_available &&
      m.origin_initialized && m.initialization_failure_reason.empty() && m.header.frame_id==s.frame &&
      m.local_map_frame==s.frame && m.origin_epoch>0 && !stampIsZero(m.origin_source_stamp);
    if (!valid) {
      if(independent_rssi_ && !s.origin_valid)return;
      if(independent_rssi_) {
        s.recent_power.clear();s.last_power_stamp=0.;s.progress_reference_m=3.;s.signal_span_db=0.;s.spatial_excitation_ratio=0.;
        s.latest_rf_valid=false;s.latest_rf_safe_absence=false;s.ready_at.reset();
      }
      if(s.origin_valid) {history_.invalidateRobot(id);clearSelectedPath(s);s.active.points.clear();s.paths.clear();s.terrain.reset();}
      s.origin_valid=false;s.pose_valid=false;s.local_valid=false;
      s.radio_map_patch=Json::Value();radio_map_receivers_seen_.erase(id);
      invalidateViewpointCues("local_origin_invalidated",independent_rssi_?id:"");return;
    }
    const bool origin_changed=s.origin.origin_epoch!=m.origin_epoch || s.origin.origin_source_stamp_s!=stampSec(m.origin_source_stamp);
    if (s.origin_valid && origin_changed) {
      history_.invalidateRobot(id);clearSelectedPath(s);s.active.points.clear();s.paths.clear();s.terrain.reset();s.local_valid=false;s.pose_valid=false;
      invalidateViewpointCues("origin_changed_requires_new_session",independent_rssi_?id:"");
      if(!independent_rssi_)finish("origin_changed_requires_new_session");
    }
    s.origin={s.frame,m.origin_epoch,stampSec(m.origin_source_stamp)};s.origin_valid=true;
    if(independent_rssi_ && origin_changed) {
      s.recent_power.clear();s.last_power_stamp=0.;s.progress_reference_m=3.;s.signal_span_db=0.;s.spatial_excitation_ratio=0.;
      s.ready_at.reset();s.outcome.clear();s.travel=0.;
      s.source_failed=false;
      s.latest_rf_attempt_s=0.;s.latest_rf_valid=false;s.latest_rf_safe_absence=false;s.latest_rf_session.clear();
      Json::Value data;data["origin"].append(Json::UInt64(m.origin_epoch));data["origin"].append(s.origin.origin_source_stamp_s);
      recordIndependent(s,"origin",s.origin.origin_source_stamp_s,data);
    }
  }
  void pose(const std::string& id,const nav_msgs::msg::Odometry& m) {
    auto& s=robots_.at(id);const auto& p=m.pose.pose.position;
    gp::Point position(p.x,p.y,p.z);const double stamp=stampSec(m.header.stamp), heading=yaw(m.pose.pose.orientation),t=now();
    if (!s.origin_valid || m.header.frame_id!=s.frame || !position.allFinite() || !std::isfinite(heading) ||
        stamp<s.origin.origin_source_stamp_s || stamp<=s.stamp || stamp>t) return;
    if(s.pose_valid) s.travel+=(position.head<2>()-s.position.head<2>()).norm();
    s.position=position;s.stamp=stamp;s.receipt=t;s.heading=heading;s.pose_valid=true;
    if(!skid_gradient_retired_) {
      rssi::LocalPose pose;pose.robot_id=id;pose.frame=s.origin;pose.source_stamp_s=stamp;
      pose.receipt_stamp_s=t;pose.xy=position.head<2>();pose.yaw_rad=heading;
      history_.addPose(pose);
      if(moving_peer_cue_enabled_ || raw_gradient_guidance_)updateDirection(s,t,"own_odometry",false);
    }
    if(controlled_config_.enabled) {
      Json::Value v;v["robot_id"]=id;v["source_stamp_s"]=stamp;v["receipt_stamp_s"]=t;
      v["position"]=pointValue(position);v["yaw_rad"]=heading;v["frame_id"]=s.frame;
      v["origin_epoch"]=Json::UInt64(s.origin.origin_epoch);
      v["origin_source_stamp_s"]=s.origin.origin_source_stamp_s;emit("controlled_pose_sample",v);
    }
  }
  void terrain(const std::string& id,const sensor_msgs::msg::PointCloud2& m) {
    if(skid_gradient_retired_)return;
    auto& s=robots_.at(id);const double stamp=stampSec(m.header.stamp),t=now();
    if (!s.origin_valid || m.header.frame_id!=s.frame || stamp<s.origin.origin_source_stamp_s || t<stamp || t-stamp>2.) return;
    std::vector<gp::TerrainPoint> points;
    try {
      sensor_msgs::PointCloud2ConstIterator<float> x(m,"x"),y(m,"y"),h(m,"intensity");
      for (;x!=x.end();++x,++y,++h) points.push_back({*x,*y,*h});
    } catch (const std::exception& e) {s.terrain.reset();return;}
    s.terrain=std::make_unique<gp::TerrainSupport>(points);s.terrain_stamp=stamp;
  }
  void path(const std::string& id,const std::string& name,const nav_msgs::msg::Path& m) {
    if(skid_gradient_retired_)return;
    auto& s=robots_.at(id);const double stamp=stampSec(m.header.stamp);
    if (!s.origin_valid || m.header.frame_id!=s.frame || stamp<s.origin.origin_source_stamp_s) return;
    gp::Route route;route.id="local_"+name;route.source_stamp_s=stamp;
    for(const auto& pose:m.poses) {const auto& p=pose.pose.position;gp::Point value(p.x,p.y,p.z);
      if(!value.allFinite()) return;
      route.points.push_back(value);}
    s.paths[name]=std::move(route);
  }
  void descriptor(const std::string& id,const CommergeDescriptor& m) {
    const auto& s=robots_.at(id);
    if (!s.origin_valid || m.robot_id!=id || m.pose_reference_mode!="local_origin" || m.local_map_frame!=s.frame ||
        m.origin_epoch!=s.origin.origin_epoch || stampSec(m.origin_source_stamp)!=s.origin.origin_source_stamp_s ||
        stampSec(m.source_stamp)>now() || stampBefore(m.source_stamp,m.origin_source_stamp) || !m.point_count || !m.cached_scan_bytes) return;
    descriptors_[am::descriptorKey(m)]=m;
    // The cache is bounded per robot, oldest first within that robot. One bound over all robots would drop the few, old
    // keyframes of a robot held at the anchor while the others keep mapping, and a later accepted registration that
    // refers to one of them would not be admitted.
    std::size_t own_count=0;
    for(const auto& item:descriptors_)if(item.second.robot_id==id)++own_count;
    while(own_count>descriptor_cache_per_robot_) {
      auto oldest=descriptors_.end();
      for(auto it=descriptors_.begin();it!=descriptors_.end();++it)
        if(it->second.robot_id==id&&(oldest==descriptors_.end()||stampBefore(it->second.source_stamp,oldest->second.source_stamp)))oldest=it;
      descriptors_.erase(oldest);--own_count;}
    retryDeferred(now());
  }
  void rf(const skid_rf_sim::msg::SionnaLinkObservation& m) {
    if(skid_gradient_retired_)return;
    if (!robots_.count(m.rx_id)) return;
    if (m.tx_id!=rfSource(m.rx_id)) {
      if(fixedAnchor()) {Json::Value ignored;ignored["tx_id"]=m.tx_id;ignored["rx_id"]=m.rx_id;
        ignored["tx_source_type"]=m.tx_source_type;ignored["source_stamp_s"]=stampSec(m.source_stamp);
        ignored["reason"]="unselected_RF_source_never_enters_gradient_history";emit("RF_source_ignored",ignored);}
      return;
    }
    Json::Value v;v["tx_id"]=m.tx_id;v["rx_id"]=m.rx_id;v["source_stamp_s"]=stampSec(m.source_stamp);
    v["rf_source_id"]=m.tx_id;v["tx_source_type"]=m.tx_source_type;
    v["receipt_stamp_s"]=now();v["run_id"]=Json::UInt64(m.run_id);v["snapshot_id"]=Json::UInt64(m.snapshot_id);
    if ((fixedAnchor() && m.tx_source_type!="fixed_anchor") ||
        (!fixedAnchor() && !m.tx_source_type.empty() && m.tx_source_type!="moving_peer")) {
      v["reason"]="RF_source_contract_mismatch";emit("RF_rejected",v);
      if(fixedAnchor()) {
        if(independent_rssi_)robots_.at(m.rx_id).source_failed=true;
        else rf_source_contract_failed_=true;
        for(auto& item:robots_) {
          if(independent_rssi_ && item.first!=m.rx_id)continue;
          item.second.latest_rf_valid=false;item.second.latest_rf_safe_absence=false;
          item.second.latest_rf_status="RF_SOURCE_CONTRACT_FAILED";item.second.viewpoint_cue_cache.clear();}
        emit("RF_source_contract_failed",v);
      }
      return;
    }
    if(rf_source_contract_failed_) return;
    auto& receiver=robots_.at(m.rx_id);
    if(receiver.source_failed)return;
    const bool newest=stampSec(m.source_stamp)>=receiver.latest_rf_attempt_s;
    if((independent_rssi_ || rssi_cue_mix_premerge_) && newest && receiver.latest_rf_session!=std::to_string(m.run_id)) {
      receiver.recent_power.clear();receiver.last_power_stamp=0.;receiver.signal_span_db=0.;receiver.spatial_excitation_ratio=0.;
      receiver.progress_reference_m=3.;
    }
    if(newest)receiver.latest_rf_attempt_s=stampSec(m.source_stamp);
    if(m.status!="VALID" || m.path_count==0 || !std::isfinite(m.simulated_rx_power_dbm)) {
      v["reason"]="invalid_sensor_record";v["source_status"]=m.status;emit("RF_rejected",v);
      if(newest){receiver.latest_rf_valid=false;receiver.latest_rf_status=m.status;
        receiver.latest_rf_session=std::to_string(m.run_id);
        receiver.latest_rf_safe_absence=m.status=="NO_PATH" && receiver.origin_valid &&
          stampSec(m.source_stamp)>=receiver.origin.origin_source_stamp_s && stampSec(m.source_stamp)<=now();
        if(moving_peer_cue_enabled_ || raw_gradient_guidance_)updateDirection(receiver,now(),"invalid_RF_status",true);}
      return;
    }
    rssi::DirectedMeasurement sample;sample.rf_id=std::to_string(m.run_id)+":"+std::to_string(m.snapshot_id)+":"+m.tx_id+":"+m.rx_id;
    sample.source_session=std::to_string(m.run_id);sample.tx_id=m.tx_id;sample.rx_id=m.rx_id;
    sample.tx_source_type=fixedAnchor()?m.tx_source_type:"moving_peer";
    sample.source_stamp_s=stampSec(m.source_stamp);sample.receipt_stamp_s=now();sample.rssi_dbm=m.simulated_rx_power_dbm;
    std::string reason;const bool accepted=history_.addMeasurement(sample,&reason);
    if(accepted && fixedAnchor())rf_source_receivers_seen_.insert(m.rx_id);
    if(newest && reason!="duplicate_directed_RF_measurement") {
      receiver.latest_rf_valid=accepted;receiver.latest_rf_safe_absence=false;
      receiver.latest_rf_status=accepted?"VALID":"RF_ADMISSION_FAILED:"+reason;
      receiver.latest_rf_session=sample.source_session;
    }
    v["rssi_dbm"]=sample.rssi_dbm;v["rf_id"]=sample.rf_id;v["reason"]=reason;v["history_admitted"]=accepted;
    v["own_position_now_not_measurement_pose"]=pointValue(robots_.at(m.rx_id).position);
    if(accepted) for(const auto& admitted:history_.samples(m.rx_id,m.tx_id)) if(admitted.rf_id==sample.rf_id) {
      Json::Value p; p["own_xy"]=Json::arrayValue;p["peer_xy"]=Json::arrayValue;
      for(int i=0;i<2;++i){p["own_xy"].append(admitted.own_xy[i]);if(!fixedAnchor())p["peer_xy"].append(admitted.peer_xy[i]);}
      if(fixedAnchor())p["peer_xy"]=Json::Value();
      p["own_source_stamp_s"]=admitted.own_source_stamp_s?Json::Value(*admitted.own_source_stamp_s):Json::Value();
      p["peer_source_stamp_s"]=admitted.peer_source_stamp_s?Json::Value(*admitted.peer_source_stamp_s):Json::Value();
      p["peer_yaw_rad"]=fixedAnchor()?Json::Value():Json::Value(admitted.peer_yaw_rad);
      p["stationary_segment_id"]=admitted.stationary_segment_id;
      p["continuity_context_id"]=admitted.continuity_context_id;
      for(const auto& frame:std::vector<std::pair<std::string,rssi::FrameIdentity>>{{"own_frame",admitted.own_frame},{"peer_frame",admitted.peer_frame}}) {
        if(fixedAnchor() && frame.first=="peer_frame") {p[frame.first]=Json::Value();continue;}
        p[frame.first]["frame_id"]=frame.second.frame_id;p[frame.first]["origin_epoch"]=Json::UInt64(frame.second.origin_epoch);
        p[frame.first]["origin_source_stamp_s"]=frame.second.origin_source_stamp_s;
      }
      v["admitted_measurement_pose"]=p;break;
    }
    emit("actual_directed_RF",v);
    // Arrival thresholds consume actual admitted RF observations independently
    // of viewpoint-cue identifiability and without a navigation state machine.
    const bool have_pose=accepted && v["admitted_measurement_pose"].isObject();
    const bool record_sample=independent_rssi_ && newest && have_pose && sample.source_stamp_s>receiver.last_power_stamp;
    if(record_sample) {
      if(sample.source_stamp_s-receiver.last_power_stamp>1.)receiver.recent_power.clear();
      receiver.last_power_stamp=sample.source_stamp_s;
      receiver.recent_power.push_back(sample.rssi_dbm);
      if(receiver.recent_power.size()>5)receiver.recent_power.pop_front();
      auto levels=receiver.recent_power;std::sort(levels.begin(),levels.end());
      const double median=.5*(levels[(levels.size()-1)/2]+levels[levels.size()/2]);
      receiver.progress_reference_m=touch_stage_enabled_?.5+2.5*std::clamp((touch_dbm_-median)/10.,0.,1.):3.;
    }
    if((controls_.gradient_only_premerge || independent_rssi_) && have_pose) {
      Json::Value arrival;
      arrival["schema"]="rf_arrival_sample_v1";
      arrival["frame_id"]=receiver.frame;
      arrival["origin_epoch"]=Json::UInt64(receiver.origin.origin_epoch);
      arrival["origin_source_stamp_s"]=receiver.origin.origin_source_stamp_s;
      arrival["source_stamp_s"]=sample.source_stamp_s;
      arrival["rf_source_mode"]=gradient_config_.rf_source_mode;
      arrival["rf_source_id"]=rfSource(receiver.id);
      arrival["rssi_dbm"]=sample.rssi_dbm;
      std_msgs::msg::String message;message.data=encoded(arrival);
      send(receiver.arrival_sample_publisher,message);
    }
    if(anchor_estimate_enabled_ && newest && have_pose)
      updateAnchorEstimate(receiver,v["admitted_measurement_pose"]["own_xy"],sample.rssi_dbm,sample.source_stamp_s);
    if((moving_peer_cue_enabled_ || raw_gradient_guidance_) && newest)updateDirection(receiver,now(),accepted?"accepted_directed_RF":"RF_admission_failed",true);
    if(record_sample) {
      const auto& cue=receiver.viewpoint_cue;
      Json::Value data;
      data["xy"]=v["admitted_measurement_pose"]["own_xy"];data["dbm"]=sample.rssi_dbm;
      data["source_session"]=sample.source_session;data["rf_id"]=sample.rf_id;
      data["vector_xy"]=cue["vector_xy"];data["cue_source_stamp_s"]=cue["source_stamp_s"];
      data["reason"]=cue["usable"].asBool()?cue["raw_source"]:cue["reason"];
      data["cells"]=receiver.direction.diagnostics.get("grid_aggregated_cell_count",0);
      data["signal_confidence"]=cue.get("signal_confidence",0.);data["span_db"]=receiver.signal_span_db;
      data["progress_reference_m"]=receiver.progress_reference_m;
      recordIndependent(receiver,"observation",sample.source_stamp_s,data);
    }
  }
  void radioMapPatch(const std::string& id,const std::string& message) {
    if(skid_gradient_retired_)return;
    auto& s=robots_.at(id);
    try {
      if(message.size()>512*1024)throw std::invalid_argument("patch message too large");
      Json::Value p;Json::CharReaderBuilder b;std::string error;
      const auto reader=std::unique_ptr<Json::CharReader>(b.newCharReader());
      if(!reader->parse(message.data(),message.data()+message.size(),&p,&error) ||
         p["map_id"].asString()!=prior_radio_map_id_)throw std::invalid_argument("invalid prior map ID/JSON");
      if(radio_map::numeric(s.radio_map_patch["source_stamp_s"]) && radio_map::numeric(p["source_stamp_s"]) &&
         p["source_stamp_s"].asDouble()<s.radio_map_patch["source_stamp_s"].asDouble())return;
      s.radio_map_patch=p;
    }catch(const std::exception& e) {
      s.radio_map_patch=Json::Value();Json::Value v;v["robot_id"]=id;v["reason"]=e.what();emit("radio_map_patch_rejected",v);
    }
    updateRadioMapDirection(s,now(),"prior_map_patch_received",true);
  }
  void updateRadioMapDirection(Robot& s,double t,const std::string& trigger,bool full) {
    if(skid_gradient_retired_)return;
    radio_map::Context c;c.robot=s.id;c.frame=s.frame;c.epoch=s.origin.origin_epoch;
    c.origin_stamp=s.origin.origin_source_stamp_s;c.stamp=s.stamp;c.now=t;c.local_xy=s.position.head<2>();
    c.fresh=!terminal_ && !rf_source_contract_failed_ && freshPose(s,t);
    radio_map::Estimate e;
    try {e=radio_map::estimate(s.radio_map_patch,c,rfSource(s.id));}
    catch(const std::exception&) {e.reason="malformed_patch";}
    if(e.valid_patch)radio_map_receivers_seen_.insert(s.id);
    s.viewpoint_cue=radio_map::cue(s.radio_map_patch,c,rfSource(s.id),e);
    s.viewpoint_cue["rssi_viewpoint_guidance_enabled"]=false;
    s.viewpoint_cue["gradient_only_premerge_active"]=controls_.gradientOnlyActive(mergeComplete());
    s.viewpoint_cue["exploration_phase"]=explorationPhase();
    sourceFields(s.viewpoint_cue);
    std_msgs::msg::String out;out.data=encoded(s.viewpoint_cue);send(s.viewpoint_cue_publisher,out);
    s.direction=rssi::DirectionResult{};s.direction.schema="commerge.prior_radio_map_direction.cpp.v1";
    s.direction.rx_id=s.id;s.direction.tx_id=rfSource(s.id);s.direction.tx_source_type="fixed_anchor";
    s.direction.direction_kind="prior_radio_map_ascent_not_measured_RF_or_source_bearing";
    s.direction.status=e.usable?"RAW_PRIOR_MAP_CUE":"PRIOR_MAP_UNAVAILABLE";s.direction.reasons.push_back(e.reason);
    if(radio_map::numeric(s.radio_map_patch["source_stamp_s"]))s.direction.source_stamp_s=s.radio_map_patch["source_stamp_s"].asDouble();
    if(e.usable){s.direction.gradient_xy=e.sum;s.direction.diagnostic_angle_rad=std::atan2(e.sum.y(),e.sum.x());}
    auto& d=s.direction.diagnostics;d["grid_cells"]=e.cells;d["raw_gradient_cue"]=s.viewpoint_cue;
    d["grid_aggregated_cell_count"]=e.stencil_count;d["map_id"]=prior_radio_map_id_;
    d["gradient_covariance"]=Json::Value();d["statistical_confidence_claimed"]=false;
    s.estimate_id=++estimate_sequence_;
    auto v=rssi::directionResultValue(s.direction);v["estimate_id"]=Json::UInt64(s.estimate_id);
    v["update_trigger"]=trigger;v["full_record"]=full;v["rssi_viewpoint_cue"]=s.viewpoint_cue;
    v["new_RF_measurement"]=false;v["local_patch_pose_stamp_s"]=s.viewpoint_cue["source_stamp_s"];
    if(!full)v["diagnostics"].removeMember("grid_cells");
    emit("prior_radio_map_direction",v);
  }
  void updateDirection(Robot& s,double t,const std::string& trigger,bool full) {
    if(skid_gradient_retired_)return;
    if(gradient_input_=="prior_radio_map") {updateRadioMapDirection(s,t,trigger,full);return;}
    const auto compute_start=std::chrono::system_clock::now();
    const auto guarded=history_.estimate(s.id,rfSource(s.id),t);
    s.direction=guarded;
    if(controls_.gradient_estimator=="grid") {
      rssi::GridConfig grid_config;grid_config.raw_gradient_guidance=raw_gradient_guidance_;
      s.direction=rssi::inferGridDirection(s.direction,grid_config,
        freshPose(s,t)?std::optional<Eigen::Vector2d>(s.position.head<2>()):std::nullopt);
    }
    // Capture the raw vector BEFORE the gating on the current RF below. The
    // separate viewpoint cache may retain its last usable direction for 10 s
    // on NO_PATH, while current sensor status stays RF_UNAVAILABLE below.
    if(rssi_viewpoint_cue_enabled_) {
      const Robot* peer=fixedAnchor()?nullptr:&robots_.at(rfSource(s.id));
      rssi::ViewpointCueContext context;
      context.rf_source_mode=gradient_config_.rf_source_mode;context.rf_source_id=rfSource(s.id);
      context.own_frame=s.origin;if(peer)context.peer_frame=peer->origin;
      context.own_pose_fresh=!terminal_ && !rf_source_contract_failed_ && !s.source_failed && freshPose(s,t);
      context.peer_pose_fresh=peer && freshPose(*peer,t);
      context.current_rf_valid=s.latest_rf_valid;context.unavailable_reuse_allowed=s.latest_rf_safe_absence;
      context.current_rf_status=s.latest_rf_status;context.current_rf_session=s.latest_rf_session;
      s.viewpoint_cue=s.viewpoint_cue_cache.update(guarded,s.direction,context,t);
      if(independent_rssi_ || rssi_cue_mix_premerge_) {
        // Only cost metadata is appended. The direction, RF identity, timestamp
        // and NO_PATH lifetime belong entirely to the grid cue cache.
        if(context.current_rf_valid) {
          const auto bounds=std::minmax_element(guarded.history.begin(),guarded.history.end(),
            [](const auto& a,const auto& b){return a.rssi_dbm<b.rssi_dbm;});
          s.signal_span_db=guarded.history.empty()?0.:bounds.second->rssi_dbm-bounds.first->rssi_dbm;
          const auto& ratio=guarded.diagnostics["excitation_eigenratio"];
          s.spatial_excitation_ratio=ratio.isNumeric()?ratio.asDouble():0.;
        }
        const double signal_confidence=s.viewpoint_cue["usable"].asBool()?
          std::min(1.,s.signal_span_db/(2.*std::sqrt(2.)*gradient_config_.noise_floor_db)):0.;
        if(independent_q_spatial_support_) {
          const double spatial_weight=rssi::spatialExcitationWeight(
            s.spatial_excitation_ratio,gradient_config_.minimum_excitation_eigenratio);
          s.viewpoint_cue["signal_span_confidence"]=signal_confidence;
          s.viewpoint_cue["spatial_excitation_ratio"]=s.spatial_excitation_ratio;
          s.viewpoint_cue["spatial_excitation_reference"]=gradient_config_.minimum_excitation_eigenratio;
          s.viewpoint_cue["spatial_excitation_weight"]=spatial_weight;
          s.viewpoint_cue["signal_confidence"]=signal_confidence*spatial_weight;
        } else s.viewpoint_cue["signal_confidence"]=signal_confidence;
        s.viewpoint_cue["progress_reference_m"]=s.progress_reference_m;
      }
      // Optional scene gate: under heavy multipath the per-cycle raw cue flips sign,
      // so only hand the local planner a cue when the guarded estimator is IDENTIFIABLE.
      if(cue_requires_identifiable_ && s.direction.status!="IDENTIFIABLE" && s.viewpoint_cue["usable"].asBool()) {
        s.viewpoint_cue["usable"]=false;s.viewpoint_cue["vector_xy"]=Json::Value();
        s.viewpoint_cue["effective_lambda"]=0.;s.viewpoint_cue["reason"]="cue_gate_requires_IDENTIFIABLE";
        if(independent_rssi_ || rssi_cue_mix_premerge_)s.viewpoint_cue["signal_confidence"]=0.;
      }
      s.viewpoint_cue["rssi_viewpoint_guidance_enabled"]=rssi_viewpoint_guidance_enabled_ &&
        !(controls_.gradient_only_premerge && mergeComplete());
      if(controls_.gradient_only_premerge) {
        s.viewpoint_cue["gradient_only_premerge_active"]=controls_.gradientOnlyActive(mergeComplete());
        s.viewpoint_cue["exploration_phase"]=explorationPhase();
      }
      s.viewpoint_cue["latest_RF_attempt_source_s"]=s.latest_rf_attempt_s;
      s.viewpoint_cue["own_pose_source_stamp_s"]=s.stamp;
      s.viewpoint_cue["peer_pose_source_stamp_s"]=peer?Json::Value(peer->stamp):Json::Value();
      sourceFields(s.viewpoint_cue);
      std_msgs::msg::String message;message.data=encoded(s.viewpoint_cue);send(s.viewpoint_cue_publisher,message);
    }
    // Without valid current RF the external guidance is invalid, although the
    // viewpoint cue above may be held. No synthetic RSSI is ever inserted into history.
    if((moving_peer_cue_enabled_ || raw_gradient_guidance_) && !s.latest_rf_valid) {
      s.direction.cue_weight=0.;
      s.direction.diagnostics["moving_peer_cue"]["weight"]=0.;
      s.direction.diagnostics["moving_peer_cue"]["usable"]=false;
      s.direction.diagnostics["moving_peer_cue"]["current_RF_unavailable"]=true;
      s.direction.diagnostics["moving_peer_cue"]["angle_rad"]=Json::Value();
      auto& probability=s.direction.diagnostics["moving_peer_cue"]["angle_probability"];
      if(probability.isArray() && !probability.empty())for(auto& value:probability)value=1./probability.size();
      s.direction.status="RF_UNAVAILABLE";s.direction.best_angle_rad.reset();
      s.direction.directional_resultant=0.;
      if(!s.direction.angle_probability.empty())std::fill(s.direction.angle_probability.begin(),s.direction.angle_probability.end(),
          1./s.direction.angle_probability.size());
      if(raw_gradient_guidance_) {
        auto& raw=s.direction.diagnostics["raw_gradient_cue"];
        raw["usable"]=false;raw["vector_xy"]=Json::Value();raw["angle_rad"]=Json::Value();
        raw["reason"]="current_RF_unavailable";raw["current_RF_unavailable"]=true;
      }
    }
    s.estimate_id=++estimate_sequence_;
    auto v=rssi::directionResultValue(s.direction);v["estimate_id"]=Json::UInt64(s.estimate_id);
    v["update_trigger"]=trigger;v["full_record"]=full;
    v["computation_wall_s"]=std::chrono::duration<double>(std::chrono::system_clock::now()-compute_start).count();
    v["own_pose_source_stamp_s"]=s.stamp;v["own_pose_receipt_stamp_s"]=s.receipt;
    v["latest_RF_valid"]=s.latest_rf_valid;v["latest_RF_attempt_source_s"]=s.latest_rf_attempt_s;
    if(rssi_viewpoint_cue_enabled_)v["rssi_viewpoint_cue"]=s.viewpoint_cue;
    v["numeric_fit"]=s.direction.diagnostics["design_rank"].asInt()==3 && bool(s.direction.gradient_covariance);
    v["same_RF_recomputed_is_not_new_RF"]=true;
    if(!full) {v.removeMember("history");v["diagnostics"].removeMember("grid_cells");}
    emit("direction_estimate",v);
  }
  bool usableMovingCue(const Robot& s,double t) const {
    const auto& c=s.direction.diagnostics["moving_peer_cue"];
    return moving_peer_cue_enabled_ && s.latest_rf_valid && freshPose(s,t) &&
      freshPose(robots_.at(s.id=="robot1"?"robot2":"robot1"),t) &&
      s.direction.source_stamp_s && t>=*s.direction.source_stamp_s && t-*s.direction.source_stamp_s<=gradient_config_.maximum_source_age_s &&
      c["usable"].asBool() && c["weight"].isNumeric() && c["weight"].asDouble()>0;
  }
  bool usableRawGradient(const Robot& s,double t) const {
    const auto& raw=s.direction.diagnostics["raw_gradient_cue"];
    const auto& vector=raw["vector_xy"];
    if(!raw_gradient_guidance_ || !s.latest_rf_valid || !freshPose(s,t) ||
       (!fixedAnchor() && !freshPose(robots_.at(s.id=="robot1"?"robot2":"robot1"),t)) ||
       !s.direction.source_stamp_s || t<*s.direction.source_stamp_s ||
       (gradient_config_.enforce_source_age_limit &&
        t-*s.direction.source_stamp_s>gradient_config_.maximum_source_age_s) ||
       !raw["usable"].asBool() || !vector.isArray() || vector.size()!=2 ||
       !vector[0].isNumeric() || !vector[1].isNumeric())return false;
    const Eigen::Vector2d gradient(vector[0].asDouble(),vector[1].asDouble());
    return gradient.allFinite() && std::isfinite(gradient.norm()) && gradient.norm()>1e-12;
  }
  void scoreRawGuidance(Robot& s,double t) {
    const bool local_fresh=s.local_valid && stampSec(s.local_waypoint.header.stamp)>=s.origin.origin_source_stamp_s &&
      t>=stampSec(s.local_waypoint.header.stamp) && t-stampSec(s.local_waypoint.header.stamp)<=2.;
    const bool usable=local_fresh && usableRawGradient(s,t);
    const auto& raw=s.direction.diagnostics["raw_gradient_cue"];
    const Eigen::Vector2d vector=usable?Eigen::Vector2d(raw["vector_xy"][0].asDouble(),raw["vector_xy"][1].asDouble()):Eigen::Vector2d::Zero();
    const gp::Point native(s.local_waypoint.point.x,s.local_waypoint.point.y,s.local_waypoint.point.z);
    const auto choice=gp::chooseLocalRaw(usable?candidates(s,t,2.5):std::vector<gp::Route>{},
        native.head<2>()-s.position.head<2>(),vector,raw_gradient_score_weight_);
    Json::Value why;why["decision_id"]=Json::UInt64(++decision_sequence_);why["estimate_id"]=Json::UInt64(s.estimate_id);
    why["robot_id"]=s.id;why["score_mode"]="raw_gradient_direct";why["raw_gradient_guidance"]=true;
    why["reason"]=choice.reason;why["cue_usable"]=usable;why["raw_gradient_cue"]=raw;
    why["raw_gradient_score_weight"]=raw_gradient_score_weight_;why["statistical_or_moving_cue_weight_used"]=false;
    why["changed_selection"]=choice.changed_selection;why["baseline_candidate_id"]=choice.baseline_candidate_id;
    why["selected_candidate_id"]=choice.selected_candidate_id;
    why["baseline_is_local_planner_continuity_proxy_not_internal_gain"]=true;
    why["native_local_planner_waypoint"]=pointValue(native);why["native_local_planner_source_s"]=stampSec(s.local_waypoint.header.stamp);
    why["own_frame"]=s.frame;why["origin_epoch"]=Json::UInt64(s.origin.origin_epoch);
    why["gradient_estimator"]=controls_.gradient_estimator;why["direction_status"]=s.direction.status;
    why["direction_source_stamp_s"]=s.direction.source_stamp_s?Json::Value(*s.direction.source_stamp_s):Json::Value();
    why["used_rf_ids"]=Json::arrayValue;for(const auto& id:s.direction.used_rf_ids)why["used_rf_ids"].append(id);
    why["candidate_scores"]=Json::arrayValue;bool positive_selection=false;
    for(const auto& c:choice.scores) {Json::Value v;v["candidate_id"]=c.id;v["local_planner_continuity_score"]=c.local_continuity_score;
      v["directional_alignment"]=c.directional_alignment;v["raw_gradient_contribution"]=c.cue_contribution;
      v["combined_score"]=c.combined_score;why["candidate_scores"].append(v);
      if(c.id==choice.selected_candidate_id && c.directional_alignment>0)positive_selection=true;}
    const bool apply=controls_.guidanceAllowed(task_start_>0);
    why["guidance_application_enabled"]=apply;why["selected_positive_signal_alignment"]=positive_selection;
    why["selected_for_issue"]=apply && choice.changed_selection && positive_selection;
    why["unchanged_native_local_planner_forwarded_when_application_disabled"]=!apply;
    emit("guidance_candidate_scored",why);
    if(apply && choice.changed_selection && positive_selection)issue(s,choice.route,"GRADIENT",why);
  }
  am::OwnStates ownStates(double t) const {
    am::OwnStates out;
    for(const auto& item:robots_) {const auto& s=item.second;am::OwnState a;
      a.robot_id=s.id;a.frame_id=s.frame;a.origin_epoch=s.origin.origin_epoch;a.origin_stamp_s=s.origin.origin_source_stamp_s;
      a.x=s.position.x();a.y=s.position.y();a.yaw=s.heading;a.source_stamp_s=s.stamp;a.receipt_stamp_s=s.receipt;
      a.safe=freshPose(s,t)&&freshNavigationMap(s,t)&&!s.energy&&!controlledHold(s.id,t);a.segment_active=!s.active.points.empty();
      a.remaining_distance_m=controls_.run_until_merged?std::numeric_limits<double>::max():
        distance_limit_-(task_start_>0?s.travel-s.task_travel_start:0.);out[s.id]=a;}
    return out;
  }
  void native(const std_msgs::msg::String& m) {
    if(fleet_)return; // Three-Scout routing is official AC only, never the pair policy.
    Json::Value v;Json::CharReaderBuilder builder;std::string error;
    auto reader=std::unique_ptr<Json::CharReader>(builder.newCharReader());
    if(!reader->parse(m.data.data(),m.data.data()+m.data.size(),&v,&error)) return;
    const auto previous=policy_.evidence().session_key;
    am::NativeEvidence e;
    try { e=policy_.observeNative(v,ownStates(now()),descriptors_,now()); }
    catch(const std::exception& error) {Json::Value bad;bad["reason"]=error.what();emit("malformed_native_ignored",bad);return;}
    last_native_=v;
    if(e.valid && !previous.empty() && previous!=e.session_key) for(auto& item:robots_) clearSegment(item.second,"native_reference_changed");
    Json::Value log;log["valid"]=e.valid;log["common_observation"]=e.common_observation;
    log["reason"]=e.reason;log["native"]=v;emit("native_evidence",log);
    retryDeferred(now());
  }
  bool currentRequest(const CommergeScanRequest& m) const {
    if(!robots_.count(m.target_robot_id)||!robots_.count(m.source_robot_id)||m.target_robot_id==m.source_robot_id) return false;
    const auto& a=robots_.at(m.target_robot_id);const auto& b=robots_.at(m.source_robot_id);
    return a.origin_valid && b.origin_valid && m.target_pose_reference_mode=="local_origin" &&
      m.source_pose_reference_mode=="local_origin" && m.target_origin_epoch==a.origin.origin_epoch &&
      m.source_origin_epoch==b.origin.origin_epoch && stampSec(m.target_origin_source_stamp)==a.origin.origin_source_stamp_s &&
      stampSec(m.source_origin_source_stamp)==b.origin.origin_source_stamp_s && m.target_map_frame==a.frame && m.source_map_frame==b.frame;
  }
  void request(const CommergeScanRequest& m) {
    if(terminal_ || (controls_.gradient_only_premerge && mergeComplete() && !retainInFlightFleetEvidence()) || !currentRequest(m)) return;
    if(admitted_requests_.count(m.request_id))return;
    const bool admitted=official_commerge_enabled_ ? admitOfficialRequest(m,now()) :
      policy_.observeRequest(m,now());Json::Value v;v["request_id"]=Json::UInt64(m.request_id);v["policy_admitted"]=admitted;
    v["target_keyframe_id"]=Json::UInt64(m.target_keyframe_id);v["source_keyframe_id"]=Json::UInt64(m.source_keyframe_id);
    v["target_robot_id"]=m.target_robot_id;v["source_robot_id"]=m.source_robot_id;
    v["official_commerge_enabled"]=official_commerge_enabled_;
    v["descriptor_similarity"]=m.descriptor_similarity;v["cached_descriptors"]=Json::UInt64(descriptors_.size());
    v["source_stamp_s"]=stampSec(m.header.stamp);emit("native_request",v);
    if(admitted) {admitted_requests_.insert(m.request_id);deferred_requests_.erase(m.request_id);}
    else {deferred_requests_[m.request_id]=m;if(deferred_requests_.size()>32)deferred_requests_.erase(deferred_requests_.begin());}
    // Admission and registration consume cached observations asynchronously.
    // Preserve the current route, waypoint and upstream safety arbitration.
    retryDeferred(now());
  }
  void result(const CommergeRegistrationResult& m) {
    if(terminal_ || (controls_.gradient_only_premerge && mergeComplete() && !retainInFlightFleetEvidence()) || admitted_results_.count(m.request_id))return;
    const bool admitted=admitResult(m,now());Json::Value v;v["request_id"]=Json::UInt64(m.request_id);
    v["target_robot_id"]=m.target_robot_id;v["source_robot_id"]=m.source_robot_id;
    v["accepted"]=m.accepted;v["policy_admitted"]=admitted;v["failure_reason"]=m.failure_reason;
    v["coarse_inliers"]=m.coarse_inliers;v["fitness"]=std::isfinite(m.fitness)?Json::Value(m.fitness):Json::Value();
    v["reverse_fitness"]=std::isfinite(m.reverse_fitness)?Json::Value(m.reverse_fitness):Json::Value();emit("native_result",v);
    if(admitted){admitted_results_.insert(m.request_id);deferred_results_.erase(m.request_id);}
    else{deferred_results_[m.request_id]=m;if(deferred_results_.size()>32)deferred_results_.erase(deferred_results_.begin());}
  }
  void retryDeferred(double t) {
    if(terminal_ || (controls_.gradient_only_premerge && mergeComplete() && !retainInFlightFleetEvidence()))return;
    if(!last_native_.isNull()) {
      try {policy_.observeNative(last_native_,ownStates(t),descriptors_,t);}
      catch(const std::exception& e) {last_native_=Json::Value();Json::Value v;v["reason"]=e.what();emit("malformed_deferred_native_ignored",v);}
    }
    for(auto it=deferred_requests_.begin();it!=deferred_requests_.end();) {
      if(t-stampSec(it->second.header.stamp)>30 || !currentRequest(it->second)){it=deferred_requests_.erase(it);continue;}
      const bool admitted=official_commerge_enabled_ ? admitOfficialRequest(it->second,t) :
        policy_.observeRequest(it->second,t);
      if(admitted) {admitted_requests_.insert(it->first);Json::Value v;v["request_id"]=Json::UInt64(it->first);
        emit("deferred_native_request_admitted",v);it=deferred_requests_.erase(it);}
      else ++it;
    }
    for(auto it=deferred_results_.begin();it!=deferred_results_.end();) {
      if(t-stampSec(it->second.header.stamp)>30){it=deferred_results_.erase(it);continue;}
      if(admitResult(it->second,t)) {admitted_results_.insert(it->first);Json::Value v;v["request_id"]=Json::UInt64(it->first);v["accepted"]=it->second.accepted;
        emit("deferred_native_result_admitted",v);it=deferred_results_.erase(it);}
      else ++it;
    }
  }
  std::vector<gp::Route> candidates(Robot& s,double t,double maximum) {
    if(!freshPose(s,t)||!freshTerrain(s,t)||s.energy) return {};
    std::vector<gp::Route> paths;for(const auto& item:s.paths) paths.push_back(item.second);
    auto routes=gp::localCandidates(s.position,paths,t,maximum);std::vector<gp::Route> admitted;
    for(const auto& route:routes) {
      auto reason=s.terrain->rejection(route.points);
      for(const auto& failed:s.failed_goals) if(t-failed.first<20 && (route.points.back().head<2>()-failed.second.head<2>()).norm()<1.) reason="recent_failed_goal";
      Json::Value v;v["robot_id"]=s.id;v["candidate_id"]=route.id;v["length_m"]=route.length_m;
      v["endpoint"]=pointValue(route.points.back());v["terrain_stamp_s"]=s.terrain_stamp;v["admitted"]=reason.empty();v["reason"]=reason;
      emit("candidate_admission",v);if(reason.empty()) admitted.push_back(route);
    }
    return admitted;
  }
  void publish(Robot& s,const gp::Point& p) {
    geometry_msgs::msg::PointStamped m;m.header.frame_id=s.frame;m.header.stamp=rclcpp::Node::now();
    m.point.x=p.x();m.point.y=p.y();m.point.z=p.z();send(s.nominal,m);
  }
  void publishHold(Robot& s,double t) {
    // Aerial final_stop already asks the backend to hold its measured BODY.
    // Ground holds use the same body XY as the local planner/AEDE. RF history and every
    // direction estimate still use the unmodified sensor position.
    if(!s.aerial_mode&&freshPose(s,t)) {
      gp::Point body=s.position;
      body.x()-=std::cos(s.heading)*s.navigation_sensor_offset_x-std::sin(s.heading)*s.navigation_sensor_offset_y;
      body.y()-=std::sin(s.heading)*s.navigation_sensor_offset_x+std::cos(s.heading)*s.navigation_sensor_offset_y;
      publish(s,body);
    }
  }
  void clearSelectedPath(Robot& s) {
    if(!s.selected_path_visible)return;
    nav_msgs::msg::Path empty;empty.header.frame_id=s.frame;empty.header.stamp=rclcpp::Node::now();
    send(s.chosen_path,empty);s.selected_path_visible=false;
  }
  void clearSegment(Robot& s,const std::string& reason) {
    clearSelectedPath(s);
    if(s.active.points.empty()) return;
    if(controlled_config_.enabled && s.id=="robot1" && s.active_mode=="CONTROLLED_MEASUREMENT") {
      const auto leg=controlled_route_.legIndex();
      const auto fixed_target=controlled_route_.target();
      const std::string controlled_reason=reason=="goal_reached"&&!controlled_route_.fixedCornerReached(s.position)
        ?"controlled_fixed_corner_not_reached":reason;
      controlled_route_.segmentEnded(now(),controlled_reason);
      Json::Value state;state["leg_index"]=Json::UInt64(leg);state["reason"]=controlled_reason;
      state["completed_legs"]=Json::UInt64(controlled_route_.completedLegs());
      state["goal"]=pointValue(s.active.points.back());state["position"]=pointValue(s.position);
      state["fixed_corner"]=pointValue(fixed_target);
      state["route_phase"]=controlled_route_.phase();
      if(controlled_reason=="goal_reached") emit("controlled_route_leg_completed",state);
      else emit("controlled_route_leg_aborted",state);
    }
    Json::Value v;v["robot_id"]=s.id;v["candidate_id"]=s.active.id;v["reason"]=reason;
    v["segment_id"]=Json::UInt64(s.segment_id);v["decision_id"]=Json::UInt64(s.active_decision_id);
    v["mode"]=s.active_mode;v["issued_at_s"]=s.issued_at;v["ended_pose_source_s"]=s.stamp;
    v["own_frame"]=s.frame;v["origin_epoch"]=Json::UInt64(s.origin.origin_epoch);
    v["position"]=pointValue(s.position);v["start_position"]=pointValue(s.segment_start);
    v["odometry_travel_m"]=s.travel-s.segment_travel_start;
    v["odometry_travel_not_physical_GT"]=true;v["actual_motion_seen"]=s.moving_seen;
    v["displacement_m"]=(s.position.head<2>()-s.segment_start.head<2>()).norm();emit("segment_ended",v);
    s.active.points.clear();s.active_mode.clear();
  }
  void issue(Robot& s,gp::Route route,const std::string& mode,Json::Value reason) {
    if(rssi_viewpoint_cue_enabled_ && mode=="GRADIENT") {
      reason["robot_id"]=s.id;reason["reason"]="local_planner_viewpoint_mode_forbids_external_gradient_waypoint_override";
      emit("external_gradient_override_blocked",reason);return;
    }
    const double t=now();route=gp::boundedPrefix(s.position,route,mode=="REOBSERVE"?1.:2.5);
    if(!freshPose(s,t)||!freshTerrain(s,t)||s.energy||controlledHold(s.id,t)||route.points.size()<2 || !s.terrain->rejection(route.points).empty()) return;
    if(controls_.observationBudgetActive(mergeComplete()) && task_start_>0 && route.length_m>distance_limit_-(s.travel-s.task_travel_start)) return;
    s.active=std::move(route);s.next=1;s.active_mode=mode;s.issued_at=t;s.progress_at=t;
    s.segment_id=++segment_sequence_;s.active_decision_id=reason["decision_id"].asUInt64();
    s.segment_travel_start=s.travel;
    s.segment_start=s.position;s.moving_seen=false;s.best_remaining=(s.active.points.back().head<2>()-s.position.head<2>()).norm();
    reason["robot_id"]=s.id;reason["candidate_id"]=s.active.id;reason["mode"]=mode;
    reason["segment_id"]=Json::UInt64(s.segment_id);reason["estimate_id"]=Json::UInt64(s.estimate_id);
    reason["own_frame"]=s.frame;reason["origin_epoch"]=Json::UInt64(s.origin.origin_epoch);
    reason["origin_source_stamp_s"]=s.origin.origin_source_stamp_s;
    reason["start_position"]=pointValue(s.position);reason["start_odometry_travel_m"]=s.travel;
    reason["pose_source_stamp_s"]=s.stamp;
    reason["route"]=Json::arrayValue;for(const auto& p:s.active.points) reason["route"].append(pointValue(p));
    reason["length_m"]=s.active.length_m;reason["pose_age_s"]=t-s.stamp;reason["terrain_age_s"]=t-s.terrain_stamp;
    publish(s,s.active.points[s.next]);emit("goal_issued",reason);
    if(mode!="GRADIENT" && mode!="CONTROLLED_MEASUREMENT") policy_.actionIssued(s.id,t);
    nav_msgs::msg::Path path;path.header.frame_id=s.frame;path.header.stamp=rclcpp::Node::now();
    for(const auto& p:s.active.points){geometry_msgs::msg::PoseStamped pose;pose.header=path.header;pose.pose.orientation.w=1;
      pose.pose.position.x=p.x();pose.pose.position.y=p.y();pose.pose.position.z=p.z();path.poses.push_back(pose);}
    if(!terminal_) {send(s.chosen_path,path);s.selected_path_visible=true;}
  }
  bool segmentTick(Robot& s,double t) {
    if(s.active.points.empty()) return false;
    if(s.active_mode=="GRADIENT") {
      bool valid=false;
      if(raw_gradient_guidance_) {
        valid=usableRawGradient(s,t);
        if(valid) {const auto& raw=s.direction.diagnostics["raw_gradient_cue"]["vector_xy"];
          const Eigen::Vector2d gradient(raw[0].asDouble(),raw[1].asDouble());
          valid=gradient.dot(s.active.points.back().head<2>()-s.position.head<2>())>0;}
      } else if(moving_peer_cue_enabled_) {
        valid=usableMovingCue(s,t);
        if(valid) {
          const auto& cue=s.direction.diagnostics["moving_peer_cue"];
          const Eigen::Vector2d delta=s.active.points.back().head<2>()-s.position.head<2>();
          const double angle=cue["angle_rad"].asDouble();
          valid=cue["angle_rad"].isNumeric() && Eigen::Vector2d(std::cos(angle),std::sin(angle)).dot(delta)>0;
        }
      } else {
        const auto guarded=history_.estimate(s.id,rfSource(s.id),t);
        valid=s.direction.identifiable() && guarded.identifiable() && guarded.stationary_segment_id==s.direction.stationary_segment_id;
      }
      if(!valid || !controls_.guidanceAllowed(task_start_>0)) {
        clearSegment(s,"signal_cue_invalidated_local_planner_fallback");
        // Withdraw the last radio-guided waypoint even if no fresh native
        // waypoint is available. A fresh local planner target replaces this in the
        // same tick; a stale local planner waypoint must not leave an obsolete cue commanding motion.
        if((moving_peer_cue_enabled_ || raw_gradient_guidance_) && freshPose(s,t))publish(s,s.position);
        return false;
      }
    }
    if(!freshPose(s,t)||!freshTerrain(s,t)||s.energy || (controls_.observationBudgetActive(mergeComplete()) && task_start_>0 && s.travel-s.task_travel_start>=distance_limit_-.1)) {
      clearSegment(s,"freshness_energy_or_distance_safety");if(freshPose(s,t))publish(s,s.position);return true;}
    if(!s.moving_seen && (s.position.head<2>()-s.segment_start.head<2>()).norm()>=.05){s.moving_seen=true;Json::Value v;v["robot_id"]=s.id;
      v["segment_id"]=Json::UInt64(s.segment_id);v["decision_id"]=Json::UInt64(s.active_decision_id);v["mode"]=s.active_mode;
      v["position"]=pointValue(s.position);v["pose_source_stamp_s"]=s.stamp;emit("actual_segment_motion",v);}
    while(s.next<s.active.points.size() && (s.position.head<2>()-s.active.points[s.next].head<2>()).norm()<=.25) ++s.next;
    if(s.next==s.active.points.size()) {clearSegment(s,"goal_reached");return false;}
    const double remaining=(s.position.head<2>()-s.active.points.back().head<2>()).norm();
    if(remaining<s.best_remaining-.05){s.best_remaining=remaining;s.progress_at=t;}
    std::vector<gp::Point> route{s.position};route.insert(route.end(),s.active.points.begin()+s.next,s.active.points.end());
    const auto rejected=s.terrain->rejection(route);
    if(t-s.issued_at>18 || t-s.progress_at>8 || !rejected.empty()) {
      s.failed_goals.push_back({t,s.active.points.back()});if(s.failed_goals.size()>64)s.failed_goals.erase(s.failed_goals.begin());
      clearSegment(s,!rejected.empty()?rejected:"segment_time_or_no_progress_limit");publish(s,s.position);return true;
    }
    publish(s,s.active.points[s.next]);s.display_mode=s.active_mode;return true;
  }
  void startControlledRoute(double t) {
    if(!controlled_config_.enabled || terminal_ || !controlled_route_.due(t))return;
    auto& s=robots_.at("robot1");const auto& peer=robots_.at("robot2");
    std::string failure;
    if(!freshPose(s,t)||!freshPose(peer,t))failure="anchor_pose_not_fresh";
    else if(!freshTerrain(s,t))failure="anchor_terrain_not_fresh";
    else if(s.energy||peer.energy)failure="anchor_energy_stop";
    else if(!controlledHold("robot2",t))failure="transmitter_not_commanded_to_hold";
    const auto planned=controlled_route_.planned(s.position);
    if(failure.empty())failure=s.terrain->rejection(planned);
    const bool admitted=controlled_route_.latch(t,s.position,failure);
    Json::Value v;v["admitted"]=admitted;v["reason"]=failure;v["anchor"]=pointValue(s.position);
    v["frame_id"]=s.frame;v["origin_epoch"]=Json::UInt64(s.origin.origin_epoch);
    v["pose_source_stamp_s"]=s.stamp;v["terrain_source_stamp_s"]=s.terrain_stamp;
    v["planned_route"]=Json::arrayValue;for(const auto& p:planned)v["planned_route"].append(pointValue(p));
    v["side_m"]=controlled_config_.side_m;v["dwell_s"]=controlled_config_.dwell_s;
    v["nominal_route_length_m"]=4.*controlled_config_.side_m;v["gradient_selected"]=false;v["GT_used"]=false;
    if(!admitted){emit("controlled_route_failed",v);finish("controlled_measurement_route_failed:"+failure);return;}
    clearSegment(s,"controlled_route_anchor_latched");publish(s,s.position);
    emit("controlled_route_started",v);
  }
  void failControlledRoute(const std::string& reason) {
    controlled_route_.fail(reason);Json::Value v;v["reason"]=reason;
    v["completed_legs"]=Json::UInt64(controlled_route_.completedLegs());emit("controlled_route_failed",v);
    finish("controlled_measurement_route_failed:"+reason);
  }
  void controlledRouteTick(Robot& s,double t) {
    if(controlled_route_.failed()){failControlledRoute(controlled_route_.reason());return;}
    if(controlled_route_.driving() && s.active.points.empty()) {
      failControlledRoute("controlled_active_segment_disappeared");return;
    }
    if(!freshPose(s,t)||!freshTerrain(s,t)||!freshPose(robots_.at("robot2"),t)) {
      failControlledRoute("controlled_route_input_freshness_lost");return;
    }
    if(!controlledHold("robot2",t)){failControlledRoute("transmitter_hold_expired");return;}
    controlled_route_.advanceClock(t);
    if(controlled_route_.complete()) {
      Json::Value v;v["completed_legs"]=Json::UInt64(controlled_route_.completedLegs());
      v["anchor"]=pointValue(controlled_route_.anchor());v["position"]=pointValue(s.position);
      v["alignment_success_claimed"]=false;emit("controlled_route_complete",v);
      finish("controlled_measurement_route_completed");return;
    }
    if(controlled_route_.driving())segmentTick(s,t);
    if(controlled_route_.failed()){failControlledRoute(controlled_route_.reason());return;}
    if(controlled_route_.ready()) {
      if(!controlled_route_.cornerAdmissible(s.position)) {
        failControlledRoute("controlled_fixed_corner_exceeds_existing_segment_bound");return;
      }
      gp::Route route;route.id="controlled_square_leg_"+std::to_string(controlled_route_.legIndex()+1);
      route.source_stamp_s=t;route.points={s.position,controlled_route_.target()};
      const auto rejection=s.terrain->rejection(route.points);
      if(!rejection.empty()){failControlledRoute(rejection);return;}
      Json::Value why;why["leg_index"]=Json::UInt64(controlled_route_.legIndex());
      why["reason"]="predeclared_own_local_square_not_signal_guidance";
      why["gradient_selected"]=false;why["GT_used"]=false;
      issue(s,route,"CONTROLLED_MEASUREMENT",why);
      if(s.active.points.empty()||s.active_mode!="CONTROLLED_MEASUREMENT") {failControlledRoute("controlled_route_issue_refused");return;}
      if((s.active.points.back().head<2>()-controlled_route_.target().head<2>()).norm()>1.e-9) {
        failControlledRoute("controlled_fixed_corner_was_clipped");return;
      }
      controlled_route_.issued();
      Json::Value v;v["leg_index"]=Json::UInt64(controlled_route_.legIndex());
      v["goal"]=pointValue(s.active.points.back());v["anchor"]=pointValue(controlled_route_.anchor());
      v["pose_source_stamp_s"]=s.stamp;v["terrain_source_stamp_s"]=s.terrain_stamp;emit("controlled_route_leg_issued",v);
    }
    s.display_mode="CONTROLLED_"+controlled_route_.phase();
    if(!controlled_route_.driving())publish(s,s.position);
  }
  void enterPostMergeLocal(std::uint64_t snapshot_id) {
    // Only the actual-map callbacks invoke this transition: per robot once this robot's own merge state holds the
    // team (ownMergeHoldsTeam), centrally after policy_.observeMap verified approval, origins, transforms and clouds.
    // It only ends the pre-merge guidance: gradient_only_premerge_active goes false and the robot's own local planner
    // (way_point_raw, forwarded unchanged) drives again. No fleet plan is started.
    if(!controls_.gradient_only_premerge || terminal_ || !mergeComplete())return;
    phase_=controls_.explorationPhase(true);
    deferred_requests_.clear();deferred_results_.clear();
    for(auto& item:robots_) {
      auto& s=item.second;clearSegment(s,"verified_joint_map_postmerge_local_planner");
      s.display_mode="POST_MERGE_LOCAL";
      std_msgs::msg::Bool active;active.data=false;send(s.premerge_active_publisher,active);
    }
    Json::Value v;v["snapshot_id"]=Json::UInt64(snapshot_id);
    v["from"]="PRE_MERGE_GRADIENT_ONLY";v["to"]="POST_MERGE_LOCAL";
    v["online_evidence"]=mergeEvidenceName();
    v["GT_correctness_claimed"]=false;v["upstream_safety_preserved"]=true;
    v["fulfilled_observation_budgets_active"]=false;emit("exploration_phase_transition",v);
  }
  void finish(const std::string& reason) {
    if(terminal_)return;
    if(controlled_config_.enabled && controlled_route_.started() && !controlled_route_.complete() && !controlled_route_.failed()) {
      controlled_route_.fail(reason);Json::Value v;v["reason"]=reason;
      v["completed_legs"]=Json::UInt64(controlled_route_.completedLegs());emit("controlled_route_failed",v);
    }
    terminal_=true;terminal_reason_=reason;phase_="DONE";policy_.finish(reason);if(fleet_)fleet_->finish(reason);
    for(auto& item:robots_)clearSegment(item.second,"terminal");
    Json::Value v;v["reason"]=reason;emit("run_completed",v);
  }
  void retireGradient(const std::string& reason) {
    if(skid_gradient_retired_)return;
    // Stop first. The future coordinator must wait for this ACK AND the
    // independent planners' ACKs before granting any new motion owner.
    skid_gradient_retired_=true;
    for(auto& item:robots_) {
      auto& s=item.second;
      std_msgs::msg::Int8 stop;stop.data=2;send(s.final_stop,stop);
      clearSegment(s,"cooperative_gradient_retired");
      history_.invalidateRobot(s.id,"cooperative_gradient_retired");
      s.viewpoint_cue_cache.clear();s.viewpoint_cue=Json::Value();
      if(rssi_viewpoint_cue_enabled_) {
        // Replace the latched usable cue as well as clearing the in-process
        // cache, so a late subscriber cannot recover an old direction.
        Json::Value cue;cue["schema"]="rssi_viewpoint_cue_v1";cue["frame_id"]=s.frame;
        cue["usable"]=false;cue["vector_xy"]=Json::Value();cue["effective_lambda"]=0.;
        cue["stamp_s"]=now();cue["reason"]="cooperative_gradient_retired";
        std_msgs::msg::String message;message.data=encoded(cue);send(s.viewpoint_cue_publisher,message);
      }
      s.direction=rssi::DirectionResult{};s.radio_map_patch=Json::Value();
      s.latest_rf_valid=false;s.latest_rf_safe_absence=false;s.latest_rf_status="GRADIENT_RETIRED";
      s.local_valid=false;s.local_waypoint=geometry_msgs::msg::PointStamped();s.paths.clear();
      s.active=gp::Route();s.next=0;s.display_mode="COOPERATIVE_HOLD";
      std_msgs::msg::Bool active;active.data=false;send(s.premerge_active_publisher,active);
      visualization_msgs::msg::MarkerArray markers;visualization_msgs::msg::Marker clear;
      clear.action=visualization_msgs::msg::Marker::DELETEALL;markers.markers.push_back(clear);send(s.markers,markers);
    }
    radio_map_receivers_seen_.clear();
    std_msgs::msg::Bool ack;ack.data=true;send(gradient_retired_ack_,ack);
    Json::Value v;v["reason"]=reason;v["motion"]="stop_pending_cooperative_owner";
    emit("cooperative_gradient_retired",v);
  }
  void draw(Robot& s,double t) {
    visualization_msgs::msg::MarkerArray array;
    visualization_msgs::msg::Marker clear;clear.action=visualization_msgs::msg::Marker::DELETEALL;
    array.markers.push_back(clear);
    // Display the exact final cue consumed by the local planner in the same own-map frame.
    // A vector in map coordinates must NOT be rotated by body yaw a second time.
    if(independent_rssi_ && freshPose(s,t) && s.direction.diagnostics["grid_display_usable"].asBool()) {
      const rssi::GridConfig grid;
      visualization_msgs::msg::Marker cells;
      cells.header.frame_id=s.frame;cells.header.stamp=stampFromSec(t);cells.pose.orientation.w=1.;
      cells.ns="native_rssi_grid_dbm";cells.type=cells.CUBE_LIST;cells.action=cells.ADD;
      cells.scale.x=cells.scale.y=grid.cell_m;cells.scale.z=.05;cells.color.a=.8;
      for(const auto& cell:s.direction.diagnostics["grid_cells"]) {
        if(cell["support"].asDouble()<grid.minimum_support)continue;
        geometry_msgs::msg::Point p;p.x=cell["center_xy"][0].asDouble();p.y=cell["center_xy"][1].asDouble();p.z=s.position.z()-.15;
        const double level=std::clamp((cell["rssi_dbm"].asDouble()+80.)/50.,0.,1.);
        std_msgs::msg::ColorRGBA color;color.r=level;color.g=.3;color.b=1.-level;color.a=.8;
        cells.points.push_back(p);cells.colors.push_back(color);
      }
      if(!cells.points.empty())array.markers.push_back(std::move(cells));
    }
    const auto& cue=s.viewpoint_cue;
    const auto& vector=cue["vector_xy"];
    const double age=t-cue["source_stamp_s"].asDouble();
    const bool usable=freshPose(s,t) && cue["usable"].asBool() &&
      cue["frame_id"].asString()==s.frame &&
      cue["origin_epoch"].asUInt64()==s.origin.origin_epoch &&
      age>=0 && age<cue["validity_s"].asDouble() &&
      vector.isArray() && vector.size()==2 && vector[0].isNumeric() && vector[1].isNumeric();
    if(usable) {
      const double gx=vector[0].asDouble(),gy=vector[1].asDouble(),norm=std::hypot(gx,gy);
      if(std::isfinite(norm)&&norm>1.e-12) {
        visualization_msgs::msg::Marker arrow;
        arrow.header.frame_id=s.frame;arrow.header.stamp=stampFromSec(t);
        arrow.ns="rssi_gradient";arrow.id=7;arrow.type=arrow.ARROW;arrow.action=arrow.ADD;
        arrow.pose.orientation.w=1;arrow.scale.x=.10;arrow.scale.y=.25;arrow.scale.z=.25;
        arrow.color.r=1;arrow.color.g=.65;arrow.color.b=.05;arrow.color.a=1;
        arrow.lifetime=rclcpp::Duration::from_seconds(.6);
        geometry_msgs::msg::Point p;p.x=s.position.x();p.y=s.position.y();p.z=s.position.z()+.5;
        arrow.points.push_back(p);p.x+=2*gx/norm;p.y+=2*gy/norm;arrow.points.push_back(p);
        array.markers.push_back(arrow);
      }
    }
    // DELETEALL also removes old grids, history traces, fans and stale arrows.
    send(s.markers,array);
  }
  void publishCooperativeStop(Robot& s,double t) {
    const bool base_fresh=s.base_stop_receipt>=0 && t>=s.base_stop_receipt && t-s.base_stop_receipt<=2.;
    const bool drive=s.cooperative_motion_authorized && s.cooperative_authorization_receipt>=0 &&
      t>=s.cooperative_authorization_receipt && t-s.cooperative_authorization_receipt<=0.8;
    const bool observe=s.cooperative_observation_enabled && s.cooperative_observation_authorized &&
      s.cooperative_observation_receipt>=0 && t>=s.cooperative_observation_receipt &&
      t-s.cooperative_observation_receipt<=0.5;
    // Observation permits yaw only. Stale observations, stale pose, terminal
    // state, and every upstream stop still fail closed.
    const int own_stop=terminal_ || !freshPose(s,t) ? 2 : observe ? 1 : drive ? 0 : 2;
    std_msgs::msg::Int8 stop;stop.data=std::max(base_fresh?s.base_stop:2,own_stop);send(s.final_stop,stop);
  }
  void tick() {
    const double t=now();if(t<=0)return;
    if(last_tick_>t)finish("simulation_clock_reversed");
    last_tick_=t;
    if(independent_rssi_) {
      const bool slow=t-last_slow_>=1.;
      if(slow)last_slow_=t;
      for(auto& item:robots_) {
        auto& s=item.second;
        if(slow)updateDirection(s,t,"periodic_freshness",true);
        const bool fresh=freshPose(s,t);
        if(!s.ready_at && fresh && s.latest_rf_valid)s.ready_at=t;
        if(s.origin_valid && s.outcome.empty()) {
          if(t-s.origin.origin_source_stamp_s>=task_limit_)endIndependent(s,"time_limit",t);
          else if(s.travel>=distance_limit_)endIndependent(s,"distance_limit",t);
        }
        const bool drive=!terminal_ && !s.source_failed && s.outcome.empty() && fresh && s.ready_at &&
                         t>=*s.ready_at+controls_.startup_hold_s;
        std_msgs::msg::Bool start;start.data=drive;send(s.start,start);
        const bool base_fresh=s.base_stop_receipt>=0. && t>=s.base_stop_receipt && t-s.base_stop_receipt<=2.;
        std_msgs::msg::Int8 stop;stop.data=drive && base_fresh?s.base_stop:2;send(s.final_stop,stop);
        draw(s,t);
      }
      return;
    }
    if(skid_gradient_retired_) {
      if(controls_.observationBudgetActive(mergeComplete()) && task_start_>0 && !terminal_ && t-task_start_>task_limit_)
        finish("active_observation_task_budget");
      for(auto& item:robots_) {
        auto& s=item.second;
        if(s.energy && !terminal_)finish("energy_return_preempted");
        publishCooperativeStop(s,t);
      }
      if(t-last_slow_>=1.) {
        last_slow_=t;
        Json::Value v;v["phase"]="COOPERATIVE_HOLD";v["terminal"]=terminal_;
        v["reason"]=terminal_reason_;v["sim_s"]=t;v["gradient_retired"]=true;
        v["verified_joint_map"]=mergedMapVerified();v["gradient_only_premerge_active"]=false;
        std_msgs::msg::String message;message.data=encoded(v);send(status_,message);
      }
      return;
    }
    if(!startup_ready_at_ && rfSourceReady() && std::all_of(robots_.begin(),robots_.end(),
        [&](const auto& item){return freshPose(item.second,t);})) {
      startup_ready_at_=t;Json::Value v;v["both_local_poses_ready_s"]=t;
      v["hold_duration_s"]=controls_.startup_hold_s;v["release_not_before_s"]=t+controls_.startup_hold_s;
      v["GT_used"]=false;emit("startup_local_pose_readiness",v);
    }
    const bool slow=t-last_slow_>=1.;
    retryDeferred(t);
    if(slow) {
      last_slow_=t;
      for(auto& item:robots_) {auto& s=item.second;
        // RF and each own-odometry callback already recompute the moving cue.
        // This timer adds freshness validation, not a fabricated RF observation.
        updateDirection(s,t,"periodic_freshness",true);
        std_msgs::msg::Bool start;start.data=!controlledHold(s.id,t);send(s.start,start);}
    }
    const bool observation_budget_active=controls_.observationBudgetActive(mergeComplete());
    if(observation_budget_active && task_start_>0 && !terminal_ && t-task_start_>task_limit_)finish("active_observation_task_budget");
    if(!terminal_ && !map_wait_timeout_reported_ && controls_.mapWaitDeadlineReached(t,approval_at_,joint_map_seen_)) {
      map_wait_timeout_reported_=true;
      emit("registration_approved_map_unconfirmed");
    }
    for(auto& item:robots_)if(item.second.energy && !terminal_)finish("energy_return_preempted");
    startControlledRoute(t);
    if(!terminal_ && controlled_config_.enabled && controlled_route_.failed())failControlledRoute(controlled_route_.reason());
    std::vector<am::PathCandidate> all;
    std::map<std::string,gp::Route> routes;
    const auto initial_decision=fleet_?fleet_->decide(t,ownStates(t)):policy_.decide(t,ownStates(t),{});
    const auto& native_evidence=policy_.evidence();
    const bool observe=(native_evidence.valid && native_evidence.common_observation &&
      t>=native_evidence.source_stamp_s && t-native_evidence.source_stamp_s<=3.) || initial_decision.mode=="WAIT_RESULT" ||
      initial_decision.mode=="WAIT_RELATION" || initial_decision.mode=="WAIT_MAP";
    if(observe && task_start_==0 && !terminal_ &&
        !(controls_.gradient_only_premerge && mergeComplete())) {task_start_=t;for(auto& item:robots_) {
      item.second.task_travel_start=item.second.travel;
      if(!ExperimentControls::registrationWait(initial_decision.mode))
        clearSegment(item.second,"common_observation_transition");}
      Json::Value v;v["reason"]=initial_decision.reason;v["native_session"]=policy_.evidence().session_key;emit("common_observation_entered",v);}
    if(slow && observe && controls_.observationOverrideAllowed() && !terminal_) for(auto& item:robots_) {
      auto& s=item.second;if(!s.active.points.empty())continue;
      for(double maximum : {2.5,1.})for(auto candidate:candidates(s,t,maximum)) {
        candidate.id+=(maximum==1.?"_short":"_ordinary");am::PathCandidate c;c.robot_id=s.id;c.id=candidate.id;c.frame_id=s.frame;
        c.origin_epoch=s.origin.origin_epoch;c.origin_stamp_s=s.origin.origin_source_stamp_s;c.length_m=candidate.length_m;c.feasible=true;
        for(const auto& p:candidate.points)c.points.push_back({p.x(),p.y()});
        all.push_back(c);routes[s.id+":"+c.id]=candidate;
      }
    }
    auto decision=fleet_?fleet_->decide(t,ownStates(t)):policy_.decide(t,ownStates(t),all);
    const auto native_policy_mode=decision.mode;
    decision.mode=controls_.motionMode(decision.mode);
    if(!controls_.observationOverrideAllowed()) {decision.candidate_id.clear();decision.robot_id.clear();}
    const bool pending_request=!deferred_requests_.empty();
    phase_=terminal_?"DONE":decision.mode;
    if(!terminal_ && controls_.gradient_only_premerge)phase_=explorationPhase();
    if(!terminal_ && controlled_config_.enabled && controlled_route_.started())phase_="CONTROLLED_"+controlled_route_.phase();
    if(slow && !terminal_) {Json::Value v;v["mode"]=decision.mode;v["robot_id"]=decision.robot_id;v["reason"]=decision.reason;
      v["native_policy_mode"]=native_policy_mode;v["request_identity_pending"]=pending_request;
      if(controls_.gradient_only_premerge) {
        v["exploration_phase"]=phase_;v["gradient_only_premerge_active"]=controls_.gradientOnlyActive(mergeComplete());}
      v["missing_information"]=decision.missing_information;v["expected_observation_change"]=decision.expected_observation_change;emit("policy_decision",v);}
    if(!terminal_ && !decision.candidate_id.empty() && routes.count(decision.robot_id+":"+decision.candidate_id)) {
      Json::Value why;why["reason"]=decision.reason;why["missing_information"]=decision.missing_information;
      why["expected_observation_change"]=decision.expected_observation_change;why["success_probability"]=Json::Value();
      issue(robots_.at(decision.robot_id),routes.at(decision.robot_id+":"+decision.candidate_id),decision.mode,why);
    }
    for(auto& item:robots_) {
      auto& s=item.second;
      const bool distance_stop=observation_budget_active && task_start_>0 && s.travel-s.task_travel_start>=distance_limit_-.1;
      const bool controlled_hold=controlledHold(s.id,t);
      if(terminal_) {publishHold(s,t);s.display_mode="DONE";}
      else if(controlled_hold) {clearSegment(s,"controlled_stationary_measurement_hold");
        publishHold(s,t);
        s.display_mode="CONTROLLED_HOLD";}
      else if(distance_stop) {clearSegment(s,"task_distance_budget");
        publishHold(s,t);
        s.display_mode="DISTANCE_BUDGET_STOP";}
      else if(controlled_config_.enabled && controlled_route_.started() && s.id=="robot1") {
        controlledRouteTick(s,t);
      }
      else if(segmentTick(s,t)) {}
      else if(decision.mode=="LOCAL_PLANNER") {
        s.display_mode=controls_.gradient_only_premerge?phase_:"LOCAL_PLANNER";
        if(slow && raw_gradient_guidance_ && !controls_.gradient_only_premerge && freshPose(s,t)) {
          // Baseline computes/logs the same raw ranking; only the application
          // flag controls issuance. No Wald/rank/mixed-cue weight is consulted.
          scoreRawGuidance(s,t);
        } else if(slow && moving_peer_cue_enabled_ && controls_.guidanceAllowed(task_start_>0) && freshPose(s,t)) {
          const bool local_fresh=s.local_valid && stampSec(s.local_waypoint.header.stamp)>=s.origin.origin_source_stamp_s &&
            t>=stampSec(s.local_waypoint.header.stamp) && t-stampSec(s.local_waypoint.header.stamp)<=2.;
          const bool usable=local_fresh && usableMovingCue(s,t);
          const auto& cue=s.direction.diagnostics["moving_peer_cue"];
          std::vector<double> probabilities;for(const auto& p:cue["angle_probability"])probabilities.push_back(p.asDouble());
          const gp::Point native(s.local_waypoint.point.x,s.local_waypoint.point.y,s.local_waypoint.point.z);
          const auto choice=gp::chooseLocalCue(usable?candidates(s,t,2.5):std::vector<gp::Route>{},
              native.head<2>()-s.position.head<2>(),s.direction.angle_centers_rad,probabilities,
              usable?cue["weight"].asDouble():0.);
          Json::Value why;why["decision_id"]=Json::UInt64(++decision_sequence_);
          why["estimate_id"]=Json::UInt64(s.estimate_id);why["robot_id"]=s.id;
          why["reason"]=choice.reason;why["cue_usable"]=usable;why["cue_weight"]=choice.cue_weight;
          why["changed_selection"]=choice.changed_selection;
          why["baseline_candidate_id"]=choice.baseline_candidate_id;why["selected_candidate_id"]=choice.selected_candidate_id;
          why["baseline_is_local_planner_continuity_proxy_not_internal_gain"]=true;
          why["native_local_planner_waypoint"]=pointValue(native);why["native_local_planner_source_s"]=stampSec(s.local_waypoint.header.stamp);
          why["own_frame"]=s.frame;why["origin_epoch"]=Json::UInt64(s.origin.origin_epoch);
          why["gradient_estimator"]=controls_.gradient_estimator;why["direction_kind"]=s.direction.direction_kind;
          why["direction_status"]=s.direction.status;why["direction_source_stamp_s"]=s.direction.source_stamp_s?Json::Value(*s.direction.source_stamp_s):Json::Value();
          why["moving_peer_cue"]=cue;why["used_rf_ids"]=Json::arrayValue;
          for(const auto& id:s.direction.used_rf_ids)why["used_rf_ids"].append(id);
          why["candidate_scores"]=Json::arrayValue;
          bool positive_selection=false;
          for(const auto& c:choice.scores) {Json::Value v;v["candidate_id"]=c.id;
            v["local_planner_continuity_score"]=c.local_continuity_score;v["directional_alignment"]=c.directional_alignment;
            v["cue_contribution"]=c.cue_contribution;v["combined_score"]=c.combined_score;why["candidate_scores"].append(v);
            if(c.id==choice.selected_candidate_id && c.directional_alignment>0)positive_selection=true;}
          why["selected_positive_signal_alignment"]=positive_selection;
          emit("guidance_candidate_scored",why);
          // A ranking change toward a less-negative cue is diagnostic only.
          // Do not repeatedly issue a route segmentTick would immediately revoke.
          if(choice.changed_selection && positive_selection)issue(s,choice.route,"GRADIENT",why);
        } else if(slow && !moving_peer_cue_enabled_ && controls_.guidanceAllowed(task_start_>0) && s.direction.identifiable() && freshPose(s,t)) {
      const auto choice=gp::chooseGuidance(candidates(s,t,2.5),s.direction.angle_centers_rad,s.direction.angle_probability,true);
          if(choice.guided) {Json::Value why;why["reason"]=choice.reason;why["score"]=choice.score;why["directional_alignment"]=choice.directional_alignment;
            why["gradient_estimator"]=controls_.gradient_estimator;why["grid_sum_xy"]=s.direction.diagnostics["grid_sum_xy"];
            why["direction_source_stamp_s"]=s.direction.source_stamp_s?Json::Value(*s.direction.source_stamp_s):Json::Value();
            why["used_rf_ids"]=Json::arrayValue;for(const auto& id:s.direction.used_rf_ids)why["used_rf_ids"].append(id);issue(s,choice.route,"GRADIENT",why);}
        }
        if(s.active.points.empty() && freshPose(s,t) && s.local_valid && stampSec(s.local_waypoint.header.stamp)>=s.origin.origin_source_stamp_s && t>=stampSec(s.local_waypoint.header.stamp) && t-stampSec(s.local_waypoint.header.stamp)<=2.) {
          send(s.nominal,s.local_waypoint);if(slow){Json::Value v;v["robot_id"]=s.id;v["source_stamp_s"]=stampSec(s.local_waypoint.header.stamp);
            v["waypoint"]=pointValue(gp::Point(s.local_waypoint.point.x,s.local_waypoint.point.y,s.local_waypoint.point.z));v["direction_status"]=s.direction.status;emit("local_planner_waypoint_forwarded",v);}
        }
      } else {s.display_mode=decision.mode;publishHold(s,t);}
      // Preserve ALL upstream battery/operator/other stop contributions.
      // The base arbiter sends an unchanged level every 1 s; 2 s permits one
      // publication interval but fails closed if that safety producer dies.
      const bool base_fresh=s.base_stop_receipt>=0 && t>=s.base_stop_receipt && t-s.base_stop_receipt<=2.;
      const bool controlled_route_stop=controlled_config_.enabled && controlled_route_.started() && s.id=="robot1" &&
        !controlled_route_.driving();
      const bool own_stop=terminal_ || controlled_hold || controlled_route_stop || distance_stop || !freshPose(s,t) ||
        (s.active.points.empty() && decision.mode!="LOCAL_PLANNER");
      std_msgs::msg::Int8 stop;stop.data=std::max(base_fresh?s.base_stop:2,own_stop?2:0);send(s.final_stop,stop);
      draw(s,t);  // Keep the final arrow attached to the robot at the 5 Hz control cadence.
    }
    if(slow) {
      Json::Value v;v["phase"]=phase_;v["terminal"]=terminal_;v["reason"]=terminal_reason_;v["sim_s"]=t;
      sourceFields(v);
      v["run_until_merged"]=controls_.run_until_merged;
      v["controller_diagnostic_file_suspended"]=controller_log_suspended_;
      v["motion_policy_mode"]=decision.mode;v["native_policy_mode"]=native_policy_mode;
      v["request_identity_pending"]=pending_request;
      v["map_wait_timeout_reported"]=map_wait_timeout_reported_;
      if(controls_.gradient_only_premerge) {v["gradient_only_premerge_active"]=controls_.gradientOnlyActive(mergeComplete());
        v["verified_joint_map"]=mergedMapVerified();
        v["awaiting_cooperative_plan"]=skid_wait_for_cooperative_plan_ && mergedMapVerified();
        v["observation_budget_active"]=observation_budget_active;}
      v["requests"]=Json::UInt64(fleet_?fleet_->requestCount():policy_.requestCount());
      v["rejections"]=Json::UInt64(fleet_?fleet_->rejectionCount():policy_.rejectionCount());
      v["acceptances"]=Json::UInt64(fleet_?fleet_->acceptanceCount():policy_.acceptanceCount());
      if(controlled_config_.enabled){v["controlled_route_phase"]=controlled_route_.phase();
        v["controlled_completed_legs"]=Json::UInt64(controlled_route_.completedLegs());v["controlled_route_reason"]=controlled_route_.reason();}
      v["task_start_s"]=task_start_;for(const auto& item:robots_){const auto& s=item.second;v["robots"][s.id]["travel_m"]=s.travel;
        v["robots"][s.id]["task_travel_m"]=task_start_>0?s.travel-s.task_travel_start:0.;v["robots"][s.id]["mode"]=s.display_mode;
        v["robots"][s.id]["position"]=pointValue(s.position);v["robots"][s.id]["gradient_status"]=s.direction.status;}
      std_msgs::msg::String m;m.data=encoded(v);send(status_,m);
      const auto file=std::filesystem::path(log_dir_)/(per_robot_id_.empty()?"cpp_controller_status.json":
                                                         "cpp_controller_status_"+per_robot_id_+".json");std::ofstream out(file.string()+".tmp");out<<m.data<<'\n';out.close();
      if(out) {
        if(controls_.run_until_merged) {
          std::error_code error;std::filesystem::rename(file.string()+".tmp",file,error);
          if(error)RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),30000,"Compact controller status file unavailable; live ROS status and motion continue");
        } else std::filesystem::rename(file.string()+".tmp",file);
      }
    }
  }
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr events_,status_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr registration_locked_;std::map<std::string,Robot> robots_;std::set<std::string> acks_;
  rssi::DirectedRssiHistory history_;am::ActiveMergePolicy policy_;am::DescriptorCache descriptors_;std::size_t descriptor_cache_per_robot_=4096;
  std::vector<std::string> robot_ids_{"robot1","robot2"};
  std::string per_robot_id_,last_own_merge_reason_;bool own_merge_complete_{false};std::set<std::string> team_;
  std::unique_ptr<am::FleetMergeEvidence> fleet_;
  rssi::GradientConfig gradient_config_;
  bool moving_peer_cue_enabled_{false};
  bool official_commerge_enabled_{false};
  bool skid_wait_for_cooperative_plan_{false};
  bool skid_gradient_retire_on_start_{false};
  bool skid_gradient_retired_{false};
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr gradient_retired_ack_;
  bool rf_source_contract_failed_{false};
  std::set<std::string> rf_source_receivers_seen_;
  bool cue_requires_identifiable_{false};
  bool raw_gradient_guidance_{false};double raw_gradient_score_weight_{2.};
  bool independent_rssi_{false}, independent_q_spatial_support_{false};
  bool anchor_estimate_enabled_{false};
  double anchor_estimate_exponent_{2.}, anchor_estimate_max_dbm_{-46.}, anchor_estimate_min_baseline_m_{20.};
  int anchor_estimate_min_samples_{30};
  bool rssi_cue_mix_premerge_{false};
  double touch_dbm_{-34.};
  bool touch_stage_enabled_{true};
  bool rssi_viewpoint_cue_enabled_{false}, rssi_viewpoint_guidance_enabled_{false};
  std::string gradient_input_{"rssi_history"},prior_radio_map_id_;
  std::set<std::string> radio_map_receivers_seen_;
  std::uint64_t estimate_sequence_{0}, decision_sequence_{0}, segment_sequence_{0};
  ExperimentControls controls_;
  ControlledRouteConfig controlled_config_;
  ControlledMeasurementRoute controlled_route_;
  std::optional<double> startup_ready_at_;
  bool controlledHold(const std::string& id,double t) const {
    return (fixedAnchor() && !rfSourceReady()) || controls_.hold(id,t,startup_ready_at_);
  }
  bool joint_map_seen_{false};
  std::uint64_t last_verified_cooperative_snapshot_{0};
  bool map_wait_timeout_reported_{false};
  Json::Value last_native_;
  std::map<std::uint64_t,CommergeScanRequest> deferred_requests_;
  std::map<std::uint64_t,CommergeRegistrationResult> deferred_results_;
  std::set<std::uint64_t> admitted_requests_,admitted_results_;
  std::ofstream log_;std::string log_dir_,run_id_,phase_{"LOCAL_PLANNER"},terminal_reason_;
  bool controller_log_size_stop_enabled_{true};
  bool controller_log_suspended_{false};
  bool terminal_{false};double last_tick_{0},last_slow_{-1},task_start_{0},approval_at_{0},task_limit_{180},distance_limit_{16};
};
}
int main(int argc,char** argv) {
  rclcpp::init(argc,argv);
  int code=0;
  try {rclcpp::spin(std::make_shared<skid_rendezvous::GradientExplorationNode>());}  // ROS 1: ros::spin()
  catch(const std::exception& e){RCLCPP_FATAL(rclcpp::get_logger("rssi_gradient_exploration"),"%s",e.what());code=1;}
  rclcpp::shutdown();
  return code;
}
