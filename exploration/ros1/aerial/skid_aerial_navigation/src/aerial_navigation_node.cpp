#include <skid_aerial_navigation/observed_map.h>
#include <skid_aerial_navigation/ground_following.h>
#include <skid_aerial_navigation/agl_recovery.h>
#include <skid_aerial_navigation/rim_escape.h>
#include <skid_aerial_navigation/stuck_watch.h>
#include <skid_aerial_navigation/height_watch.h>
#include <skid_aerial_navigation/direct_edge_batch.h>
#include <skid_aerial_navigation/cruise_profile.h>
#include <optional>
#include <skid_aerial_navigation/mid360_mount.h>
#include <skid_aerial_navigation/pending_scans.h>
#include <skid_aerial_navigation/derivative_estimator.h>
#include <skid_aerial_navigation/QueryState.h>
#include <skid_aerial_navigation/QueryPaths.h>
#include <skid_aerial_navigation/AerialStatus.h>
#include <skid_aerial_navigation/PlanningScanOrigin.h>
#include <skid_msgs/RevisionedCloud.h>
#include <path_searching/astar2.h>
#include <poly_traj/polynomial_traj.h>
#include <ros/ros.h>
#include <ros/callback_queue.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <std_msgs/Header.h>
#include <std_msgs/Int8.h>
#include <std_msgs/Bool.h>
#include <std_msgs/String.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <trajectory_msgs/MultiDOFJointTrajectory.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <Eigen/Geometry>
#include <deque>
#include <mutex>
#include <sstream>
#include <iomanip>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <array>
#include <atomic>
#include <map>
#include <algorithm>

namespace skid_aerial {
using skid_aerial_navigation::QueryState;
using skid_aerial_navigation::QueryPaths;
using skid_aerial_navigation::AerialStatus;
Vec vec(const geometry_msgs::Point& p){return Vec(p.x,p.y,p.z);}
Vec vec(const geometry_msgs::Vector3& p){return Vec(p.x,p.y,p.z);}
geometry_msgs::Point point(const Vec& p){geometry_msgs::Point m;m.x=p.x();m.y=p.y();m.z=p.z();return m;}
geometry_msgs::Vector3 vector(const Vec& p){geometry_msgs::Vector3 m;m.x=p.x();m.y=p.y();m.z=p.z();return m;}
Eigen::Quaterniond quat(const geometry_msgs::Quaternion&q){return Eigen::Quaterniond(q.w,q.x,q.y,q.z).normalized();}
geometry_msgs::Quaternion quaternion(double yaw){geometry_msgs::Quaternion q;q.w=std::cos(yaw/2);q.z=std::sin(yaw/2);return q;}
double yawOf(const Eigen::Quaterniond&q){auto r=q.toRotationMatrix();return std::atan2(r(1,0),r(0,0));}
double wrap(double a){return std::atan2(std::sin(a),std::cos(a));}

class AerialNavigation {
  struct Pose {ros::Time stamp;Vec sensor;Eigen::Quaterniond q;};
  struct Pending {sensor_msgs::PointCloud2ConstPtr cloud;int sensor;};
  struct Flight {
    fast_planner::PolynomialTraj trajectory;
    std::optional<GroundFollowingProfile> surface;
    ros::Time start;
    double duration=0,yaw_start=0,yaw_delta=0;
    PathHeights heights;              // what it was planned with
    Vec hold=Vec::Zero(),body=Vec::Zero(),velocity=Vec::Zero(),acceleration=Vec::Zero(),goal=Vec::Zero(),requested_goal=Vec::Zero();
    double yaw=0,measured_yaw=0;
    bool active=false,have_body=false,external_hold=true,dynamics_ready=false,agl_recovery=false;
    bool below_band=false;            // this AGL recovery is a below-band climb (SKID_AERIAL_BELOW_BAND_CLIMB)
    bool descend=false;               // this AGL recovery leads down, from above the range (SKID_DRONE_NEARBY_GROUND)
    double recovery_deficit=-1.;      // its permitted minimum-AGL deficit (<= 0: min_agl_recovery_maximum_deficit)
    double rim_depth=-1.;             // > 0: this recovery is a rim escape (SKID_AERIAL_RIM_ESCAPE)
    std::string state="WAIT_ORIGIN",reason="no_origin";
    uint64_t goal_id=0,control_epoch=0;
    ros::Time arrival,last_scan;
    double yaw_rate0=0,yaw_acc0=0;   // heading rate and acceleration at the start (a trajectory taken over in flight)
  } flight_;
  // flight_mode continuous: the trajectory that takes over from the flown one at `time` (a time on the flown
  // trajectory, retarget_lead ahead of the moment the new goal came). Guarded by flight_mutex_.
  struct Handover {
    bool valid=false;
    fast_planner::PolynomialTraj trajectory;
    std::optional<GroundFollowingProfile> surface;
    ros::Time time;
    double duration=0,yaw_start=0,yaw_delta=0,yaw_rate0=0,yaw_acc0=0;
    PathHeights heights;
    Vec goal=Vec::Zero();
    uint64_t goal_id=0,control_epoch=0;   // the flight it continues
  } handover_;
  bool continuous_=false;
  double retarget_lead_=1.;
  Vec refused_target_=Vec::Constant(std::numeric_limits<double>::quiet_NaN());   // guarded by goal_mutex_
  ros::Time refused_stamp_;
  ros::CallbackQueue command_queue_,input_queue_,mapping_queue_,query_queue_;
  ros::NodeHandle nh_,pnh_,command_nh_,input_nh_,mapping_nh_,query_pnh_;
  std::unique_ptr<ros::AsyncSpinner> command_spinner_,input_spinner_,mapping_spinner_,query_spinner_;
  std::string frame_;
  MapConfig config_;
  std::unique_ptr<ObservedMap> map_;
  fast_planner::EDTEnvironment::Ptr env_;
  fast_planner::Astar astar_;
  struct CachedPath {bool valid=false;std::vector<Vec> points;std::string reason;};
  using PathKey=std::array<double,8>;
  struct Snapshot {
    uint64_t id=0;ros::Time stamp;ros::WallTime created;
    std_msgs::Header origin;
    std::string shared_terrain_revision;
    std::shared_ptr<const ObservedMap> map;
    std::map<PathKey,CachedPath> paths;
    std::mutex paths_mutex;
  };
  std::deque<std::shared_ptr<Snapshot>> snapshots_;
  uint64_t next_snapshot_id_=0;
  std::mutex snapshot_mutex_,goal_mutex_;
  struct QueryWorkspace {
    std::mutex mutex;
    fast_planner::EDTEnvironment::Ptr env;
    fast_planner::Astar astar;
  } short_query_,bulk_query_;
  std::mutex map_mutex_,flight_mutex_,pose_mutex_,pending_mutex_,event_mutex_,status_mutex_;
  std::atomic<uint64_t> revision_{0};
  std::deque<Pose> history_;
  std::array<PendingScans<sensor_msgs::PointCloud2ConstPtr>,2> pending_;
  std_msgs::Header pose_origin_;
  bool pose_origin_valid_=false;
  std_msgs::Header origin_;
  ros::Time map_stamp_,last_mid_scan_,previous_odom_;
  std::array<ros::Time,2> scan_stamps_;
  std::array<uint64_t,2> scan_counts_{};
  Vec previous_body_=Vec::Zero();
  DerivativeEstimator derivatives_;
  bool origin_valid_=false;
  bool use_upper_lidar_=true;
  bool use_gt_odometry_twist_=false;
  bool local_timing_=false;   // SKID_DRONE_LOCAL_TIMING: cruise_profile.h MakeLocalTrajectory
  bool agl_recovery_enabled_=false;
  std::atomic<bool> agl_recovery_rf_hold_{true};
  double agl_recovery_maximum_deficit_=.10,agl_recovery_clearance_=.25;
  // SKID_AERIAL_BELOW_BAND_CLIMB (default off): a goal refused because the body rests below the height band
  // starts the vertical minimum-AGL recovery by itself, with its own permitted deficit, at most once per period.
  bool below_band_climb_=false;
  double below_band_max_deficit_=.6,below_band_period_=3.;
  ros::Time below_band_attempt_;                 // guarded by goal_mutex_
  // SKID_AERIAL_RIM_ESCAPE (rim_escape.h)
  bool rim_escape_=false;
  double rim_max_depth_=.15,rim_max_length_=.8,rim_beyond_=.10,rim_period_=1.;
  ros::Time rim_attempt_;                        // guarded by goal_mutex_
  // SKID_AERIAL_ESCAPE_BY_TIME (stuck_watch.h, default off): the escape is also asked for by time, and a drone that finds no
  // way out for 10 s says that it is stuck (aerial/stuck, latched; events stuck and stuck_end).
  // Not before the first goal has been flown: at the start the ground, or space not seen yet, lies in the body volume.
  bool escape_by_time_=false;std::atomic<bool> goal_flown_{false};
  StuckWatch stuck_watch_;std::mutex stuck_mutex_;   // taken last, never around another lock
  ros::Timer stuck_timer_;ros::Publisher stuck_pub_;
  std::atomic<bool> rf_hold_seen_{false};        // an rf_arrival_hold message has come
  // SKID_AERIAL_INFLIGHT_HEIGHT (default off): the recheck of a flown trajectory against each new scan also
  // applies the height band (as before: observed swept-body occupancy only). A flight stopped by it may rest
  // below the band, where every start is refused: until the deadline the below-band climb is tried from there.
  bool inflight_height_=false;
  double inflight_escape_window_=10.;
  std::atomic<bool> escape_pending_{false};
  std::atomic<double> escape_deadline_{0.};
  ros::Timer escape_timer_;
  // SKID_DRONE_NEARBY_GROUND (config_.nearby_ground, default off): the way back into the height range is asked for by time
  // (height_watch.h), not before the first goal has come: until then the drone may still be taking off.
  HeightWatch height_watch_;                     // guarded by goal_mutex_
  ros::Timer height_timer_;
  std::atomic<bool> goal_seen_{false};
  static constexpr double kAnyExcess=1e3;        // a descent has no greatest length: it ends inside the range, over space observed free
  uint64_t scans_=0;
  double sensor_body_z_=.20,max_speed_=.6,max_acc_=.5,max_yaw_rate_=.6,max_yaw_acc_=.6;
  double arrival_distance_=.2,arrival_speed_=.12,map_timeout_=1.5;
  double planning_clearance_margin_=0.;
  double snapshot_max_lag_=1.,snapshot_period_=.5;
  std::mutex build_mutex_;
  ros::CallbackQueue snapshot_queue_;ros::NodeHandle snapshot_nh_;ros::Timer snapshot_timer_;
  std::unique_ptr<ros::AsyncSpinner> snapshot_spinner_;
  ros::Subscriber origin_sub_,odom_sub_,scan_sub_,top_scan_sub_,goal_sub_,waypoint_sub_,hold_sub_,shared_terrain_sub_,recovery_audit_sub_,recovery_rf_hold_sub_;
  std::string shared_terrain_revision_;
  ros::Publisher planning_scan_pub_,planning_scan_origin_pub_;
  ros::Publisher body_pub_,setpoint_pub_,status_pub_,event_pub_,path_pub_,trajectory_pub_,occupied_pub_,free_pub_,ground_pub_,frontier_pub_;
  ros::ServiceServer state_srv_,path_srv_;
  ros::Timer command_timer_,status_timer_,mapping_timer_;
  std::ofstream event_log_;
  ros::Publisher diagnostic_pub_;
 public:
  AerialNavigation():nh_(),pnh_("~"),query_pnh_("~") {
    pnh_.param<std::string>("map_frame",frame_,"robot3/map");
    std::string log_path;pnh_.param<std::string>("log_path",log_path,"");if(!log_path.empty())event_log_.open(log_path,std::ios::app);
    pnh_.param("resolution",config_.resolution,.20);pnh_.param("max_ray_length",config_.max_ray_length,16.);
    pnh_.param("local_map_radius",config_.local_radius,24.);pnh_.param("body_radius",config_.body_radius,.55);
    pnh_.param("body_half_height",config_.body_half_height,.27);pnh_.param("min_agl",config_.min_agl,1.);
    pnh_.param("nominal_agl",config_.nominal_agl,2.);pnh_.param("max_agl",config_.max_agl,3.);
    pnh_.param("ground_resolution",config_.ground_resolution,.6);pnh_.param("ground_fit_radius",config_.ground_fit_radius,1.6);
    pnh_.param("ground_bootstrap_radius",config_.ground_bootstrap_radius,3.);pnh_.param("ground_max_slope",config_.ground_max_slope,.58);
    pnh_.param("ground_max_residual",config_.ground_max_residual,.075);pnh_.param("ground_support_max_age",config_.ground_support_max_age,3.);pnh_.param("sensor_to_body_z",sensor_body_z_,.20);
    pnh_.param("allow_unknown_ground",config_.allow_unknown_ground,false);
    pnh_.param("current_height_tolerance",config_.current_height_tolerance,.20);
    pnh_.param("allow_unknown_ground_vertical_motion",config_.allow_unknown_ground_vertical_motion,false);
    pnh_.param("unknown_ground_max_vertical_change",config_.unknown_ground_max_vertical_change,5.);
    pnh_.param("shared_body_free_override",config_.shared_body_free_override,true);
    pnh_.param("shared_body_free_max_age",config_.shared_body_free_max_age,.75);
    pnh_.param("stationary_body_free_override",config_.stationary_body_free_override,false);
    pnh_.param("stationary_body_anchor_max_distance",config_.stationary_body_anchor_max_distance,.15);
    pnh_.param("stationary_body_anchor_recent_free",config_.stationary_body_anchor_recent_free,false);
    pnh_.param("use_upper_lidar",use_upper_lidar_,true);
    pnh_.param("use_gt_odometry_twist",use_gt_odometry_twist_,false);
    pnh_.param("min_agl_recovery_enabled",agl_recovery_enabled_,false);
    pnh_.param("min_agl_recovery_maximum_deficit",agl_recovery_maximum_deficit_,.10);
    pnh_.param("min_agl_recovery_clearance",agl_recovery_clearance_,.25);
    if (agl_recovery_enabled_ &&
        (!std::isfinite(agl_recovery_maximum_deficit_) || agl_recovery_maximum_deficit_<=0. ||
         !std::isfinite(agl_recovery_clearance_) || agl_recovery_clearance_<=0.))
      throw std::invalid_argument("invalid minimum-AGL recovery limits");
    pnh_.param("rim_escape_enabled",rim_escape_,false);
    pnh_.param("rim_escape_maximum_depth",rim_max_depth_,.15);
    pnh_.param("rim_escape_maximum_length",rim_max_length_,.8);
    pnh_.param("rim_escape_period",rim_period_,1.);
    if(rim_escape_&&(!std::isfinite(rim_max_depth_)||rim_max_depth_<=0.||!std::isfinite(rim_max_length_)||rim_max_length_<=0.||
                     !std::isfinite(rim_period_)||rim_period_<0.))
      throw std::runtime_error("rim_escape depth and length must be positive and its period not negative");
    pnh_.param("escape_by_time_enabled",escape_by_time_,false);
    if(escape_by_time_&&!rim_escape_)throw std::invalid_argument("escape_by_time needs rim_escape");
    pnh_.param("below_band_climb_enabled",below_band_climb_,false);
    pnh_.param("inflight_height_check_enabled",inflight_height_,false);
    pnh_.param("nearby_ground",config_.nearby_ground,false);
    pnh_.param("below_band_climb_maximum_deficit",below_band_max_deficit_,DefaultMaximumClimb(config_));
    pnh_.param("below_band_climb_period",below_band_period_,3.);
    if ((below_band_climb_ || inflight_height_) &&
        (!std::isfinite(below_band_max_deficit_) || below_band_max_deficit_<=0. ||
         !std::isfinite(below_band_period_) || below_band_period_<0. ||
         !std::isfinite(agl_recovery_clearance_) || agl_recovery_clearance_<=0.))
      throw std::invalid_argument("invalid below-band climb limits");
    if (config_.nearby_ground &&
        (!std::isfinite(below_band_max_deficit_) || below_band_max_deficit_<=0. ||
         !std::isfinite(agl_recovery_clearance_) || agl_recovery_clearance_<=0. || config_.min_agl>config_.max_agl))
      throw std::invalid_argument("nearby_ground needs a positive climb maximum and recovery clearance, and min_agl below max_agl");
    pnh_.param("inflight_height_escape_window",inflight_escape_window_,10.);
    if (inflight_height_ && (!std::isfinite(inflight_escape_window_) || inflight_escape_window_<0.))
      throw std::invalid_argument("invalid in-flight height escape window");
    pnh_.param("max_speed",max_speed_,.6);pnh_.param("max_acceleration",max_acc_,.5);
    pnh_.param("max_yaw_rate",max_yaw_rate_,.6);pnh_.param("max_yaw_acceleration",max_yaw_acc_,.6);
    pnh_.param("arrival_distance",arrival_distance_,.20);pnh_.param("arrival_speed",arrival_speed_,.12);pnh_.param("map_timeout",map_timeout_,1.5);
    // flight_mode hop (as before): every goal is flown rest to rest and a waypoint that comes during a flight
    // waits for its end. continuous: cruise time allocation (cruise_profile.h), and a new waypoint is taken in
    // flight (retargetGoal). retarget_lead: how far ahead on the flown trajectory the new one starts; the new
    // goal is planned in that time.
    std::string flight_mode;pnh_.param<std::string>("flight_mode",flight_mode,"hop");
    if(flight_mode!="hop"&&flight_mode!="continuous")throw std::invalid_argument("flight_mode must be hop or continuous");
    continuous_=flight_mode=="continuous";
    pnh_.param("local_timing",local_timing_,false);
    pnh_.param("retarget_lead",retarget_lead_,1.);
    if(!std::isfinite(retarget_lead_)||retarget_lead_<=0.)throw std::invalid_argument("retarget_lead must be positive");
    pnh_.param("planning_clearance_margin",planning_clearance_margin_,0.);
    // An unpinned query reuses the newest planning snapshot while it is at most this much simulated time old
    // (0: a clone whenever the map changed, as before). Each clone copies the whole local map under the live map
    // lock; with a clone per scan the lock starved scan integration over open ground (stale_mid360_scan holds).
    pnh_.param("snapshot_max_lag",snapshot_max_lag_,1.);
    // How often (simulated time) the snapshot timer clones the map when it changed; 0: only on demand.
    pnh_.param("snapshot_period",snapshot_period_,.5);
    if(!std::isfinite(snapshot_period_)||snapshot_period_<0.)snapshot_period_=0.;
    if(!std::isfinite(snapshot_max_lag_)||snapshot_max_lag_<0.)snapshot_max_lag_=0.;
    if(!std::isfinite(planning_clearance_margin_)||planning_clearance_margin_<0.)
      throw std::invalid_argument("planning clearance margin must be finite and nonnegative");
    map_.reset(new ObservedMap(config_));env_.reset(new fast_planner::EDTEnvironment);
    env_->sdf_map_.reset(new fast_planner::SDFMap(map_.get()));astar_.init(pnh_,env_);
    for(auto* workspace : {&short_query_,&bulk_query_}) {
      workspace->env.reset(new fast_planner::EDTEnvironment);
      workspace->env->sdf_map_.reset(new fast_planner::SDFMap(map_.get()));
      workspace->astar.init(pnh_,workspace->env);
    }
    body_pub_=nh_.advertise<nav_msgs::Odometry>("aerial/body_odometry",10);
    setpoint_pub_=nh_.advertise<trajectory_msgs::MultiDOFJointTrajectory>("aerial/setpoint",2);
    status_pub_=nh_.advertise<AerialStatus>("aerial/status",10,true);
    event_pub_=nh_.advertise<std_msgs::String>("aerial/events",30,true);
    diagnostic_pub_=nh_.advertise<std_msgs::String>("aerial/map_diagnostics",10);
    path_pub_=nh_.advertise<nav_msgs::Path>("aerial/planned_path",2,true);
    trajectory_pub_=nh_.advertise<nav_msgs::Path>("aerial/planned_trajectory",2,true);
    occupied_pub_=nh_.advertise<sensor_msgs::PointCloud2>("aerial/occupied_cloud",1,true);
    free_pub_=nh_.advertise<sensor_msgs::PointCloud2>("aerial/free_cloud",1,true);
    ground_pub_=nh_.advertise<sensor_msgs::PointCloud2>("aerial/ground_cloud",1,true);
    frontier_pub_=nh_.advertise<sensor_msgs::PointCloud2>("aerial/frontier_cloud",1,true);
    // Interleaved, individually timestamped HIT-only acquisitions in map axes.
    // Only TARE subscribes via its existing stop gate. Never feed localization,
    // keyframe registration or joint-map construction from this topic.
    planning_scan_pub_=nh_.advertise<sensor_msgs::PointCloud2>("aerial/planning_scan",5);
    planning_scan_origin_pub_=nh_.advertise<skid_aerial_navigation::PlanningScanOrigin>("aerial/planning_scan_origin",5);
    origin_sub_=nh_.subscribe("aerial/origin",5,&AerialNavigation::origin,this);
    input_nh_.setCallbackQueue(&input_queue_);
    mapping_nh_.setCallbackQueue(&mapping_queue_);
    odom_sub_=input_nh_.subscribe("state_estimation",20,&AerialNavigation::odom,this);
    scan_sub_=input_nh_.subscribe("velodyne_points",1,&AerialNavigation::scan,this);
    if(use_upper_lidar_)top_scan_sub_=input_nh_.subscribe("mid360_top/points",1,&AerialNavigation::topScan,this);
    goal_sub_=nh_.subscribe("aerial/goal",2,&AerialNavigation::goal,this);
    waypoint_sub_=nh_.subscribe("way_point",2,&AerialNavigation::waypoint,this);
    if(agl_recovery_enabled_)
      recovery_audit_sub_=nh_.subscribe("sensor_coverage_planner/rssi_viewpoint_events",2,&AerialNavigation::recoveryAudit,this);
    if(agl_recovery_enabled_||below_band_climb_||inflight_height_||escape_by_time_||config_.nearby_ground)
      recovery_rf_hold_sub_=nh_.subscribe("rf_arrival_hold",2,&AerialNavigation::recoveryRfHold,this);
    hold_sub_=nh_.subscribe("final_stop",5,&AerialNavigation::hold,this);
    shared_terrain_sub_=nh_.subscribe("/cooperative_observation_recorder/robots" + nh_.getNamespace() +
                                     "/revisioned_joint_terrain_local", 1, &AerialNavigation::sharedTerrain, this);
    query_pnh_.setCallbackQueue(&query_queue_);
    state_srv_=query_pnh_.advertiseService("query_state",&AerialNavigation::queryState,this);
    path_srv_=query_pnh_.advertiseService("query_paths",&AerialNavigation::queryPaths,this);
    command_nh_.setCallbackQueue(&command_queue_);
    command_timer_=command_nh_.createTimer(ros::Duration(.02),&AerialNavigation::command,this);
    status_timer_=nh_.createTimer(ros::Duration(.5),&AerialNavigation::status,this);
    if(escape_by_time_) {
      stuck_pub_=nh_.advertise<std_msgs::Bool>("aerial/stuck",2,true);stuck_pub_.publish(std_msgs::Bool());
      event("escape_by_time_on","period="+std::to_string(rim_period_)+";maximum_depth="+std::to_string(rim_max_depth_));
      stuck_timer_=nh_.createTimer(ros::Duration(.1),&AerialNavigation::stuckTick,this);
    }
    if(inflight_height_&&!config_.nearby_ground)escape_timer_=nh_.createTimer(ros::Duration(.5),&AerialNavigation::inflightEscape,this);
    if(config_.nearby_ground) {
      event("nearby_ground_on","min_agl="+std::to_string(config_.min_agl)+";max_agl="+std::to_string(config_.max_agl)+
            ";maximum_climb="+std::to_string(below_band_max_deficit_));
      height_timer_=nh_.createTimer(ros::Duration(.1),&AerialNavigation::heightTick,this);
    }
    mapping_timer_=mapping_nh_.createTimer(ros::Duration(.02),&AerialNavigation::processPending,this);
    command_spinner_.reset(new ros::AsyncSpinner(1,&command_queue_));command_spinner_->start();
    input_spinner_.reset(new ros::AsyncSpinner(1,&input_queue_));input_spinner_->start();
    mapping_spinner_.reset(new ros::AsyncSpinner(1,&mapping_queue_));mapping_spinner_->start();
    query_spinner_.reset(new ros::AsyncSpinner(3,&query_queue_));query_spinner_->start();
    if(snapshot_period_>0.) {
      snapshot_nh_.setCallbackQueue(&snapshot_queue_);
      snapshot_timer_=snapshot_nh_.createTimer(ros::Duration(snapshot_period_),[this](const ros::TimerEvent&){buildSnapshot(snapshot_period_);});
      snapshot_spinner_.reset(new ros::AsyncSpinner(1,&snapshot_queue_));snapshot_spinner_->start();
    }
    ROS_INFO_STREAM("Aerial BODY AGL ["<<config_.min_agl<<","<<config_.max_agl<<"] nominal "<<config_.nominal_agl<<" map "<<frame_);
  }
  ~AerialNavigation(){query_spinner_->stop();command_spinner_->stop();input_spinner_->stop();mapping_spinner_->stop();}
 private:
  void event(const std::string& name,const std::string& reason,uint64_t goal=0) {
    std::lock_guard<std::mutex> log(event_mutex_);
    std_msgs::String m;std::ostringstream s;s<<std::setprecision(12)<<"{\"stamp\":"<<ros::Time::now().toSec()<<",\"event\":\""<<name<<"\",\"reason\":\""<<reason<<"\",\"goal_id\":"<<goal<<",\"map_revision\":"<<revision_.load()<<"}";m.data=s.str();event_pub_.publish(m);if(event_log_){event_log_<<m.data<<"\n";event_log_.flush();}
    ROS_INFO_STREAM_THROTTLE(1,"aerial "<<name<<": "<<reason);
  }
  // Heading along a flight: from (start, rate0, acc0) to (start+delta, 0, 0) over `duration`, a quintic.
  static void yawSample(double start,double delta,double rate0,double acc0,double duration,double t,double& yaw,double& rate,double& accel) {
    if(rate0==0.&&acc0==0.) {
      double u=t/duration;double u2=u*u,u3=u2*u,u4=u3*u,u5=u4*u;
      yaw=start+delta*(10*u3-15*u4+6*u5);
      rate=delta*(30*u2-60*u3+30*u4)/duration;
      accel=delta*(60*u-180*u2+120*u3)/(duration*duration);
      return;
    }
    const double T=duration,T2=T*T,T3=T2*T,T4=T3*T,T5=T4*T;
    const double c3=(20*delta-12*rate0*T-3*acc0*T2)/(2*T3),c4=(-30*delta+16*rate0*T+3*acc0*T2)/(2*T4),c5=(12*delta-6*rate0*T-acc0*T2)/(2*T5);
    const double t2=t*t,t3=t2*t,t4=t3*t,t5=t4*t;
    yaw=start+rate0*t+.5*acc0*t2+c3*t3+c4*t4+c5*t5;
    rate=rate0+acc0*t+3*c3*t2+4*c4*t3+5*c5*t4;
    accel=acc0+6*c3*t+12*c4*t2+20*c5*t3;
  }
  void stopFlight(const std::string& reason) {
    std::lock_guard<std::mutex> f(flight_mutex_);
    if(flight_.active)flight_.hold=flight_.body;
    ++flight_.control_epoch;flight_.active=false;flight_.state="HOLD";flight_.reason=reason;
  }
  void stopFlightIfCurrent(uint64_t id,uint64_t epoch,const std::string& reason) {
    std::lock_guard<std::mutex> f(flight_mutex_);
    if(flight_.goal_id!=id||flight_.control_epoch!=epoch)return;
    if(flight_.active)flight_.hold=flight_.body;
    ++flight_.control_epoch;flight_.active=false;flight_.state="HOLD";flight_.reason=reason;
  }
  bool ready() const {return origin_valid_&&!last_mid_scan_.isZero()&&(ros::Time::now()-last_mid_scan_).toSec()<map_timeout_;}
  void origin(const std_msgs::HeaderConstPtr& msg) {
    std::lock_guard<std::mutex> m(map_mutex_);
    std::lock_guard<std::mutex> p(pose_mutex_);
    bool valid=msg->frame_id==frame_&&!msg->stamp.isZero();
    if(!valid || !origin_valid_ || msg->seq!=origin_.seq || msg->stamp!=origin_.stamp) {
      stopFlight(valid?"origin_changed":"origin_invalid");
      map_.reset(new ObservedMap(config_));
      shared_terrain_revision_.clear();
      history_.clear();previous_odom_=ros::Time();derivatives_.reset();
      {std::lock_guard<std::mutex> q(pending_mutex_);for(auto& pending:pending_)pending.clear();}
      map_stamp_=ros::Time();last_mid_scan_=ros::Time();scans_=0;revision_=0;
      scan_stamps_={};scan_counts_={};
      {std::lock_guard<std::mutex> s(snapshot_mutex_);snapshots_.clear();}
      std::lock_guard<std::mutex> f(flight_mutex_);flight_.have_body=false;flight_.state=valid?"WAIT_SCAN":"WAIT_ORIGIN";
    }
    origin_=*msg;origin_valid_=valid;
    pose_origin_=*msg;pose_origin_valid_=valid;
  }
  void sharedTerrain(const skid_msgs::RevisionedCloud::ConstPtr& msg) {
    Pose terrain_pose;
    const bool matched_pose=poseAt(msg->header.stamp,terrain_pose,true);
    std::lock_guard<std::mutex> lock(map_mutex_);
    const auto now=ros::Time::now();
    const auto& cloud=msg->cloud;
    bool valid=origin_valid_ && !msg->map_transform_revision.empty() &&
      msg->header.frame_id==frame_ && cloud.header==msg->header && !msg->header.stamp.isZero() &&
      msg->header.stamp<=now && (now-msg->header.stamp).toSec()<=config_.ground_support_max_age &&
      !cloud.is_bigendian && cloud.height==1 && cloud.point_step>=12 &&
      cloud.row_step==cloud.width*cloud.point_step && cloud.data.size()==cloud.row_step;
    for (const auto& name : {std::string("x"),std::string("y"),std::string("z"),std::string("intensity")}) {
      const auto f=std::find_if(cloud.fields.begin(),cloud.fields.end(),[&](const auto& item){return item.name==name;});
      if(f==cloud.fields.end() || f->datatype!=sensor_msgs::PointField::FLOAT32 || f->count!=1 ||
         f->offset+sizeof(float)>cloud.point_step ||
         std::count_if(cloud.fields.begin(),cloud.fields.end(),[&](const auto& item){return item.name==name;})!=1)
        valid=false;
    }
    std::vector<Vec> ground, obstacles;
    if(valid) {
      try {
        sensor_msgs::PointCloud2ConstIterator<float> x(cloud,"x"),y(cloud,"y"),z(cloud,"z"),intensity(cloud,"intensity");
        ground.reserve(cloud.width);obstacles.reserve(cloud.width);
        for(std::size_t i=0;i<cloud.width;++i,++x,++y,++z,++intensity) {
          Vec p(*x,*y,*z);
          if(!p.allFinite()||!std::isfinite(*intensity)||*intensity<0)continue;
          (*intensity<=.1 ? ground : obstacles).push_back(p);
        }
      } catch(const std::runtime_error&) { valid=false;ground.clear();obstacles.clear(); }
    }
    const std::string next_revision=valid?msg->map_transform_revision:std::string();
    const bool revision_changed=shared_terrain_revision_!=next_revision;
    if(!valid && !revision_changed)return;
    shared_terrain_revision_=next_revision;
    Vec terrain_body=Vec::Zero();
    Eigen::Matrix3d terrain_rotation=Eigen::Matrix3d::Identity();
    if(matched_pose){terrain_body=terrain_pose.sensor+terrain_pose.q*Vec(0,0,sensor_body_z_);
                     terrain_rotation=terrain_pose.q.toRotationMatrix();}
    const bool use_pose=valid && matched_pose && terrain_pose.stamp>=origin_.stamp;
    map_->replaceSharedTerrain(ground, obstacles, valid?msg->header.stamp.toSec():std::numeric_limits<double>::quiet_NaN(),
                               use_pose?&terrain_body:nullptr,use_pose?&terrain_rotation:nullptr);
    revision_=map_->revision();
    if(revision_changed) {std::lock_guard<std::mutex> s(snapshot_mutex_); snapshots_.clear();}
  }
  void odom(const nav_msgs::OdometryConstPtr& msg) {
    // Estimator publication never waits for raycasting, graph queries or ground fitting.
    std::lock_guard<std::mutex> m(pose_mutex_);
    if(!pose_origin_valid_||msg->header.frame_id!=frame_||msg->header.stamp<pose_origin_.stamp)return;
    Vec sensor=vec(msg->pose.pose.position);Eigen::Quaterniond q=quat(msg->pose.pose.orientation);
    if(!sensor.allFinite()||!q.coeffs().allFinite())return;
    if(!history_.empty() && msg->header.stamp<=history_.back().stamp)return;
    Vec body=sensor+q*Vec(0,0,sensor_body_z_);
    double dt=previous_odom_.isZero()?0:(msg->header.stamp-previous_odom_).toSec();
    if(dt>.001&&dt<.5&&(body-previous_body_).norm()/dt>4.) {stopFlight("estimator_discontinuity");return;}
    const auto measured=derivatives_.update(msg->header.stamp.toSec(),body);
    // Odometry twist is in the sensor child axes. Shift the GT sensor twist
    // to the body origin, then rotate into map axes for flight calculations.
    // The derivative estimator still supplies acceleration and its existing
    // readiness gate; it does not replace the configured GT velocity.
    const Vec sensor_velocity=vec(msg->twist.twist.linear), angular_velocity=vec(msg->twist.twist.angular);
    if(use_gt_odometry_twist_ && (!sensor_velocity.allFinite() || !angular_velocity.allFinite())) {
      stopFlight("invalid_gt_odometry_twist");return;
    }
    const Vec body_velocity=sensor_velocity+angular_velocity.cross(Vec(0,0,sensor_body_z_));
    const Vec velocity=use_gt_odometry_twist_ ? q*body_velocity : measured.velocity;
    const Vec acceleration=measured.acceleration;
    previous_body_=body;previous_odom_=msg->header.stamp;
    history_.push_back({msg->header.stamp,sensor,q});while(history_.size()>200)history_.pop_front();
    nav_msgs::Odometry out=*msg;out.child_frame_id=frame_.substr(0,frame_.find('/'))+"/drone_body";
    out.pose.pose.position=point(body);out.twist.twist.linear=vector(q.conjugate()*velocity);
    // Do not label a missing derivative history as a measured zero velocity.
    // Consumers retain their stale-odometry HOLD until genuine support returns.
    if(measured.valid)body_pub_.publish(out);
    {
      std::lock_guard<std::mutex> f(flight_mutex_);
      if(!flight_.have_body){flight_.hold=body;flight_.yaw=yawOf(q);flight_.state="HOLD";flight_.reason="await_observed_free";}
      flight_.have_body=true;flight_.body=body;flight_.velocity=velocity;flight_.measured_yaw=yawOf(q);
      flight_.acceleration=acceleration;flight_.dynamics_ready=measured.valid;
      if(!measured.valid&&flight_.active){++flight_.control_epoch;flight_.active=false;flight_.hold=body;flight_.state="HOLD";flight_.reason="derivative_history_unavailable";}
      if(!flight_.active)flight_.yaw=yawOf(q);
      if(flight_.active) {
        double t=std::max(0.,std::min(flight_.duration,(msg->header.stamp-flight_.start).toSec()));
        if((body-flight_.trajectory.evaluate(t,0)).norm()>.25) {
          ++flight_.control_epoch;flight_.active=false;flight_.hold=body;flight_.state="HOLD";flight_.reason="tracking_error_replan";
          event("replan_required",flight_.reason,flight_.goal_id);
        }
      }
      if(flight_.state=="ARRIVED" && flight_.last_scan>flight_.arrival) {flight_.state="OBSERVED";flight_.reason="new_mid360_scan_after_arrival";event("observation_acquired",flight_.reason,flight_.goal_id);}
      // Finish the certified polynomial before switching to its stationary
      // endpoint. Entering the arrival tolerance early must not truncate p/v/a.
      if(measured.valid && flight_.state=="FLYING" && (body-flight_.goal).norm()<arrival_distance_ && velocity.norm()<arrival_speed_ && (msg->header.stamp-flight_.start).toSec()>=flight_.duration) {
        flight_.active=false;flight_.hold=flight_.goal;flight_.arrival=msg->header.stamp;flight_.state="ARRIVED";flight_.reason="measured_body_at_selected_goal";event("arrival",flight_.reason,flight_.goal_id);
        if(flight_.below_band){flight_.below_band=false;std::ostringstream s;s<<std::setprecision(6)<<"body_z="<<body.z();event(flight_.rim_depth>0.?"rim_escape_done":flight_.descend?"above_band_descent_done":"below_band_climb_done",s.str(),flight_.goal_id);}
      }
    }
  }
  bool poseAt(const ros::Time& stamp,Pose& out,bool interpolate) {
    std::lock_guard<std::mutex> p(pose_mutex_);
    for(size_t i=0;i<history_.size();++i) {
      if(history_[i].stamp==stamp){out=history_[i];return true;}
      if(interpolate&&i&&history_[i-1].stamp<stamp&&stamp<history_[i].stamp) {
        const auto& a=history_[i-1];const auto& b=history_[i];
        const double dt=(b.stamp-a.stamp).toSec();
        if(dt>.15)return false; // no extrapolation or interpolation across gaps
        const double u=(stamp-a.stamp).toSec()/dt;
        out={stamp,a.sensor+u*(b.sensor-a.sensor),a.q.slerp(u,b.q).normalized()};
        return true;
      }
    }
    return false;
  }
  void scan(const sensor_msgs::PointCloud2ConstPtr& cloud) {
    enqueueScan(cloud,0);
  }
  void topScan(const sensor_msgs::PointCloud2ConstPtr& cloud) {
    enqueueScan(cloud,1);
  }
  void enqueueScan(const sensor_msgs::PointCloud2ConstPtr& cloud,int sensor) {
    const std::string expected=frame_.substr(0,frame_.find('/'))+
        (sensor?"/mid360_top_optical":"/mid360_optical");
    if(cloud->header.frame_id!=expected||cloud->header.stamp.isZero())return;
    // Wait for the matching estimator output without replacing every pending
    // acquisition with a newer scan before its pose can arrive.
    std::lock_guard<std::mutex> q(pending_mutex_);
    pending_[sensor].push(cloud,cloud->header.stamp.toSec());
  }
  void processPending(const ros::TimerEvent&) {
    std_msgs::Header scan_origin_epoch;
    {
      std::lock_guard<std::mutex> m(map_mutex_);
      if(!origin_valid_)return;
      scan_origin_epoch=origin_;
    }
    std::array<PendingScans<sensor_msgs::PointCloud2ConstPtr>,2> work;
    {std::lock_guard<std::mutex> q(pending_mutex_);std::swap(work,pending_);}
    std::vector<std::pair<Pending,Pose>> available;
    for(int sensor=0;sensor<(use_upper_lidar_?2:1);++sensor) {
      Pose pose;
      auto input=work[sensor].takeNewestReady(scan_origin_epoch.stamp.toSec(),ros::Time::now().toSec(),.5,
          [&](const sensor_msgs::PointCloud2ConstPtr& cloud){return poseAt(cloud->header.stamp,pose,sensor==1);});
      {
        std::lock_guard<std::mutex> q(pending_mutex_);
        pending_[sensor].merge(work[sensor]);
      }
      if(input)available.push_back({{input,sensor},pose});
    }
    std::sort(available.begin(),available.end(),[](const auto& a,const auto& b){return a.first.cloud->header.stamp<b.first.cloud->header.stamp;});
    bool integrated=false;
    for(const auto& item:available) {
      const auto& input=item.first.cloud;const int sensor=item.first.sensor;const auto& pose=item.second;
      pcl::PointCloud<pcl::PointXYZ> cloud;pcl::fromROSMsg(*input,cloud);
      const Vec body=pose.sensor+pose.q*Vec(0,0,sensor_body_z_);
      const Vec origin=sensor?body+pose.q*topMid360Translation():pose.sensor;
      std::vector<Vec> endpoints;endpoints.reserve(cloud.size());
      std::vector<uint8_t> statuses;statuses.reserve(cloud.size());
      pcl::PointCloud<pcl::PointXYZI> planning_hits;planning_hits.reserve(cloud.size());
      bool explicit_status=false;
      for(const auto& field:input->fields)if(field.name=="beam_status"&&field.datatype==sensor_msgs::PointField::UINT8&&field.count==1)explicit_status=true;
      // The raw sensor must distinguish physical hits from completed
      // no-hit rays. Missing metadata cannot silently become measured hits.
      if(!explicit_status)continue;
      std::unique_ptr<sensor_msgs::PointCloud2ConstIterator<uint8_t>> beam;
      if(explicit_status)beam.reset(new sensor_msgs::PointCloud2ConstIterator<uint8_t>(*input,"beam_status"));
      for(auto&p:cloud) {
        uint8_t status=beam?**beam:1;if(beam)++(*beam);
        Vec q(p.x,p.y,p.z);if(!q.allFinite()||(status!=1&&status!=2)||q.norm()<.1)continue;
        if(!sensor)q=mid360Rotation()*q;
        const Vec local_body=(sensor?topMid360Translation():mid360Translation())+q;
        q=origin+pose.q*q;
        endpoints.push_back(q);statuses.push_back(status);
        if(status==1&&!aerialSelfReturn(local_body)) {
          pcl::PointXYZI hit;hit.x=q.x();hit.y=q.y();hit.z=q.z();hit.intensity=0;
          planning_hits.push_back(hit);
        }
      }
      if(endpoints.empty())continue;
      // The expensive per-ray traversal only reads this scan and fixed map
      // parameters. Do it outside the live map lock so goal validation and
      // state snapshots can proceed while the next scan is being prepared.
      auto prepared=ObservedMap::prepareScan(config_,origin,endpoints,body,statuses,
                                             pose.q.toRotationMatrix(),input->header.stamp.toSec());
      if(!prepared.valid)continue;
      // Keep source time and source ID; MISS endpoints never become TARE surfaces.
      sensor_msgs::PointCloud2 output;pcl::toROSMsg(planning_hits,output);
      output.header=input->header;output.header.frame_id=frame_;
      sensor_msgs::PointField source;source.name="lidar_id";source.offset=output.point_step;
      source.datatype=sensor_msgs::PointField::UINT8;source.count=1;output.fields.push_back(source);
      const auto old_step=output.point_step;const auto bytes=std::move(output.data);
      output.point_step=old_step+1;output.row_step=output.point_step*output.width;output.data.resize(output.row_step);
      for(size_t i=0;i<planning_hits.size();++i){std::copy_n(bytes.data()+i*old_step,old_step,output.data.data()+i*output.point_step);output.data[i*output.point_step+old_step]=sensor;}
      // This is the very same exact/interpolated sensor origin used above to
      // integrate this acquisition. The upper sensor's timestamps generally
      // differ from odometry, so consumers cannot pair it by exact odometry.
      skid_aerial_navigation::PlanningScanOrigin scan_origin;
      scan_origin.header=output.header;scan_origin.point=point(origin);scan_origin.sensor_id=sensor;
      {
        std::lock_guard<std::mutex> m(map_mutex_);
        if(!origin_valid_||origin_.seq!=scan_origin_epoch.seq||origin_.stamp!=scan_origin_epoch.stamp)return;
        if(input->header.stamp<=scan_stamps_[sensor])continue;
        map_->integratePrepared(prepared);
        revision_=map_->revision();
        if(input->header.stamp>map_stamp_)map_stamp_=input->header.stamp;
        scan_stamps_[sensor]=input->header.stamp;++scan_counts_[sensor];++scans_;integrated=true;
        last_mid_scan_=use_upper_lidar_?std::min(scan_stamps_[0],scan_stamps_[1]):scan_stamps_[0];
        planning_scan_origin_pub_.publish(scan_origin);
        planning_scan_pub_.publish(output);
      }
    }
    if(!integrated)return;
    std::lock_guard<std::mutex> m(map_mutex_);
    if(!origin_valid_||origin_.seq!=scan_origin_epoch.seq||origin_.stamp!=scan_origin_epoch.stamp)return;
    // Copy under a short lock: long map checks must never stall 50 Hz hover.
    fast_planner::PolynomialTraj trajectory;std::optional<GroundFollowingProfile> surface;bool active=false,recovering_agl=false,descend=false;double rim_depth=-1.;uint64_t id=0;
    double now=0,duration=0,recovery_deficit=-1.;PathHeights heights;Vec body=Vec::Zero();
    {
      std::lock_guard<std::mutex> f(flight_mutex_);flight_.last_scan=last_mid_scan_;
      active=flight_.active;recovering_agl=flight_.agl_recovery;descend=flight_.descend;rim_depth=flight_.rim_depth;id=flight_.goal_id;body=flight_.body;
      if(active){trajectory=flight_.trajectory;surface=flight_.surface;now=std::max(0.,(ros::Time::now()-flight_.start).toSec());duration=flight_.duration;heights=flight_.heights;recovery_deficit=flight_.recovery_deficit;}
    }
    if(active&&heights.exception()) {
      // A way out from outside the range: when a new fit moves the range, it has moved for the body as for its path.
      const PathHeights here=map_->heightException(body,heights.current);
      heights.under=heights.under>0.?std::max(heights.under,here.under):0.;
      heights.over=heights.over>0.?std::max(heights.over,here.over):0.;
    }
    if(active) {
      std::string reason,detail;
      // A recovery ascent starts below the band by definition and has its own height rule.
      const bool check_height=(inflight_height_||config_.nearby_ground)&&!recovering_agl;
      if(!trajectoryValid(*map_,trajectory,now,duration,reason,detail,surface,heights,check_height,recovering_agl,planning_clearance_margin_,recovery_deficit,rim_depth,descend)) {
        std::lock_guard<std::mutex> f(flight_mutex_);
        if(flight_.goal_id==id&&flight_.active){
          ++flight_.control_epoch;flight_.active=false;flight_.hold=flight_.body;flight_.state="HOLD";flight_.reason="map_changed_"+reason;
          event("replan_required",flight_.reason,flight_.goal_id);
          event("trajectory_validation_detail",detail,flight_.goal_id);
          if(check_height){escape_deadline_.store(ros::Time::now().toSec()+inflight_escape_window_);escape_pending_.store(true);}
        }
      }
    }
  }
  // What a path that starts at the body may use besides the height range there: nothing, unless the body is outside its
  // range with its volume free, and neither the climb nor the descent that heightTick asks for is offered. Then a planned path
  // may leave: nowhere farther outside than the body (to 3 cm), nor lower than it if it is too low, nor higher if too high (to 5 cm).
  PathHeights pathHeights(const ObservedMap& map,const Vec& body) const {
    const PathHeights normal(map.center().z());
    if(!config_.nearby_ground||map.bodyCollisionState(body)!=ObservedMap::FREE)return normal;
    const PathHeights out=map.heightException(body,normal.current);
    if(!out.exception()||PlanBelowBandClimb(map,body,below_band_max_deficit_,agl_recovery_clearance_).offered||
       PlanBelowBandClimb(map,body,kAnyExcess,agl_recovery_clearance_,true).offered)return normal;
    return out;
  }
  bool observedPath(const ObservedMap& map,fast_planner::Astar* astar,const Vec& a,const Vec& b,const PathHeights& heights,bool search,std::vector<Vec>& out,std::string& reason,std::optional<GroundFollowingProfile>* surface=nullptr,bool surface_only=false) {
    out.clear();if(surface)surface->reset();
    if(!a.allFinite()||!b.allFinite()){reason="nonfinite_endpoint";return false;}
    if(map.bodyState(a,heights)!=ObservedMap::FREE){reason="start_not_observed_body_free_or_agl";return false;}
    if(map.bodyState(b,heights)!=ObservedMap::FREE){reason="goal_not_observed_body_free_or_agl";return false;}
    const bool level=map.config().allow_unknown_ground &&
        !map.config().allow_unknown_ground_vertical_motion && !pathHasKnownGround(map,a,b);
    GroundFollowingProfile preferred;
    if((search||surface_only) && groundFollowingPath(map,a,b,out,preferred)) {
      if(surface)*surface=preferred;
      reason=preferred.uses_current_height?"current_height_fallback":
             preferred.uses_unknown_ground?"observed_free_3d_with_unknown_ground":"measured_ground_following";
      return true;
    }
    if(surface_only&&!level){reason="no_preferred_height_path";return false;}
    if(map.segmentFree(a,b,heights)){out={a,b};reason="direct_swept_free";return true;}
    if(!search){reason="blocked_or_unknown_swept_edge";return false;}
    if(!astar){reason="search_workspace_unavailable";return false;}
    astar->reset();
    if(astar->search(a,b,level,heights)!=fast_planner::Astar::REACH_END){reason=level?"current_height_no_observed_path":"fuel_astar_no_path";return false;}
    auto raw=astar->getPath();if(raw.size()<2){reason="fuel_empty_path";return false;}
    // Visibility-shortcut only if the same entire body swept volume is free.
    out.push_back(raw.front());size_t i=0;
    while(i+1<raw.size()) {size_t j=raw.size()-1;while(j>i+1&&!map.segmentFree(raw[i],raw[j],heights))--j;if(!map.segmentFree(raw[i],raw[j],heights)){reason="fuel_final_edge_invalid";out.clear();return false;}out.push_back(raw[j]);i=j;}
    if(level&&surface)*surface=currentHeightProfile(map,a,b,heights.current);
    reason=level?"current_height_fallback":"fuel_astar_3d";return true;
  }
  nav_msgs::Path pathMsg(const std::vector<Vec>& pts,const ros::Time& stamp) const {
    nav_msgs::Path out;out.header.frame_id=frame_;out.header.stamp=stamp;
    for(auto&p:pts){geometry_msgs::PoseStamped pose;pose.header=out.header;pose.pose.position=point(p);pose.pose.orientation.w=1;out.poses.push_back(pose);}return out;
  }
  std::shared_ptr<Snapshot> snapshot(uint64_t id,const std::string& frame) {
    if(frame!=frame_)return {};
    // Pinned queries never take the live map lock or wait for scan integration.
    if(id){
      std::lock_guard<std::mutex> s(snapshot_mutex_);
      for(const auto& item:snapshots_)if(item->id==id&&(ros::WallTime::now()-item->created).toSec()<120)return item;
      return {}; // Expired/old-epoch IDs must not silently use a newer map.
    }
    // Unpinned queries take the newest snapshot while its map is at most snapshot_max_lag (simulated time) old,
    // without the live map lock. Origin resets and shared-terrain revisions clear the list. The snapshot timer
    // keeps it fresh, so a query clones only when there is none. Activation still checks the complete
    // trajectory against the live map.
    if(auto fresh=freshSnapshot(snapshot_max_lag_))return fresh;
    return buildSnapshot(snapshot_max_lag_);
  }
  // The newest snapshot if it is at most max_age simulated seconds old (0: none qualifies).
  std::shared_ptr<Snapshot> freshSnapshot(double max_age) {
    if(!(max_age>0.))return {};
    std::lock_guard<std::mutex> s(snapshot_mutex_);
    if(snapshots_.empty())return {};
    const auto& last=snapshots_.back();const auto now=ros::Time::now();
    if(!last->stamp.isZero()&&now>=last->stamp&&(now-last->stamp).toSec()<=max_age)return last;
    return {};
  }
  // A clone of the whole local map under the live map lock: scan integration waits for it. One clone at a time:
  // a caller that waited for another clone takes that one when it is fresh enough, instead of cloning again (in
  // A recorded run the query threads and the timer cloned one after the other and held the lock for seconds).
  std::shared_ptr<Snapshot> buildSnapshot(double fresh_enough) {
    std::lock_guard<std::mutex> b(build_mutex_);
    if(auto fresh=freshSnapshot(fresh_enough))return fresh;
    std::lock_guard<std::mutex> m(map_mutex_);
    if(!ready())return {};
    {
      std::lock_guard<std::mutex> s(snapshot_mutex_);
      if(!snapshots_.empty()&&snapshots_.back()->map->revision()==map_->revision()&&
         (ros::WallTime::now()-snapshots_.back()->created).toSec()<120)return snapshots_.back();
    }
    auto item=std::make_shared<Snapshot>();
    item->stamp=map_stamp_;item->created=ros::WallTime::now();item->origin=origin_;
    item->shared_terrain_revision=shared_terrain_revision_;
    const auto clone_began=ros::WallTime::now();
    item->map=map_->planningSnapshot(planning_clearance_margin_);
    const double clone_s=(ros::WallTime::now()-clone_began).toSec();
    if(clone_s>.25)event("snapshot_clone_slow","wall_s_"+std::to_string(clone_s),0);
    if(!item->map)return {};
    // A map clone can take much longer than a pinned lookup. Keep the live
    // map locked for a consistent copy, but never block existing snapshots on
    // this clone; origin resets use the same map -> snapshot lock order.
    std::lock_guard<std::mutex> s(snapshot_mutex_);
    item->id=++next_snapshot_id_;
    snapshots_.push_back(item);while(snapshots_.size()>4)snapshots_.pop_front();return item;
  }
  std::shared_ptr<Snapshot> recentGoalSnapshot(const std::string& frame) {
    if(frame!=frame_)return {};
    std::lock_guard<std::mutex> s(snapshot_mutex_);
    if(snapshots_.empty())return {};
    const auto& item=snapshots_.back();const auto now=ros::Time::now();
    // Only goal construction may reuse a recent snapshot. The complete
    // polynomial still has to pass the latest live map immediately before
    // activation, including origin and shared-transform revision checks.
    if(item->stamp.isZero()||item->stamp>now||(now-item->stamp).toSec()>.5||
       (ros::WallTime::now()-item->created).toSec()>2.)return {};
    return item;
  }
  bool queryState(QueryState::Request& req,QueryState::Response& res) {
    auto s=snapshot(req.snapshot_id,req.header.frame_id);res.header.frame_id=frame_;res.snapshot_valid=bool(s);
    res.current_body_height=s?s->map->center().z():std::numeric_limits<double>::quiet_NaN();
    if(s){res.snapshot_id=s->id;res.header.stamp=s->stamp;res.map_revision=s->map->revision();}
    const PathHeights heights=s?pathHeights(*s->map,s->map->center()):PathHeights();
    res.height_exception=heights.exception();
    for(auto&p:req.positions) {
      const Ground g=s?s->map->ground(vec(p)):Ground();
      const HeightReference height=s?s->map->heightReference(vec(p)):HeightReference();
      res.ground_known.push_back(g.known);res.ground_height.push_back(g.z);res.ground_confidence.push_back(g.confidence);
      res.height_mode.push_back(height.mode);res.reference_height.push_back(height.z);
      res.state.push_back(s?s->map->bodyState(vec(p),heights):ObservedMap::UNKNOWN);
      if(!config_.nearby_ground)continue;
      const HeightRange range=s?s->map->heightRange(vec(p)):HeightRange();
      res.range_known.push_back(range.known);res.range_ground.push_back(range.ground);
      res.lowest_body_height.push_back(range.known?range.low():range.ground);res.highest_body_height.push_back(range.known?range.high():range.ground);
      res.surface_measured.push_back(range.measured);
      res.free_below.push_back(s?freeBelow(*s->map,vec(p)):false);
    }return true;
  }
  // The space under a body at p is observed free down to min_agl below it: whatever stands there is lower. Less one voxel,
  // because a surface fills the voxel it lies in, which reaches above it.
  bool freeBelow(const ObservedMap& map,const Vec& p) const {
    const double depth=config_.min_agl-config_.body_half_height-config_.resolution;
    return depth<=0.||map.segmentCollisionFree(p,p-Vec(0,0,depth));
  }
  bool queryPaths(QueryPaths::Request& req,QueryPaths::Response& res) {
    if(req.starts.size()!=req.goals.size())return false;
    const auto began=ros::WallTime::now();auto s=snapshot(req.snapshot_id,req.header.frame_id);
    res.header.frame_id=frame_;res.snapshot_valid=bool(s);
    if(s){res.snapshot_id=s->id;res.header.stamp=s->stamp;res.map_revision=s->map->revision();}
    const double snapshot_ms=(ros::WallTime::now()-began).toSec()*1000;
    double workspace_wait_ms=0;size_t hits=0;
    auto& workspace=req.starts.size()==1?short_query_:bulk_query_;
    std::unique_ptr<DirectEdgeBatch> direct_edges;
    if(s && !req.allow_search && !req.ground_following_only && req.starts.size()>=32)
      direct_edges.reset(new DirectEdgeBatch(*s->map,req.starts.size()));
    for(size_t i=0;i<req.starts.size();++i) {
      const Vec a=vec(req.starts[i]),b=vec(req.goals[i]);CachedPath result;result.reason="invalid_or_expired_snapshot";
      if(s&&a.allFinite()&&b.allFinite()){
        const PathKey key{{a.x(),a.y(),a.z(),b.x(),b.y(),b.z(),double(req.allow_search),double(req.ground_following_only)}};
        bool hit=false;
        {
          std::lock_guard<std::mutex> cache(s->paths_mutex);
          const auto cached=s->paths.find(key);
          if(cached!=s->paths.end()){result=cached->second;hit=true;++hits;}
        }
        if(!hit){
          if(req.allow_search){
            const auto wait_started=ros::WallTime::now();
            std::lock_guard<std::mutex> q(workspace.mutex);
            workspace_wait_ms+=(ros::WallTime::now()-wait_started).toSec()*1000;
            workspace.env->sdf_map_.reset(new fast_planner::SDFMap(s->map.get()));
            result.valid=observedPath(*s->map,&workspace.astar,a,b,PathHeights(s->map->center().z()),true,result.points,result.reason,nullptr,req.ground_following_only);
          } else if(direct_edges) {
            result.valid=direct_edges->query(a,b,result.reason);
            if(result.valid)result.points={a,b};
          } else {
            // Direct edge checks use only the immutable map, not A* state.
            result.valid=observedPath(*s->map,nullptr,a,b,PathHeights(s->map->center().z()),false,result.points,result.reason,nullptr,req.ground_following_only);
          }
          std::lock_guard<std::mutex> cache(s->paths_mutex);
          if(s->paths.size()<20000)s->paths.emplace(key,result);
        }
      }
      res.valid.push_back(result.valid);res.paths.push_back(pathMsg(result.points,res.header.stamp));res.costs.push_back(result.valid?fast_planner::Astar::pathLength(result.points):std::numeric_limits<double>::infinity());res.reason.push_back(result.reason);
    }
    const double total_ms=(ros::WallTime::now()-began).toSec()*1000;
    if(snapshot_ms+workspace_wait_ms>100)
      ROS_WARN_STREAM("aerial query snapshot="<<res.snapshot_id<<" pairs="<<req.starts.size()<<" cache_hits="<<hits<<" snapshot_ms="<<snapshot_ms<<" workspace_wait_ms="<<workspace_wait_ms<<" compute_ms="<<total_ms-snapshot_ms-workspace_wait_ms);
    else
      ROS_INFO_STREAM_THROTTLE(2,"aerial query snapshot="<<res.snapshot_id<<" pairs="<<req.starts.size()<<" cache_hits="<<hits<<" snapshot_ms="<<snapshot_ms<<" workspace_wait_ms="<<workspace_wait_ms<<" compute_ms="<<total_ms-snapshot_ms-workspace_wait_ms);
    return true;
  }
  bool trajectoryValid(const ObservedMap& map,fast_planner::PolynomialTraj& traj,double start,double duration,std::string& reason,std::string& detail,const std::optional<GroundFollowingProfile>& surface=std::nullopt,const PathHeights& heights=PathHeights(),bool check_height=true,bool agl_recovery=false,double extra_clearance=0.,double recovery_deficit=-1.,double rim_depth=-1.,bool descend=false) const {
    detail.clear();
    // The permitted minimum-AGL deficit of a recovery ascent: the below-band climb brings its own.
    const double deficit_limit=recovery_deficit>0.?recovery_deficit:agl_recovery_maximum_deficit_;
    auto fail=[&](const std::string& why,const Vec& p,double t){
      reason=why;
      std::ostringstream s;s<<"trajectory_t="<<t<<";remaining="<<duration-start
        <<";state="<<int(check_height?map.bodyState(p,heights):map.bodyCollisionState(p));
      if(check_height){
        const auto g=map.ground(p);s<<";current_height_reference="<<heights.current;
        if(config_.nearby_ground) {
          const auto range=map.heightRange(p);
          s<<";z="<<p.z()<<";range="<<range.low()<<".."<<range.high()<<";over_top="<<range.over_top<<";way_out="<<heights.exception();
        }
        if(surface)s<<";desired_agl="<<surface->desiredAGL(p);
        s<<";ground_known="<<g.known<<";agl="<<p.z()-g.z<<";"<<map.groundDiagnostic(p);
      }
      s<<";collision={"<<map.bodyCollisionDiagnostic(p)<<"}";
      if(extra_clearance>0.)s<<";planning_clearance="<<extra_clearance
                              <<";expanded_state="<<int(map.bodyCollisionState(p,extra_clearance));
      detail=s.str();return false;
    };
    if(start>=duration){
      const Vec p=traj.evaluate(duration,0);
      if(((check_height||agl_recovery)?map.bodyState(p,heights):map.bodyCollisionState(p))!=ObservedMap::FREE)return fail("terminal_state_invalid",p,duration);
      if(rim_depth<=0.&&extra_clearance>0.&&map.bodyCollisionState(p,extra_clearance)!=ObservedMap::FREE)
        return fail("terminal_tracking_clearance_invalid",p,duration);
      return true;
    }
    Vec previous=traj.evaluate(start,0);
    Vec recovery_origin=Vec::Zero();
    if (agl_recovery) recovery_origin=traj.evaluate(0,0);
    bool recovery_reached_legal=false;
    const double dt=std::min(.02,config_.resolution/(4*std::max(.1,max_speed_)));
    for(double t=start;t<=duration+dt/2;t+=dt) {
      double at=std::min(t,duration);Vec p=traj.evaluate(at,0),v=traj.evaluate(at,1),a=traj.evaluate(at,2);
      // Height constraints are checked during planning. Map updates while
      // following check only observed swept-body occupancy and dynamics.
      if(!p.allFinite()||!v.allFinite()||!a.allFinite()){reason="nonfinite_trajectory";return false;}
      if(v.norm()>max_speed_*1.001||a.norm()>max_acc_*1.001){reason="dynamic_limit";return false;}
      if (rim_depth>0.) {   // the start is blocked by definition: never nearer to what blocks it, never deeper than allowed
        if (!RimEscapeStep(map,recovery_origin,p,rim_depth,.005)) return fail("rim_escape_would_come_nearer",p,at);
      } else if (agl_recovery) {
        if (!AglRecoveryStep(map,recovery_origin,previous,p,deficit_limit,recovery_reached_legal,descend))
          return fail("agl_recovery_not_vertical_observed_free_or_height_invalid",p,at);
      } else if(!(check_height?map.segmentFree(previous,p,heights):map.segmentCollisionFree(previous,p)))
        return fail(check_height?"swept_collision_unknown_or_agl":"swept_collision_or_unknown",p,at);
      if(rim_depth<=0.&&extra_clearance>0.&&!map.segmentCollisionFree(previous,p,extra_clearance))
        return fail("swept_tracking_clearance_invalid",p,at);
      previous=p;
    }
    if (rim_depth>0.) {
      const Vec end=traj.evaluate(duration,0);
      if (!RimEscapeStep(map,recovery_origin,end,rim_depth,.005) || map.bodyState(end,heights)!=ObservedMap::FREE)
        return fail("rim_escape_terminal_not_free",end,duration);
    } else if (agl_recovery) {
      const Vec end=traj.evaluate(duration,0);
      if (!AglRecoveryStep(map,recovery_origin,previous,end,deficit_limit,recovery_reached_legal,descend) ||
          !recovery_reached_legal || map.bodyState(end)!=ObservedMap::FREE)
        return fail("agl_recovery_terminal_invalid",end,duration);
    } else if(!(check_height?map.segmentFree(previous,traj.evaluate(duration,0),heights):
                              map.segmentCollisionFree(previous,traj.evaluate(duration,0))))
      return fail("terminal_segment_invalid",traj.evaluate(duration,0),duration);
    if(rim_depth<=0.&&extra_clearance>0.&&!map.segmentCollisionFree(previous,traj.evaluate(duration,0),extra_clearance))
      return fail("terminal_tracking_clearance_invalid",traj.evaluate(duration,0),duration);
    return true;
  }
  // Only a native TARE "no observed route" hover can request this optional
  // recovery. RF arrival holds, explicit stops, and cooperative ownership do
  // not generate this reason; external_hold remains authoritative below.
  void recoveryRfHold(const std_msgs::BoolConstPtr& msg) {
    agl_recovery_rf_hold_.store(msg->data);rf_hold_seen_.store(true);
    if(!msg->data)return;
    std::lock_guard<std::mutex> f(flight_mutex_);
    if(flight_.active&&flight_.agl_recovery) {
      ++flight_.control_epoch;flight_.active=false;flight_.hold=flight_.body;
      flight_.state="HOLD";flight_.reason="rf_arrival_hold_during_agl_recovery";
    }
  }
  // SKID_AERIAL_INFLIGHT_HEIGHT: after a flight was stopped by the in-flight height check, offer the below-band
  // climb from where the body comes to rest (no goal is needed for it, and the bridge sends none to a body
  // whose state is not FREE after a planner restart). One attempt per below_band_climb_period until the window
  // ends, a flight starts, or the climb is flown. A body that is not below the band is refused there and logged.
  void inflightEscape(const ros::TimerEvent&) {
    if(!escape_pending_.load())return;
    const ros::Time now=ros::Time::now();
    if(now.toSec()>escape_deadline_.load()){escape_pending_.store(false);return;}
    geometry_msgs::PoseStamped climb;climb.header.frame_id=frame_;climb.header.stamp=now;
    {
      std::lock_guard<std::mutex> f(flight_mutex_);
      if(flight_.active){escape_pending_.store(false);return;}
      if(!flight_.have_body||!flight_.dynamics_ready||flight_.velocity.norm()>arrival_speed_)return;   // not at rest yet
      climb.pose.position=point(flight_.body);climb.pose.orientation=quaternion(flight_.measured_yaw);
    }
    {
      std::lock_guard<std::mutex> g(goal_mutex_);
      if(!below_band_attempt_.isZero()&&now>=below_band_attempt_&&(now-below_band_attempt_).toSec()<below_band_period_)return;
      below_band_attempt_=now;
    }
    acceptGoal(climb,true,true,true);
  }
  // SKID_DRONE_NEARBY_GROUND: at rest outside its height range the drone flies nothing any more, whatever goal comes. The way back
  // into the range, straight up or straight down, is asked for by time. While neither is free, a goal may be flown along a
  // path that gets no farther outside (to 3 cm, pathHeights).
  void heightTick(const ros::TimerEvent&) {
    HeightWatchInput in;const ros::Time now=ros::Time::now();in.now=now.toSec();Vec body=Vec::Zero();double yaw=0.;bool descend=false;
    {
      std::lock_guard<std::mutex> f(flight_mutex_);
      in.known=flight_.have_body&&flight_.dynamics_ready;in.active=flight_.active;
      in.held=!goal_seen_.load()||flight_.external_hold||(rf_hold_seen_.load()&&agl_recovery_rf_hold_.load());
      in.at_rest=flight_.velocity.norm()<=arrival_speed_;body=flight_.body;yaw=flight_.measured_yaw;
    }
    if(!in.known||!in.at_rest||in.held||in.active)return;
    {
      std::lock_guard<std::mutex> m(map_mutex_);
      in.known=ready();
      const HeightRange range=map_->heightRange(body);
      in.outside=range.known&&!range.contains(body.z());descend=range.known&&!range.empty()&&body.z()>range.high();
      in.volume_free=in.outside&&map_->bodyCollisionState(body)==ObservedMap::FREE;
    }
    {
      std::unique_lock<std::mutex> goal(goal_mutex_,std::try_to_lock);   // a goal is being planned: the next tick
      if(!goal.owns_lock()||!height_watch_.ask(in))return;
    }
    geometry_msgs::PoseStamped away;away.header.frame_id=frame_;away.header.stamp=now;
    away.pose.position=point(body);away.pose.orientation=quaternion(yaw);
    acceptGoal(away,true,true,true,false,descend);
  }
  // SKID_AERIAL_ESCAPE_BY_TIME: what the drone needs to get away from a wall inside its body volume, asked for by time.
  void stuckTick(const ros::TimerEvent&) {
    StuckInput in;const ros::Time now=ros::Time::now();in.now=now.toSec();Vec body=Vec::Zero();double yaw=0.;
    {
      std::lock_guard<std::mutex> f(flight_mutex_);
      in.known=flight_.have_body&&flight_.dynamics_ready;in.active=flight_.active;
      in.held=!goal_flown_.load()||flight_.external_hold||(rf_hold_seen_.load()&&agl_recovery_rf_hold_.load());
      in.at_rest=flight_.velocity.norm()<=arrival_speed_;body=flight_.body;yaw=flight_.measured_yaw;
    }
    {
      std::lock_guard<std::mutex> m(map_mutex_);
      in.known=in.known&&ready();
      in.blocked=in.known&&map_->bodyCollisionState(body)!=ObservedMap::FREE;
    }
    std::unique_lock<std::mutex> goal(goal_mutex_,std::try_to_lock);   // a goal is being planned: the next tick
    in.due=goal.owns_lock()&&(rim_attempt_.isZero()||now<rim_attempt_||(now-rim_attempt_).toSec()>=rim_period_);
    StuckOutput out;std::string last;
    {std::lock_guard<std::mutex> w(stuck_mutex_);out=stuck_watch_.step(in);last=stuck_watch_.lastReason();}
    if(out.attempt)rim_attempt_=now;
    if(goal.owns_lock())goal.unlock();
    if(out.begin||out.end) {
      std::ostringstream s;s<<std::setprecision(6)<<"body="<<body.transpose();
      double depth=0.;
      if(out.begin){std::lock_guard<std::mutex> m(map_mutex_);depth=PlanRimEscape(*map_,body,map_->center().z(),rim_max_depth_,rim_max_length_,rim_beyond_).depth;}
      if(out.begin)s<<";depth="<<depth<<";attempts="<<out.attempts<<";last_reason="<<last;
      else s<<";duration="<<out.duration;
      event(out.begin?"stuck":"stuck_end",s.str());
      std_msgs::Bool said;said.data=out.begin;stuck_pub_.publish(said);
    }
    if(!out.attempt)return;
    geometry_msgs::PoseStamped away;away.header.frame_id=frame_;away.header.stamp=now;
    away.pose.position=point(body);away.pose.orientation=quaternion(yaw);
    acceptGoal(away,true,true,true,true);
  }
  void recoveryAudit(const std_msgs::StringConstPtr& msg) {
    if(!agl_recovery_enabled_ || agl_recovery_rf_hold_.load() ||
       msg->data.find("\"event\":\"published_waypoint\"")==std::string::npos ||
       msg->data.find("\"reason\":\"aerial_no_observed_route_hover\"")==std::string::npos ||
       msg->data.find("\"branch\":\"actual\"")==std::string::npos)return;
    geometry_msgs::PoseStamped recovery;
    recovery.header.frame_id=frame_;recovery.header.stamp=ros::Time::now();
    {
      std::lock_guard<std::mutex> f(flight_mutex_);
      if(!flight_.have_body||flight_.external_hold||flight_.active||!flight_.dynamics_ready||
         flight_.state!="OBSERVED")return;
      recovery.pose.position=point(flight_.body);
      recovery.pose.orientation=quaternion(flight_.measured_yaw);
    }
    acceptGoal(recovery,true,true);
  }
  void waypoint(const geometry_msgs::PointStampedConstPtr& msg) {
    goal_seen_.store(true);
    geometry_msgs::PoseStamped g;g.header=msg->header;g.pose.position=msg->point;
    {std::lock_guard<std::mutex> f(flight_mutex_);Vec d=vec(msg->point)-flight_.body;g.pose.orientation=quaternion(d.head<2>().norm()>.1?std::atan2(d.y(),d.x()):flight_.yaw);}
    acceptGoal(g,true,false);
  }
  void goal(const geometry_msgs::PoseStampedConstPtr& msg){goal_seen_.store(true);acceptGoal(*msg,false,false);}
  // rim (with both flags): the rim escape (rim_escape.h), under the same rest, hold and logging rules as the climb.
  // below_band (with agl_recovery): the below-band climb. The same checked vertical ascent as the minimum-AGL
  // recovery, with its own permitted deficit, from a hold as well, and with every refusal logged. descend (with both):
  // the same downward, from above the height range.
  void acceptGoal(const geometry_msgs::PoseStamped& msg,bool defer_while_flying,bool agl_recovery,bool below_band=false,bool rim=false,bool descend=false) {
    const ros::Time callback_stamp=ros::Time::now();
    const ros::WallTime callback_wall=ros::WallTime::now();
    // Goal search and smoothing run against an immutable observation snapshot.
    // They must not block incoming scans, the command loop, or path queries.
    std::unique_lock<std::mutex> goal_lock(goal_mutex_);
    Vec target=vec(msg.pose.position);
    bool retarget=false;
    const double recovery_deficit=descend?kAnyExcess:below_band?below_band_max_deficit_:agl_recovery_maximum_deficit_;
    // Flown from rest in a straight line, and planned again at the same place if need be.
    const bool straight=rim||(below_band&&config_.nearby_ground);
    // The RF arrival hold stops a recovery ascent. Its flag starts true and is cleared by the first message; a
    // below-band climb must not wait for ever where nobody publishes it, so there only a received hold counts.
    const auto rf_blocks=[&]{return agl_recovery_rf_hold_.load()&&(!below_band||rf_hold_seen_.load());};
    const auto climb_refused=[&](const std::string& why,bool moved=false){
      if(!below_band)return;
      event(rim?"rim_escape_refused":descend?"above_band_descent_refused":"below_band_climb_refused",why);
      if(!rim&&moved)height_watch_.moved();
      if(rim&&escape_by_time_){std::lock_guard<std::mutex> w(stuck_mutex_);stuck_watch_.refused(why);}
    };
    {
      std::lock_guard<std::mutex> f(flight_mutex_);
      if(!flight_.have_body||flight_.external_hold)return;
      // Planner waypoints are refreshed frequently. Keep the current checked
      // flight until arrival, a safety stop, or a supervisor authorization
      // change; the next freshly published waypoint is then reconsidered.
      // flight_mode continuous: a waypoint that is not the flown goal is taken in flight.
      if(defer_while_flying&&flight_.active) {
        if(below_band){climb_refused("flight_active");return;}   // never a hand-over in flight
        if(!continuous_||flight_.agl_recovery||handover_.valid||(target-flight_.requested_goal).norm()<.20)return;
        retarget=true;
      }
      if(!agl_recovery&&(target-flight_.requested_goal).norm()<.20&&
         (flight_.active||flight_.state=="ARRIVED"||
          (flight_.state=="OBSERVED"&&(flight_.body-flight_.goal).norm()<.20)))return;
    }
    if(retarget){retargetGoal(msg,target);return;}
    const auto began=ros::WallTime::now();
    auto planning=recentGoalSnapshot(msg.header.frame_id);
    const bool reused=bool(planning);
    if(!planning)planning=snapshot(0,msg.header.frame_id);
    const double snapshot_ms=(ros::WallTime::now()-began).toSec()*1000;
    if(!planning){event("goal_rejected","map_or_origin_not_ready");return;}
    Vec start,velocity,acceleration;double yaw;uint64_t id,epoch;
    const std_msgs::Header goal_origin=planning->origin;
    Vec recovery_start=Vec::Zero();
    if(agl_recovery) {
      {
        std::lock_guard<std::mutex> f(flight_mutex_);
        if(!flight_.have_body||flight_.external_hold||flight_.active||rf_blocks()||!flight_.dynamics_ready||
           (!below_band&&flight_.state!="OBSERVED")) {
          climb_refused(std::string("not_at_rest_or_held;external_hold=")+(flight_.external_hold?"1":"0")+
                        ";active="+(flight_.active?"1":"0")+";rf_arrival_hold="+(rf_blocks()?"1":"0")+
                        ";dynamics_ready="+(flight_.dynamics_ready?"1":"0"),true);
          return;
        }
        recovery_start=flight_.body;
      }
      // This returns false for unknown space, an occupied swept body, absent
      // ground, a large violation, or a destination outside the normal band.
      if(!below_band) {
        if(!AglRecoveryTarget(*planning->map,recovery_start,agl_recovery_maximum_deficit_,
                              agl_recovery_clearance_,target))return;
      } else if(rim) {
        const RimEscape plan=PlanRimEscape(*planning->map,recovery_start,planning->map->center().z(),rim_max_depth_,rim_max_length_,rim_beyond_);
        std::ostringstream numbers;numbers<<std::setprecision(6)<<"body="<<recovery_start.transpose()<<";depth="<<plan.depth
          <<";occupied="<<plan.occupied<<";unknown="<<plan.unknown<<";length="<<plan.length<<";target="<<plan.target.transpose();
        if(!plan.offered){climb_refused(std::string(plan.why)+";"+numbers.str()+";collision={"+planning->map->bodyCollisionDiagnostic(recovery_start)+"}");return;}
        target=plan.target;
        event("rim_escape_attempt",numbers.str());
      } else {
        const BelowBandClimb plan=PlanBelowBandClimb(*planning->map,recovery_start,recovery_deficit,agl_recovery_clearance_,descend);
        std::ostringstream numbers;numbers<<std::setprecision(6)<<"body_z="<<recovery_start.z()<<";ground_z="<<plan.ground_z
          <<";agl="<<plan.agl<<";min_agl="<<planning->map->config().min_agl<<";deficit="<<plan.deficit
          <<";max_deficit="<<recovery_deficit<<";target_z="<<plan.target.z();
        if(config_.nearby_ground) {
          const HeightRange range=planning->map->heightRange(recovery_start);
          numbers<<";range="<<range.low()<<".."<<range.high()<<";over_top="<<range.over_top<<";surface_below="<<range.below;
        }
        if(!plan.offered){climb_refused(std::string(plan.why)+";"+numbers.str()+";collision={"+planning->map->bodyCollisionDiagnostic(recovery_start)+"}");return;}
        target=plan.target;
        event(descend?"above_band_descent_attempt":"below_band_climb_attempt",numbers.str());
      }
    }
    {
      if(msg.header.frame_id!=frame_||msg.header.stamp<goal_origin.stamp){event("goal_rejected","frame_or_epoch_mismatch");return;}
      std::lock_guard<std::mutex> f(flight_mutex_);
      if(!flight_.have_body||flight_.external_hold)return;
      if(agl_recovery&&(flight_.active||rf_blocks()||(!below_band&&flight_.state!="OBSERVED")||
                        (flight_.body-recovery_start).norm()>.005)){climb_refused("body_moved_or_held_before_start",true);return;}
      if(!flight_.dynamics_ready){flight_.state="HOLD";flight_.reason="derivative_history_unavailable";return;}
      // A repeated command for an active or already observed flight is not a
      // new goal. If the body has since moved away, accept it as a new flight.
      if(!straight&&(target-flight_.requested_goal).norm()<.20&&
         (flight_.active||flight_.state=="ARRIVED"||
          (flight_.state=="OBSERVED"&&(flight_.body-flight_.goal).norm()<.20)))return;
      start=flight_.body;velocity=flight_.velocity;acceleration=flight_.acceleration;yaw=flight_.measured_yaw;
      if(straight){
        if(velocity.norm()>arrival_speed_){climb_refused("not_at_rest",true);return;}
        velocity.setZero();acceleration.setZero();   // a straight line from rest: hover jitter must not bend it toward the voxel
      }
      flight_.requested_goal=target;flight_.goal=target;id=++flight_.goal_id;epoch=flight_.control_epoch;
    }
    event("goal_received",rim?"rim_escape":descend?"above_band_descent":below_band?"below_band_climb":agl_recovery?"checked_min_agl_recovery":"tare_selected_body_viewpoint",id);
    {
      std::ostringstream timing;timing<<std::setprecision(17)<<"source_stamp="<<msg.header.stamp.toSec()
        <<";callback_stamp="<<callback_stamp.toSec()<<";callback_wall="<<callback_wall.toSec();
      event("goal_input_timing",timing.str(),id);
    }
    if(!straight&&(target-start).norm()<.12){stopFlightIfCurrent(id,epoch,"selected_goal_is_current_position");return;}
    std::vector<Vec> pts;std::string reason,detail;
    std::optional<GroundFollowingProfile> surface;
    env_->sdf_map_.reset(new fast_planner::SDFMap(planning->map.get()));
    const PathHeights heights=agl_recovery?PathHeights(planning->map->center().z()):pathHeights(*planning->map,start);
    if(heights.exception()) {
      std::ostringstream s;s<<std::setprecision(6)<<"body_z="<<start.z()<<";too_low="<<heights.under<<";too_high="<<heights.over;
      if(velocity.norm()>arrival_speed_){stopFlightIfCurrent(id,epoch,"way_out_not_at_rest");event("goal_rejected","way_out_not_at_rest;"+s.str(),id);return;}
      velocity.setZero();acceleration.setZero();   // from rest as well: it starts where every centimetre counts
      event("height_way_out",s.str(),id);
    }
    if(agl_recovery) {
      pts={start,target};reason=rim?"rim_escape":descend?"above_band_vertical_descent":"min_agl_vertical_recovery";
    } else if(!observedPath(*planning->map,&astar_,start,target,heights,true,pts,reason,&surface)){
      stopFlightIfCurrent(id,epoch,reason);event("goal_rejected",reason,id);
      if(reason=="start_not_observed_body_free_or_agl") {
        event("body_collision_detail",planning->map->bodyCollisionDiagnostic(start),id);
        // SKID_AERIAL_BELOW_BAND_CLIMB: this refusal is the trigger. At most one attempt per period; an attempt
        // that is refused costs nothing but its log line.
        const ros::Time now=ros::Time::now();
        // SKID_AERIAL_RIM_ESCAPE: the same trigger, for a body volume that is not observed free.
        if(rim_escape_&&planning->map->bodyCollisionState(start)!=ObservedMap::FREE) {
          if(rim_attempt_.isZero()||now<rim_attempt_||(now-rim_attempt_).toSec()>=rim_period_) {
            rim_attempt_=now;
            geometry_msgs::PoseStamped away;away.header.frame_id=frame_;away.header.stamp=now;
            away.pose.position=point(start);away.pose.orientation=quaternion(yaw);
            goal_lock.unlock();
            acceptGoal(away,true,true,true,true);
          }
        } else if(below_band_climb_&&!config_.nearby_ground&&(below_band_attempt_.isZero()||now<below_band_attempt_||
                               (now-below_band_attempt_).toSec()>=below_band_period_)) {
          below_band_attempt_=now;
          geometry_msgs::PoseStamped climb;climb.header.frame_id=frame_;climb.header.stamp=now;
          climb.pose.position=point(start);climb.pose.orientation=quaternion(yaw);
          goal_lock.unlock();
          acceptGoal(climb,true,true,true);
        }
      }
      return;
    }
    if(velocity.norm()>max_speed_*1.05||acceleration.norm()>max_acc_*1.1){stopFlightIfCurrent(id,epoch,"initial_measured_dynamics_outside_limits");event("replan_required","initial_measured_dynamics_outside_limits",id);climb_refused("initial_measured_dynamics_outside_limits");return;}
    event("geometric_route_selected",reason,id);
    double goal_yaw=yawOf(quat(msg.pose.orientation)),yaw_delta=wrap(goal_yaw-yaw);
    const double length=fast_planner::Astar::pathLength(pts);
    fast_planner::PolynomialTraj traj;double duration=0;bool valid=false;
    // flight_mode continuous: the same polynomial with the cruise time allocation (cruise_profile.h): the speed
    // limit is reached and kept between a smooth start and stop. Refused by the checks, the allocation below
    // (rest to rest per leg) is tried as before.
    if(continuous_&&!agl_recovery) {
      const double yaw_time=std::max(1.875*std::abs(yaw_delta)/max_yaw_rate_,std::sqrt(5.8*std::abs(yaw_delta)/max_yaw_acc_));
      std::string cruise_reason="no_cruise_polynomial_inside_limits",cruise_detail;
      for(auto& timed:cruise::MakeTrajectories(pts,velocity,acceleration,max_speed_,max_acc_,yaw_time,local_timing_)) {
        traj=timed.traj;duration=timed.duration;
        valid=trajectoryValid(*planning->map,traj,0,duration,cruise_reason,cruise_detail,surface,heights,true,false);
        if(valid)break;
      }
      event("time_allocation",valid?"cruise":"rest_to_rest_after_"+cruise_reason,id);
      if(!valid&&!cruise_detail.empty())event("cruise_validation_detail",cruise_detail,id);
    }
    // Original FUEL minimum-jerk polynomial with actual initial v/a. Try its
    // global smooth solution, then certified stop-at-waypoint C2 segments if
    // smoothing clips a corner. Never overwrite z after generating a curve.
    for(int fallback=0;fallback<2&&!valid;++fallback)for(int attempt=0;attempt<8&&!valid;++attempt) {
      Eigen::MatrixXd positions(pts.size(),3);Eigen::VectorXd times(pts.size()-1);
      const double scale=std::pow(1.3,attempt);
      for(size_t i=0;i<pts.size();++i)positions.row(i)=pts[i];
      for(size_t i=0;i+1<pts.size();++i) {
        double d=(pts[i+1]-pts[i]).norm();
        times[i]=scale*std::max({.8,2.0*d/max_speed_,std::sqrt(6*d/max_acc_)});
      }
      double yaw_time=std::max(1.875*std::abs(yaw_delta)/max_yaw_rate_,std::sqrt(5.8*std::abs(yaw_delta)/max_yaw_acc_));
      if(times.sum()<yaw_time)times*=yaw_time/times.sum();
      traj.reset();
      if(!fallback)fast_planner::PolynomialTraj::waypointsTraj(positions,velocity,Vec::Zero(),acceleration,Vec::Zero(),times,traj);
      else {
        for(size_t i=0;i+1<pts.size();++i) {
          Eigen::MatrixXd pair=positions.middleRows(i,2);Eigen::VectorXd time(1);time[0]=times[i];
          fast_planner::PolynomialTraj leg;fast_planner::PolynomialTraj::waypointsTraj(pair,i==0?velocity:Vec::Zero(),Vec::Zero(),i==0?acceleration:Vec::Zero(),Vec::Zero(),time,leg);
          traj.append(leg);
        }
      }
      duration=traj.getTotalTime();valid=trajectoryValid(*planning->map,traj,0,duration,reason,detail,surface,heights,true,agl_recovery,0.,recovery_deficit,rim?rim_max_depth_:-1.,descend);
      if(!valid&&reason=="swept_collision_unknown_or_agl"&&fallback==0)break;
    }
    if(!valid){stopFlightIfCurrent(id,epoch,"trajectory_"+reason);event("replan_required","trajectory_"+reason,id);event("trajectory_validation_detail",detail,id);climb_refused("trajectory_"+reason);return;}
    const auto recheck_started=ros::WallTime::now();
    ros::WallTime recheck_acquired;
    {
      // An origin/hold change or a moved start invalidates the calculation.
      // Check the complete actual polynomial on the latest live map before
      // committing it; the scan callback continues its execution rechecks.
      std::lock_guard<std::mutex> m(map_mutex_);
      recheck_acquired=ros::WallTime::now();
      if(!ready()||origin_.seq!=goal_origin.seq||origin_.stamp!=goal_origin.stamp||
         planning->shared_terrain_revision!=shared_terrain_revision_)return;
      {
        std::lock_guard<std::mutex> f(flight_mutex_);
        if(flight_.external_hold||(agl_recovery&&rf_blocks())||flight_.goal_id!=id||flight_.control_epoch!=epoch||!flight_.dynamics_ready)return;
        if((flight_.body-start).norm()>.20){
          ++flight_.control_epoch;flight_.active=false;flight_.hold=flight_.body;flight_.state="HOLD";flight_.reason="body_moved_during_goal_planning";
          event("replan_required",flight_.reason,id);return;
        }
      }
      if(!trajectoryValid(*map_,traj,0,duration,reason,detail,surface,heights,true,agl_recovery,planning_clearance_margin_,recovery_deficit,rim?rim_max_depth_:-1.,descend)){
        stopFlightIfCurrent(id,epoch,"latest_map_trajectory_"+reason);
        event("replan_required","latest_map_trajectory_"+reason,id);event("trajectory_validation_detail",detail,id);climb_refused("latest_map_trajectory_"+reason);return;
      }
      std::lock_guard<std::mutex> f(flight_mutex_);
      if(flight_.external_hold||(agl_recovery&&rf_blocks())||flight_.goal_id!=id||flight_.control_epoch!=epoch||!flight_.dynamics_ready)return;
      if((flight_.body-start).norm()>.20){
        ++flight_.control_epoch;flight_.active=false;flight_.hold=flight_.body;flight_.state="HOLD";flight_.reason="body_moved_during_goal_planning";
        event("replan_required",flight_.reason,id);return;
      }
      flight_.trajectory=traj;flight_.surface=surface;flight_.heights=heights;flight_.start=ros::Time::now();flight_.duration=duration;flight_.yaw_start=yaw;flight_.yaw_delta=yaw_delta;flight_.active=true;flight_.agl_recovery=agl_recovery;flight_.below_band=below_band;flight_.descend=descend;flight_.recovery_deficit=agl_recovery?recovery_deficit:-1.;flight_.rim_depth=rim?rim_max_depth_:-1.;flight_.state="FLYING";flight_.reason=rim?"validated_rim_escape":descend?"validated_above_band_descent":below_band?"validated_below_band_climb":heights.exception()?"validated_height_way_out":agl_recovery?"validated_min_agl_recovery":"validated_fuel_trajectory";flight_.arrival=ros::Time();
      flight_.yaw_rate0=0;flight_.yaw_acc0=0;
      if(!agl_recovery)goal_flown_.store(true);
      // Announce the goal before the 50 Hz command timer can publish its
      // first trajectory sample, so tracker timing can be matched by ID.
      event("trajectory_activated","first_setpoint_pending",id);
      if(rim)event("rim_escape_started","length="+std::to_string((target-start).norm())+";duration="+std::to_string(duration),id);
      else if(below_band){std::ostringstream s;s<<std::setprecision(6)<<"from_z="<<start.z()<<";to_z="<<target.z()<<";duration="<<duration;event(descend?"above_band_descent_started":"below_band_climb_started",s.str(),id);}
    }
    path_pub_.publish(pathMsg(pts,planning->stamp));
    std::vector<Vec> samples;for(double t=0;t<duration;t+=.05)samples.push_back(traj.evaluate(t,0));samples.push_back(target);trajectory_pub_.publish(pathMsg(samples,planning->stamp));
    ROS_INFO_STREAM("aerial goal id="<<id<<" snapshot_reused="<<reused<<" snapshot_ms="<<snapshot_ms<<" plan_ms="<<(recheck_started-began).toSec()*1000-snapshot_ms<<" latest_map_lock_ms="<<(recheck_acquired-recheck_started).toSec()*1000<<" latest_map_recheck_ms="<<(ros::WallTime::now()-recheck_acquired).toSec()*1000);
    event("trajectory_command_started","length="+std::to_string(length)+"_duration="+std::to_string(duration),id);
  }
  // flight_mode continuous: a new goal while a trajectory is flown (the caller holds goal_mutex_). The new
  // trajectory starts on the flown one, retarget_lead ahead: position, velocity and acceleration of the flown
  // polynomial at that time, the heading with its rate. It is planned and checked like any goal, against the
  // snapshot and against the latest map, and takes over at that time in command(). The flight state is not
  // touched before that. Refused for any reason, the flown trajectory stays: it ends at rest at its own goal,
  // and the waypoint is then taken from there as before.
  void retargetGoal(const geometry_msgs::PoseStamped& msg,const Vec& target) {
    const ros::WallTime began=ros::WallTime::now();
    {
      // A refused goal is not planned again at the rate the waypoint is repeated.
      const ros::Time now=ros::Time::now();
      if(!refused_stamp_.isZero()&&now>=refused_stamp_&&(now-refused_stamp_).toSec()<retarget_lead_&&
         (target-refused_target_).norm()<.20)return;
    }
    auto refuse=[&](const std::string& why,uint64_t id) {
      refused_target_=target;refused_stamp_=ros::Time::now();event("retarget_refused",why,id);
    };
    auto planning=recentGoalSnapshot(msg.header.frame_id);
    if(!planning)planning=snapshot(0,msg.header.frame_id);
    if(!planning)return;
    if(msg.header.frame_id!=frame_||msg.header.stamp<planning->origin.stamp)return;
    fast_planner::PolynomialTraj flown;ros::Time flown_start;
    double flown_duration=0,flown_yaw=0,flown_yaw_delta=0,flown_yaw_rate=0,flown_yaw_acc=0;uint64_t id=0,epoch=0;
    {
      std::lock_guard<std::mutex> f(flight_mutex_);
      if(!flight_.active||flight_.external_hold||flight_.agl_recovery||!flight_.dynamics_ready||handover_.valid)return;
      flown=flight_.trajectory;flown_start=flight_.start;flown_duration=flight_.duration;
      flown_yaw=flight_.yaw_start;flown_yaw_delta=flight_.yaw_delta;flown_yaw_rate=flight_.yaw_rate0;flown_yaw_acc=flight_.yaw_acc0;
      id=flight_.goal_id;epoch=flight_.control_epoch;
    }
    const ros::Time time=ros::Time::now()+ros::Duration(retarget_lead_);
    const double at=(time-flown_start).toSec();
    // The flown trajectory ends before the hand-over: the waypoint is taken after the arrival.
    if(at<0.||at>=flown_duration)return;
    const Vec start=flown.evaluate(at,0),velocity=flown.evaluate(at,1),acceleration=flown.evaluate(at,2);
    double yaw=0,yaw_rate=0,yaw_acc=0;
    yawSample(flown_yaw,flown_yaw_delta,flown_yaw_rate,flown_yaw_acc,flown_duration,at,yaw,yaw_rate,yaw_acc);
    std::vector<Vec> pts;std::string reason,detail;
    std::optional<GroundFollowingProfile> surface;
    env_->sdf_map_.reset(new fast_planner::SDFMap(planning->map.get()));
    const PathHeights heights(planning->map->center().z());
    if(!observedPath(*planning->map,&astar_,start,target,heights,true,pts,reason,&surface)){refuse(reason,id);return;}
    const Vec heading=target-start;
    const double goal_yaw=heading.head<2>().norm()>.1?std::atan2(heading.y(),heading.x()):yawOf(quat(msg.pose.orientation));
    const double yaw_delta=wrap(goal_yaw-yaw);
    fast_planner::PolynomialTraj traj;double duration=0;bool valid=false;
    double minimum=std::max(1.875*std::abs(yaw_delta)/max_yaw_rate_,std::sqrt(5.8*std::abs(yaw_delta)/max_yaw_acc_));
    valid=cruise::PlanInFlight([&](double at_least){return cruise::MakeTrajectories(pts,velocity,acceleration,max_speed_,max_acc_,at_least,local_timing_);},
      // The heading starts with the rate it has: its rate and acceleration over the flight stay inside their
      // limits, or the flight is given more time.
      [&](double whole) {
        double peak_rate=0,peak_acc=0;
        for(double t=0;t<=whole;t+=.05) {
          double y,r,a;yawSample(yaw,yaw_delta,yaw_rate,yaw_acc,whole,t,y,r,a);
          peak_rate=std::max(peak_rate,std::abs(r));peak_acc=std::max(peak_acc,std::abs(a));
        }
        return peak_rate<=max_yaw_rate_*1.001&&peak_acc<=max_yaw_acc_*1.001;
      },
      [&](fast_planner::PolynomialTraj& candidate,double whole){return trajectoryValid(*planning->map,candidate,0,whole,reason,detail,surface,heights,true,false);},
      minimum,traj,duration,reason);
    if(!valid){refuse("trajectory_"+reason,id);if(!detail.empty())event("trajectory_validation_detail",detail,id);return;}
    {
      std::lock_guard<std::mutex> m(map_mutex_);
      if(!ready()||origin_.seq!=planning->origin.seq||origin_.stamp!=planning->origin.stamp||
         planning->shared_terrain_revision!=shared_terrain_revision_)return;
      if(!trajectoryValid(*map_,traj,0,duration,reason,detail,surface,heights,true,false,planning_clearance_margin_)) {
        refuse("latest_map_trajectory_"+reason,id);event("trajectory_validation_detail",detail,id);return;
      }
      std::lock_guard<std::mutex> f(flight_mutex_);
      if(!flight_.active||flight_.external_hold||flight_.goal_id!=id||flight_.control_epoch!=epoch||!flight_.dynamics_ready)return;
      if(ros::Time::now()>=time){refuse("planned_after_the_handover",id);return;}
      handover_.trajectory=traj;handover_.surface=surface;handover_.time=time;handover_.duration=duration;
      handover_.yaw_start=yaw;handover_.yaw_delta=yaw_delta;handover_.yaw_rate0=yaw_rate;handover_.yaw_acc0=yaw_acc;
      handover_.heights=heights;handover_.goal=target;handover_.goal_id=id;handover_.control_epoch=epoch;
      handover_.valid=true;
    }
    path_pub_.publish(pathMsg(pts,planning->stamp));
    std::vector<Vec> samples;for(double t=0;t<duration;t+=.05)samples.push_back(traj.evaluate(t,0));samples.push_back(target);trajectory_pub_.publish(pathMsg(samples,planning->stamp));
    std::ostringstream s;s<<"length="<<fast_planner::Astar::pathLength(pts)<<"_duration="<<duration<<"_speed="<<velocity.norm()
      <<"_flown_left="<<flown_duration-at<<"_plan_ms="<<(ros::WallTime::now()-began).toSec()*1000;
    event("retarget_planned",s.str(),id);
  }
  void hold(const std_msgs::Int8ConstPtr& msg) {
    std::lock_guard<std::mutex> f(flight_mutex_);
    if(msg->data){if(!flight_.external_hold||flight_.active){++flight_.control_epoch;flight_.hold=flight_.body;}flight_.active=false;flight_.state="HOLD";flight_.reason="external_stop_hover";}
    flight_.external_hold=msg->data!=0;
  }
  void command(const ros::TimerEvent&) {
    std::lock_guard<std::mutex> f(flight_mutex_);
    if(!flight_.have_body)return;
    Vec p=flight_.hold,v=Vec::Zero(),a=Vec::Zero();double yaw=flight_.yaw,rate=0,accel=0;
    if((ros::Time::now()-flight_.last_scan).toSec()>map_timeout_) {
      if(flight_.active){++flight_.control_epoch;flight_.hold=flight_.body;p=flight_.hold;flight_.active=false;flight_.state="HOLD";flight_.reason="stale_mid360_scan";}
    }
    if(handover_.valid) {
      // The flight the new trajectory continues has ended or was stopped: it is dropped. Otherwise it takes
      // over at its time: it starts with the state the flown one has there.
      if(!flight_.active||flight_.goal_id!=handover_.goal_id||flight_.control_epoch!=handover_.control_epoch)handover_.valid=false;
      else if(ros::Time::now()>=handover_.time) {
        flight_.trajectory=handover_.trajectory;flight_.surface=handover_.surface;flight_.heights=handover_.heights;
        flight_.start=handover_.time;flight_.duration=handover_.duration;
        flight_.yaw_start=handover_.yaw_start;flight_.yaw_delta=handover_.yaw_delta;flight_.yaw_rate0=handover_.yaw_rate0;flight_.yaw_acc0=handover_.yaw_acc0;
        flight_.requested_goal=handover_.goal;flight_.goal=handover_.goal;++flight_.goal_id;
        flight_.reason="validated_fuel_trajectory_taken_in_flight";flight_.arrival=ros::Time();
        handover_.valid=false;
        event("trajectory_retargeted","in_flight",flight_.goal_id);
      }
    }
    if(flight_.active) {
      double t=std::max(0.,std::min(flight_.duration,(ros::Time::now()-flight_.start).toSec()));
      p=flight_.trajectory.evaluate(t,0);v=flight_.trajectory.evaluate(t,1);a=flight_.trajectory.evaluate(t,2);
      yawSample(flight_.yaw_start,flight_.yaw_delta,flight_.yaw_rate0,flight_.yaw_acc0,flight_.duration,t,yaw,rate,accel);
      if(t>=flight_.duration){v.setZero();a.setZero();rate=0;accel=0;}
      if((ros::Time::now()-flight_.start).toSec()>flight_.duration+5.) {
        ++flight_.control_epoch;flight_.active=false;flight_.hold=flight_.body;flight_.state="HOLD";flight_.reason="arrival_timeout_replan";
        p=flight_.hold;v.setZero();a.setZero();rate=0;accel=0;
      }
      flight_.yaw=yaw;
    }
    trajectory_msgs::MultiDOFJointTrajectory out;out.header.frame_id=frame_;out.header.stamp=ros::Time::now();out.joint_names.push_back("drone_body");out.points.resize(1);
    auto& q=out.points[0];q.transforms.resize(1);q.velocities.resize(1);q.accelerations.resize(1);
    q.transforms[0].translation=vector(p);q.transforms[0].rotation=quaternion(yaw);q.velocities[0].linear=vector(v);q.velocities[0].angular.z=rate;q.accelerations[0].linear=vector(a);q.accelerations[0].angular.z=accel;
    setpoint_pub_.publish(out);
  }
  void cloudPublish(const std::vector<Vec>& points,const ros::Publisher& pub,const std::shared_ptr<Snapshot>& view) {
    pcl::PointCloud<pcl::PointXYZI> cloud;cloud.reserve(points.size());for(auto&p:points){pcl::PointXYZI q;q.x=p.x();q.y=p.y();q.z=p.z();q.intensity=0;cloud.push_back(q);}
    sensor_msgs::PointCloud2 msg;pcl::toROSMsg(cloud,msg);msg.header.frame_id=frame_;msg.header.stamp=view->stamp;
    // Do not publish a cloud from an old origin/approved transform after a
    // reset that occurred while the immutable snapshot was being processed.
    std::lock_guard<std::mutex> m(map_mutex_);
    if(!origin_valid_||view->origin.seq!=origin_.seq||view->origin.stamp!=origin_.stamp||
       view->shared_terrain_revision!=shared_terrain_revision_)return;
    pub.publish(msg);
  }
  void status(const ros::TimerEvent&) {
    std::unique_lock<std::mutex> status_lock(status_mutex_,std::try_to_lock);
    if(!status_lock.owns_lock())return;
    {
      std::lock_guard<std::mutex> m(map_mutex_);AerialStatus s;s.header.frame_id=frame_;s.header.stamp=ros::Time::now();s.map_revision=map_->revision();s.origin_epoch=origin_.seq;s.origin_source_stamp=origin_.stamp;
      {
        std::lock_guard<std::mutex> f(flight_mutex_);s.goal_id=flight_.goal_id;s.state=flight_.state;s.reason=flight_.reason;s.body_position=point(flight_.body);s.requested_goal=point(flight_.requested_goal);s.selected_goal=point(flight_.goal);s.body_velocity=vector(flight_.velocity);s.arrival_stamp=flight_.arrival;
      }
      const auto height=map_->heightReference(vec(s.body_position));s.height_mode=height.mode;s.reference_height=height.z;
      s.body_state=map_->bodyState(vec(s.body_position));s.map_ready=ready();auto g=map_->ground(vec(s.body_position));s.ground_known=g.known;s.ground_height=g.z;s.ground_confidence=g.confidence;s.agl=s.body_position.z-g.z;s.nominal_agl=config_.nominal_agl;s.last_scan_stamp=last_mid_scan_;s.integrated_scans=scans_;
      s.nearby_ground=config_.nearby_ground;
      if(config_.nearby_ground) {
        const Vec body=vec(s.body_position);const HeightRange range=map_->heightRange(body);
        s.body_volume_state=map_->bodyCollisionState(body);
        s.range_known=range.known;s.range_ground=range.ground;s.over_top=range.over_top;
        s.lowest_body_height=range.known?range.low():range.ground;s.highest_body_height=range.known?range.high():range.ground;
      }
      if(s.map_ready && s.body_state!=ObservedMap::FREE)
        ROS_WARN_THROTTLE(5., "aerial body state=%u %s", static_cast<unsigned>(s.body_state),
                          map_->bodyCollisionDiagnostic(vec(s.body_position)).c_str());
      s.lower_scan_stamp=scan_stamps_[0];s.upper_scan_stamp=scan_stamps_[1];s.lower_integrated_scans=scan_counts_[0];s.upper_integrated_scans=scan_counts_[1];status_pub_.publish(s);
      if(diagnostic_pub_.getNumSubscribers()) {std_msgs::String d;d.data="body{"+map_->groundDiagnostic(vec(s.body_position))+"};goal{"+map_->groundDiagnostic(vec(s.selected_goal))+"}";diagnostic_pub_.publish(d);}
    }
    // Frontier extraction can traverse the whole voxel map. Do not hold up
    // scan integration, goal acceptance or snapshots while publishing it.
    if(occupied_pub_.getNumSubscribers()||free_pub_.getNumSubscribers()||
       ground_pub_.getNumSubscribers()||frontier_pub_.getNumSubscribers()) {
      auto view=snapshot(0,frame_);
      if(!view)return;
      if(occupied_pub_.getNumSubscribers())cloudPublish(view->map->occupiedPoints(),occupied_pub_,view);
      if(free_pub_.getNumSubscribers())cloudPublish(view->map->freePoints(),free_pub_,view);
      if(ground_pub_.getNumSubscribers())cloudPublish(view->map->groundPoints(),ground_pub_,view);
      if(frontier_pub_.getNumSubscribers())cloudPublish(view->map->frontierPoints(),frontier_pub_,view);
    }
  }
};
}
int main(int argc,char**argv){ros::init(argc,argv,"aerial_navigation");skid_aerial::AerialNavigation node;ros::AsyncSpinner spinner(3);spinner.start();ros::waitForShutdown();return 0;}
