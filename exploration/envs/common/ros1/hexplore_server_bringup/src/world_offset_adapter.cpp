#include <algorithm>
#include <cmath>
#include <exception>
#include <memory>
#include <string>

#include <gazebo_msgs/ModelStates.h>
#include <geometry_msgs/TransformStamped.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <pcl_ros/transforms.h>
#include <ros/ros.h>
#include <hexplore_merge/PoseReferenceStatus.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2_ros/transform_broadcaster.h>

#include "hexplore_server_bringup/pose_reference_transform.hpp"

namespace {

using hexplore_server_bringup::PoseReferenceConfig;
using hexplore_server_bringup::PoseReferenceMode;
using hexplore_server_bringup::PoseReferenceTransform;

bool Finite(double value) { return std::isfinite(value); }

bool FinitePoint(const geometry_msgs::Point& value) {
  return Finite(value.x) && Finite(value.y) && Finite(value.z);
}

bool FiniteQuaternion(const geometry_msgs::Quaternion& value) {
  return Finite(value.x) && Finite(value.y) && Finite(value.z) &&
         Finite(value.w);
}

geometry_msgs::Quaternion QuaternionMessage(tf2::Quaternion value) {
  value.normalize();
  geometry_msgs::Quaternion output;
  output.x = value.x();
  output.y = value.y();
  output.z = value.z();
  output.w = value.w();
  return output;
}

geometry_msgs::Vector3 VectorMessage(const tf2::Vector3& value) {
  geometry_msgs::Vector3 output;
  output.x = value.x();
  output.y = value.y();
  output.z = value.z();
  return output;
}

template <typename Value>
void AliasedParam(const ros::NodeHandle& private_node,
                  const std::string& preferred_name,
                  const std::string& legacy_name, Value* value) {
  if (!private_node.getParam(preferred_name, *value)) {
    private_node.param(legacy_name, *value, *value);
  }
}

bool CloudXYZFinite(const sensor_msgs::PointCloud2& cloud) {
  try {
    sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x");
    sensor_msgs::PointCloud2ConstIterator<float> y(cloud, "y");
    sensor_msgs::PointCloud2ConstIterator<float> z(cloud, "z");
    for (; x != x.end(); ++x, ++y, ++z) {
      if (!Finite(*x) || !Finite(*y) || !Finite(*z)) return false;
    }
  } catch (const std::runtime_error&) {
    return false;
  }
  return true;
}

Eigen::Matrix4f Matrix(const tf2::Transform& transform) {
  Eigen::Matrix4f output = Eigen::Matrix4f::Identity();
  const tf2::Matrix3x3& rotation = transform.getBasis();
  for (int row = 0; row < 3; ++row) {
    for (int column = 0; column < 3; ++column) {
      output(row, column) = static_cast<float>(rotation[row][column]);
    }
    output(row, 3) = static_cast<float>(transform.getOrigin()[row]);
  }
  return output;
}

}  // namespace

class WorldOffsetAdapter {
 public:
  WorldOffsetAdapter() : private_node_("~") {
    PoseReferenceConfig config;
    private_node_.param<std::string>("robot_namespace", config.robot_namespace,
                                     "");
    config.robot_namespace =
        PoseReferenceTransform::CanonicalName(config.robot_namespace);
    if (config.robot_namespace.empty()) {
      throw std::invalid_argument("~robot_namespace must not be empty");
    }
    robot_namespace_ = config.robot_namespace;

    std::string mode_name = "global_known";
    private_node_.param<std::string>("pose_reference_mode", mode_name,
                                     mode_name);
    config.mode = PoseReferenceTransform::ParseMode(mode_name);
    mode_ = config.mode;

    std::string legacy_global_frame = "map";
    private_node_.param<std::string>("global_frame", legacy_global_frame,
                                     legacy_global_frame);
    config.global_map_frame = legacy_global_frame;
    private_node_.param<std::string>("global_map_frame",
                                     config.global_map_frame,
                                     config.global_map_frame);
    config.local_map_frame =
        PoseReferenceTransform::LocalMapFrameForNamespace(robot_namespace_);
    private_node_.param<std::string>("local_map_frame", config.local_map_frame,
                                     config.local_map_frame);
    private_node_.param<std::string>("sensor_frame", config.sensor_frame,
                                     robot_namespace_ + "/velodyne");
    private_node_.param<std::string>("base_frame", config.base_frame,
                                     robot_namespace_ + "/base_link");
    private_node_.param<std::string>("expected_odom_frame",
                                     config.expected_odom_frame, "map");
    private_node_.param<std::string>("expected_odom_child_frame",
                                     config.expected_odom_child_frame,
                                     "sensor");
    private_node_.param<std::string>("expected_cloud_frame",
                                     config.expected_cloud_frame, "map");
    private_node_.param<std::string>("expected_path_frame",
                                     expected_path_frame_, "vehicle");
    private_node_.param<std::string>("expected_free_paths_frame",
                                     expected_free_paths_frame_, "vehicle");
    if (!PoseReferenceTransform::IsCanonicalFrameName(expected_path_frame_) ||
        !PoseReferenceTransform::IsCanonicalFrameName(
            expected_free_paths_frame_)) {
      throw std::invalid_argument(
          "expected path frame IDs must be canonical tf2 names");
    }

    double initial_x = 0.0;
    double initial_y = 0.0;
    double initial_z = 0.0;
    double initial_yaw = 0.0;
    AliasedParam(private_node_, "global_initial_x", "initial_x", &initial_x);
    AliasedParam(private_node_, "global_initial_y", "initial_y", &initial_y);
    AliasedParam(private_node_, "global_initial_z", "initial_z", &initial_z);
    AliasedParam(private_node_, "global_initial_yaw", "initial_yaw",
                 &initial_yaw);
    if (!Finite(initial_x) || !Finite(initial_y) || !Finite(initial_z) ||
        !Finite(initial_yaw)) {
      throw std::invalid_argument("global initial pose must be finite");
    }
    tf2::Quaternion initial_rotation;
    initial_rotation.setRPY(0.0, 0.0, initial_yaw);
    initial_rotation.normalize();
    config.global_from_initial_base = tf2::Transform(
        initial_rotation, tf2::Vector3(initial_x, initial_y, initial_z));

    double sensor_x = 0.0;
    double sensor_y = 0.0;
    double sensor_z = 0.4877;
    double sensor_roll = 0.0;
    double sensor_pitch = 0.0;
    double sensor_yaw = 0.0;
    private_node_.param("sensor_offset_x", sensor_x, sensor_x);
    private_node_.param("sensor_offset_y", sensor_y, sensor_y);
    private_node_.param("sensor_offset_z", sensor_z, sensor_z);
    private_node_.param("sensor_offset_roll", sensor_roll, sensor_roll);
    private_node_.param("sensor_offset_pitch", sensor_pitch, sensor_pitch);
    private_node_.param("sensor_offset_yaw", sensor_yaw, sensor_yaw);
    if (!Finite(sensor_x) || !Finite(sensor_y) || !Finite(sensor_z) ||
        !Finite(sensor_roll) || !Finite(sensor_pitch) || !Finite(sensor_yaw)) {
      throw std::invalid_argument("sensor extrinsic must be finite");
    }
    tf2::Quaternion sensor_rotation;
    sensor_rotation.setRPY(sensor_roll, sensor_pitch, sensor_yaw);
    sensor_rotation.normalize();
    config.base_to_sensor = tf2::Transform(
        sensor_rotation, tf2::Vector3(sensor_x, sensor_y, sensor_z));

    int required_samples =
        static_cast<int>(config.local_origin.required_consecutive_samples);
    private_node_.param("local_origin/required_consecutive_samples",
                        required_samples, required_samples);
    if (required_samples <= 0) {
      throw std::invalid_argument(
          "local_origin/required_consecutive_samples must be positive");
    }
    config.local_origin.required_consecutive_samples =
        static_cast<std::size_t>(required_samples);
    private_node_.param("local_origin/minimum_stable_duration_s",
                        config.local_origin.minimum_stable_duration_s,
                        config.local_origin.minimum_stable_duration_s);
    private_node_.param("local_origin/maximum_position_spread_m",
                        config.local_origin.maximum_position_spread_m,
                        config.local_origin.maximum_position_spread_m);
    private_node_.param("local_origin/maximum_yaw_spread_rad",
                        config.local_origin.maximum_yaw_spread_rad,
                        config.local_origin.maximum_yaw_spread_rad);
    private_node_.param("local_origin/initialization_timeout_s",
                        config.local_origin.initialization_timeout_s,
                        config.local_origin.initialization_timeout_s);

    private_node_.param("local_origin/require_spawn_ready",
                        require_spawn_ready_, require_spawn_ready_);
    private_node_.param("local_origin/use_gazebo_velocity_gate",
                        use_gazebo_velocity_gate_,
                        use_gazebo_velocity_gate_);
    private_node_.param("local_origin/maximum_linear_speed_mps",
                        maximum_linear_speed_mps_,
                        maximum_linear_speed_mps_);
    private_node_.param("local_origin/maximum_angular_speed_radps",
                        maximum_angular_speed_radps_,
                        maximum_angular_speed_radps_);
    private_node_.param("local_origin/model_state_freshness_s",
                        model_state_freshness_s_, model_state_freshness_s_);
    if (!Finite(maximum_linear_speed_mps_) ||
        maximum_linear_speed_mps_ < 0.0 ||
        !Finite(maximum_angular_speed_radps_) ||
        maximum_angular_speed_radps_ < 0.0 ||
        !Finite(model_state_freshness_s_) || model_state_freshness_s_ <= 0.0) {
      throw std::invalid_argument("invalid Gazebo velocity-gate parameters");
    }

    private_node_.param<std::string>(
        "spawn_ready_param", spawn_ready_param_,
        "/sequential_scout_spawner/" + robot_namespace_ + "_ready");
    private_node_.param<std::string>("model_name", model_name_,
                                     robot_namespace_);
    private_node_.param<std::string>("model_states_topic", model_states_topic_,
                                     "/gazebo/model_states");

    transform_ = std::make_unique<PoseReferenceTransform>(config);

    std::string input_odom_topic =
        "/" + robot_namespace_ + "/state_estimation_local";
    std::string output_odom_topic =
        "/" + robot_namespace_ + "/state_estimation";
    std::string input_cloud_topic =
        "/" + robot_namespace_ + "/registered_scan_local";
    std::string output_cloud_topic =
        "/" + robot_namespace_ + "/registered_scan";
    std::string input_path_topic =
        "/" + robot_namespace_ + "/path_internal";
    std::string output_path_topic = "/" + robot_namespace_ + "/path";
    std::string input_free_paths_topic =
        "/" + robot_namespace_ + "/free_paths_internal";
    std::string output_free_paths_topic =
        "/" + robot_namespace_ + "/free_paths";
    private_node_.param<std::string>("input_odom_topic", input_odom_topic,
                                     input_odom_topic);
    private_node_.param<std::string>("output_odom_topic", output_odom_topic,
                                     output_odom_topic);
    private_node_.param<std::string>("input_cloud_topic", input_cloud_topic,
                                     input_cloud_topic);
    private_node_.param<std::string>("output_cloud_topic", output_cloud_topic,
                                     output_cloud_topic);
    private_node_.param<std::string>("input_path_topic", input_path_topic,
                                     input_path_topic);
    private_node_.param<std::string>("output_path_topic", output_path_topic,
                                     output_path_topic);
    private_node_.param<std::string>("input_free_paths_topic",
                                     input_free_paths_topic,
                                     input_free_paths_topic);
    private_node_.param<std::string>("output_free_paths_topic",
                                     output_free_paths_topic,
                                     output_free_paths_topic);
    std::string status_topic = "/" + robot_namespace_ +
                               "/pose_reference_status";
    private_node_.param<std::string>("status_topic", status_topic,
                                     status_topic);

    odom_publisher_ = node_.advertise<nav_msgs::Odometry>(output_odom_topic, 5);
    cloud_publisher_ =
        node_.advertise<sensor_msgs::PointCloud2>(output_cloud_topic, 5);
    path_publisher_ = node_.advertise<nav_msgs::Path>(output_path_topic, 5);
    free_paths_publisher_ =
        node_.advertise<sensor_msgs::PointCloud2>(output_free_paths_topic, 2);
    status_publisher_ =
        node_.advertise<hexplore_merge::PoseReferenceStatus>(status_topic,
                                                                 1, true);

    odom_subscriber_ = node_.subscribe(
        input_odom_topic, 5, &WorldOffsetAdapter::OdometryCallback, this);
    cloud_subscriber_ = node_.subscribe(
        input_cloud_topic, 2, &WorldOffsetAdapter::PointCloudCallback, this);
    path_subscriber_ = node_.subscribe(
        input_path_topic, 5, &WorldOffsetAdapter::PathCallback, this);
    free_paths_subscriber_ = node_.subscribe(
        input_free_paths_topic, 2, &WorldOffsetAdapter::FreePathsCallback,
        this);
    if (mode_ == PoseReferenceMode::kLocalOrigin &&
        use_gazebo_velocity_gate_) {
      model_states_subscriber_ = node_.subscribe(
          model_states_topic_, 2, &WorldOffsetAdapter::ModelStatesCallback,
          this);
    }
    wall_timer_ = node_.createWallTimer(
        ros::WallDuration(0.1), &WorldOffsetAdapter::WallTimerCallback, this);

    PublishStatus();
    ROS_INFO_STREAM("Pose reference adapter robot=" << robot_namespace_
                    << " mode=" << PoseReferenceTransform::ModeName(mode_)
                    << " output_frame=" << transform_->output_frame()
                    << " base_frame=" << config.base_frame
                    << " sensor_frame=" << config.sensor_frame);
  }

 private:
  bool SpawnReady() const {
    if (mode_ != PoseReferenceMode::kLocalOrigin || !require_spawn_ready_) {
      return true;
    }
    bool ready = false;
    if (!node_.getParam(spawn_ready_param_, ready)) return false;
    return ready;
  }

  bool VelocityStable() const {
    if (mode_ != PoseReferenceMode::kLocalOrigin ||
        !use_gazebo_velocity_gate_) {
      return true;
    }
    if (!model_twist_available_) return false;
    const double age =
        (ros::WallTime::now() - model_state_received_wall_).toSec();
    return Finite(age) && age >= 0.0 && age <= model_state_freshness_s_ &&
           model_linear_speed_mps_ <= maximum_linear_speed_mps_ &&
           model_angular_speed_radps_ <= maximum_angular_speed_radps_;
  }

  void PublishStatus() {
    hexplore_merge::PoseReferenceStatus status;
    status.header.stamp = ros::Time::now();
    status.header.frame_id = transform_->output_frame();
    status.robot_id = robot_namespace_;
    status.pose_reference_mode = PoseReferenceTransform::ModeName(mode_);
    status.local_map_frame = transform_->config().local_map_frame;
    status.global_pose_available = mode_ == PoseReferenceMode::kGlobalKnown;
    status.origin_initialized = transform_->origin_initialized();
    status.origin_epoch = transform_->origin_epoch();
    status.origin_source_stamp = transform_->origin_source_stamp();
    status.initialization_failure_reason = transform_->failure_reason();
    status_publisher_.publish(status);
  }

  void PublishFailureIfNeeded() {
    if (!transform_->failed() || failure_reported_) return;
    failure_reported_ = true;
    PublishStatus();
    ROS_ERROR_STREAM("Pose reference adapter failed closed for "
                     << robot_namespace_ << ": "
                     << transform_->failure_reason()
                     << "; a complete stack restart is required");
  }

  void WallTimerCallback(const ros::WallTimerEvent&) {
    if (mode_ != PoseReferenceMode::kLocalOrigin ||
        transform_->origin_initialized() || transform_->failed()) {
      return;
    }
    if (transform_->CheckInitializationTimeout(
            ros::WallTime::now().toSec())) {
      PublishFailureIfNeeded();
    }
  }

  void ModelStatesCallback(const gazebo_msgs::ModelStates::ConstPtr& input) {
    const auto iterator =
        std::find(input->name.begin(), input->name.end(), model_name_);
    if (iterator == input->name.end()) return;
    const std::size_t index =
        static_cast<std::size_t>(std::distance(input->name.begin(), iterator));
    if (index >= input->twist.size()) return;
    const geometry_msgs::Twist& twist = input->twist[index];
    const double linear = std::hypot(
        std::hypot(twist.linear.x, twist.linear.y), twist.linear.z);
    const double angular = std::hypot(
        std::hypot(twist.angular.x, twist.angular.y), twist.angular.z);
    if (!Finite(linear) || !Finite(angular)) {
      model_twist_available_ = false;
      return;
    }
    model_linear_speed_mps_ = linear;
    model_angular_speed_radps_ = angular;
    model_state_received_wall_ = ros::WallTime::now();
    model_twist_available_ = true;
  }

  void OdometryCallback(const nav_msgs::Odometry::ConstPtr& input) {
    if (mode_ == PoseReferenceMode::kLocalOrigin) {
      if (!SpawnReady()) return;
    }
    const bool was_initialized = transform_->origin_initialized();
    if (!transform_->ObserveOdometry(*input, VelocityStable(),
                                     ros::WallTime::now().toSec())) {
      PublishFailureIfNeeded();
      return;
    }
    if (!was_initialized && transform_->origin_initialized()) {
      PublishStatus();
      ROS_INFO_STREAM("Pose reference initialized robot=" << robot_namespace_
                      << " frame=" << transform_->output_frame()
                      << " epoch=" << transform_->origin_epoch()
                      << " source_stamp="
                      << transform_->origin_source_stamp());
    }

    nav_msgs::Odometry output;
    tf2::Transform output_from_base;
    if (!transform_->TransformOdometry(*input, &output, &output_from_base)) {
      return;
    }
    odom_publisher_.publish(output);

    geometry_msgs::TransformStamped transform;
    transform.header.stamp = input->header.stamp;
    transform.header.frame_id = transform_->output_frame();
    transform.child_frame_id = transform_->config().base_frame;
    transform.transform.translation =
        VectorMessage(output_from_base.getOrigin());
    transform.transform.rotation =
        QuaternionMessage(output_from_base.getRotation());
    tf_broadcaster_.sendTransform(transform);
  }

  void PointCloudCallback(const sensor_msgs::PointCloud2::ConstPtr& input) {
    if (!CloudXYZFinite(*input)) {
      ROS_WARN_THROTTLE(2.0, "Rejected registered scan with invalid xyz fields");
      return;
    }
    if (!transform_->ObserveCloud(*input)) {
      PublishFailureIfNeeded();
      return;
    }
    sensor_msgs::PointCloud2 output;
    pcl_ros::transformPointCloud(Matrix(transform_->output_from_source()),
                                 *input, output);
    output.header.stamp = input->header.stamp;
    output.header.frame_id = transform_->output_frame();
    cloud_publisher_.publish(output);
  }

  void PathCallback(const nav_msgs::Path::ConstPtr& input) {
    if (!transform_->transform_ready() ||
        input->header.frame_id != expected_path_frame_) {
      return;
    }
    for (const geometry_msgs::PoseStamped& pose : input->poses) {
      const std::string& pose_frame = pose.header.frame_id;
      if ((!pose_frame.empty() && pose_frame != expected_path_frame_) ||
          !FinitePoint(pose.pose.position) ||
          !FiniteQuaternion(pose.pose.orientation)) {
        ROS_WARN_THROTTLE(2.0, "Rejected AEDE path with invalid frame/data");
        return;
      }
    }
    nav_msgs::Path output = *input;
    output.header.frame_id = transform_->config().base_frame;
    for (geometry_msgs::PoseStamped& pose : output.poses) {
      pose.header = output.header;
    }
    path_publisher_.publish(output);
  }

  void FreePathsCallback(const sensor_msgs::PointCloud2::ConstPtr& input) {
    if (!transform_->transform_ready() ||
        input->header.frame_id != expected_free_paths_frame_ ||
        !CloudXYZFinite(*input)) {
      return;
    }
    sensor_msgs::PointCloud2 output = *input;
    output.header.frame_id = transform_->config().base_frame;
    free_paths_publisher_.publish(output);
  }

  ros::NodeHandle node_;
  ros::NodeHandle private_node_;
  ros::Subscriber odom_subscriber_;
  ros::Subscriber cloud_subscriber_;
  ros::Subscriber path_subscriber_;
  ros::Subscriber free_paths_subscriber_;
  ros::Subscriber model_states_subscriber_;
  ros::Publisher odom_publisher_;
  ros::Publisher cloud_publisher_;
  ros::Publisher path_publisher_;
  ros::Publisher free_paths_publisher_;
  ros::Publisher status_publisher_;
  ros::WallTimer wall_timer_;
  tf2_ros::TransformBroadcaster tf_broadcaster_;
  std::unique_ptr<PoseReferenceTransform> transform_;

  PoseReferenceMode mode_{PoseReferenceMode::kGlobalKnown};
  std::string robot_namespace_;
  std::string expected_path_frame_{"vehicle"};
  std::string expected_free_paths_frame_{"vehicle"};
  std::string spawn_ready_param_;
  std::string model_name_;
  std::string model_states_topic_;
  bool require_spawn_ready_{true};
  bool use_gazebo_velocity_gate_{true};
  double maximum_linear_speed_mps_{0.05};
  double maximum_angular_speed_radps_{0.05};
  double model_state_freshness_s_{0.5};
  bool model_twist_available_{false};
  double model_linear_speed_mps_{0.0};
  double model_angular_speed_radps_{0.0};
  ros::WallTime model_state_received_wall_;
  bool failure_reported_{false};
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "world_offset_adapter");
  try {
    WorldOffsetAdapter adapter;
    ros::spin();
  } catch (const std::exception& error) {
    ROS_FATAL_STREAM("world_offset_adapter configuration error: "
                     << error.what());
    return 2;
  }
  return 0;
}
