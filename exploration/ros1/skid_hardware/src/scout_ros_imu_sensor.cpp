/* Copyright [2015] [Alessandro Settimi]
 *
 * email: ale.settimi@gmail.com
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.*/

// Based on gazebo_ros_pkgs tag 2.9.3, gazebo_plugins/src/gazebo_ros_imu_sensor.cpp.
// Local change: remove global queue dispatch from the physics callback; rename
// the class/library to avoid interposition with the installed upstream plugin.
// Sensor equations, timing, frames, noise and orientation semantics are unchanged.
// Added, off by default: <kinematicDerivatives> (do not use: exploration/docs/KNOWN_ISSUES.md) and <imuModel> pose_steps, the
// measurement from the link's poses instead of the engine's velocities (imu_pose_model.h); its noise is the same.
#include <skid_hardware/scout_ros_imu_sensor.h>
#include <iostream>
#include <gazebo/sensors/ImuSensor.hh>
#include <gazebo/physics/World.hh>
#include <gazebo/physics/physics.hh>
#ifdef ENABLE_PROFILER
#include <ignition/common/Profiler.hh>
#endif
#include <ignition/math/Rand.hh>

GZ_REGISTER_SENSOR_PLUGIN(gazebo::ScoutRosImuSensor)

gazebo::ScoutRosImuSensor::ScoutRosImuSensor(): SensorPlugin()
{
  accelerometer_data = ignition::math::Vector3d(0, 0, 0);
  gyroscope_data = ignition::math::Vector3d(0, 0, 0);
  orientation = ignition::math::Quaterniond(1,0,0,0);
  sensor=NULL;
}

void gazebo::ScoutRosImuSensor::Load(gazebo::sensors::SensorPtr sensor_, sdf::ElementPtr sdf_)
{
  sdf=sdf_;
  sensor=dynamic_cast<gazebo::sensors::ImuSensor*>(sensor_.get());

  if(sensor==NULL)
  {
    ROS_FATAL("Error: Sensor pointer is NULL!");
    return;
  }

  bool initial_orientation_as_reference = false;
  if (!sdf->HasElement("initialOrientationAsReference"))
  {
    ROS_INFO("<initialOrientationAsReference> is unset, using default value of false "
             "to comply with REP 145 (world as orientation reference)");
  }
  else
  {
    initial_orientation_as_reference = sdf->Get<bool>("initialOrientationAsReference");
  }

  if (initial_orientation_as_reference)
  {
    ROS_WARN("<initialOrientationAsReference> set to true, this behavior is deprecated "
             "as it does not comply with REP 145.");
  }
  else
  {
    // This complies with REP 145
    sensor->SetWorldToReferenceOrientation(ignition::math::Quaterniond::Identity);
  }

  sensor->SetActive(true);

  if(!LoadParameters())
  {
    ROS_FATAL("Error Loading Parameters!");
    return;
  }

  if (!ros::isInitialized()) //check if ros is initialized properly
  {
    ROS_FATAL("ROS has not been initialized!");
    return;
  }

  node = new ros::NodeHandle(this->robot_namespace);

  imu_data_publisher = node->advertise<sensor_msgs::Imu>(topic_name,1);

  connection = gazebo::event::Events::ConnectWorldUpdateBegin(boost::bind(&ScoutRosImuSensor::UpdateChild, this, boost::placeholders::_1));

  last_time = sensor->LastUpdateTime();
}

void gazebo::ScoutRosImuSensor::UpdateChild(const gazebo::common::UpdateInfo &/*_info*/)
{
#ifdef ENABLE_PROFILER
  IGN_PROFILE("ScoutRosImuSensor::UpdateChild");
#endif
  if(pose_steps)
  {
    PoseStep();
    return;
  }
  common::Time current_time = sensor->LastUpdateTime();

  if(average_samples && current_time != last_sample_time)
  {
    acc_sum += sensor->LinearAcceleration();
    gyro_sum += sensor->AngularVelocity();
    ++sample_count;
    last_sample_time = current_time;
  }

  if(update_rate>0 && (current_time-last_time).Double() < 1.0/update_rate) //update rate check
    return;

  if(imu_data_publisher.getNumSubscribers() > 0)
  {
#ifdef ENABLE_PROFILER
    IGN_PROFILE_BEGIN("fill ROS message");
#endif
    orientation = offset.Rot()*sensor->Orientation(); //applying offsets to the orientation measurement
    accelerometer_data = sensor->LinearAcceleration();
    gyroscope_data = sensor->AngularVelocity();
    if(average_samples && sample_count > 0)
    {
      accelerometer_data = acc_sum / sample_count;
      gyroscope_data = gyro_sum / sample_count;
    }
    if(kinematic_derivatives)
    {
      auto world = gazebo::physics::get_world(sensor->WorldName());
      auto link = boost::dynamic_pointer_cast<gazebo::physics::Link>(world->EntityByName(sensor->ParentName()));
      if(link)
      {
        const ignition::math::Pose3d p = sensor->Pose() + link->WorldPose();
        const double t = current_time.Double();
        if(kin_count >= 2 && t > kin_t1 && kin_t1 > kin_t2)
        {
          const auto v1 = (kin_p1.Pos() - kin_p2.Pos()) / (kin_t1 - kin_t2);
          const auto v2 = (p.Pos() - kin_p1.Pos()) / (t - kin_t1);
          const auto a = (v2 - v1) / (0.5 * (t - kin_t2));
          accelerometer_data = p.Rot().RotateVectorReverse(a + ignition::math::Vector3d(0, 0, 9.81));
          const auto dq = kin_p1.Rot().Inverse() * p.Rot();
          ignition::math::Vector3d axis; double angle; dq.ToAxis(axis, angle);
          if(angle > M_PI) angle -= 2 * M_PI;
          gyroscope_data = axis * (angle / (t - kin_t1));
        }
        else
        {
          accelerometer_data = p.Rot().RotateVectorReverse(ignition::math::Vector3d(0, 0, 9.81));
          gyroscope_data = ignition::math::Vector3d::Zero;
        }
        kin_p2 = kin_p1; kin_t2 = kin_t1; kin_p1 = p; kin_t1 = t; ++kin_count;
      }
    }

    FillNoisyMessage();

    //preparing message header
    imu_msg.header.frame_id = body_name;
    imu_msg.header.stamp.sec = current_time.sec;
    imu_msg.header.stamp.nsec = current_time.nsec;
#ifdef ENABLE_PROFILER
    IGN_PROFILE_END();
    //publishing data
    IGN_PROFILE_BEGIN("publish");
#endif
    imu_data_publisher.publish(imu_msg);
#ifdef ENABLE_PROFILER
    IGN_PROFILE_END();
#endif
    // Do not drain ROS callbacks on the Gazebo world-update thread.
    // load_controller can wait for ControllerManager::update() on this same
    // thread. gazebo_ros_api_plugin's existing AsyncSpinner services ROS.
    // This publisher-only sensor has no ROS callbacks of its own.
  }

  acc_sum = ignition::math::Vector3d::Zero;
  gyro_sum = ignition::math::Vector3d::Zero;
  sample_count = 0;
  last_time = current_time;
}

void gazebo::ScoutRosImuSensor::FillNoisyMessage()
{
  //Guassian noise is applied to all measurements
  imu_msg.orientation.x = orientation.X() + GuassianKernel(0,gaussian_noise);
  imu_msg.orientation.y = orientation.Y() + GuassianKernel(0,gaussian_noise);
  imu_msg.orientation.z = orientation.Z() + GuassianKernel(0,gaussian_noise);
  imu_msg.orientation.w = orientation.W() + GuassianKernel(0,gaussian_noise);

  imu_msg.linear_acceleration.x = accelerometer_data.X() + GuassianKernel(0,gaussian_noise);
  imu_msg.linear_acceleration.y = accelerometer_data.Y() + GuassianKernel(0,gaussian_noise);
  imu_msg.linear_acceleration.z = accelerometer_data.Z() + GuassianKernel(0,gaussian_noise);

  imu_msg.angular_velocity.x = gyroscope_data.X() + GuassianKernel(0,gaussian_noise);
  imu_msg.angular_velocity.y = gyroscope_data.Y() + GuassianKernel(0,gaussian_noise);
  imu_msg.angular_velocity.z = gyroscope_data.Z() + GuassianKernel(0,gaussian_noise);

  //covariance is related to the Gaussian noise
  double gn2 = gaussian_noise*gaussian_noise;
  imu_msg.orientation_covariance[0] = gn2;
  imu_msg.orientation_covariance[4] = gn2;
  imu_msg.orientation_covariance[8] = gn2;
  imu_msg.angular_velocity_covariance[0] = gn2;
  imu_msg.angular_velocity_covariance[4] = gn2;
  imu_msg.angular_velocity_covariance[8] = gn2;
  imu_msg.linear_acceleration_covariance[0] = gn2;
  imu_msg.linear_acceleration_covariance[4] = gn2;
  imu_msg.linear_acceleration_covariance[8] = gn2;
}

void gazebo::ScoutRosImuSensor::PoseStep()
{
  if(!pose_link)
  {
    pose_world = gazebo::physics::get_world(sensor->WorldName());
    pose_link = boost::dynamic_pointer_cast<gazebo::physics::Link>(pose_world->EntityByName(sensor->ParentName()));
    if(!pose_link) return;
  }
  // Called at the beginning of a step: the pose is the one the step before has ended with.
  const double step = pose_world->Physics()->GetMaxStepSize();
  skid_hardware::ImuPoseModel::Sample q;
  if(!pose_model.Add(pose_world->SimTime().Double() - step, sensor->Pose() + pose_link->WorldPose(), step, update_rate,
                     pose_world->Gravity(), q)) return;
  if(!pose_steps_told)   // for a start check: the model that is really at work, set with its first sample
  {
    node->setParam("lio_imu_model_in_use", "pose_steps");
    pose_steps_told = true;
  }
  if(imu_data_publisher.getNumSubscribers() == 0) return;
  orientation = offset.Rot() * q.orientation;
  gyroscope_data = q.gyro;
  accelerometer_data = q.force;
  FillNoisyMessage();
  imu_msg.header.frame_id = body_name;
  imu_msg.header.stamp.fromSec(q.stamp);
  imu_data_publisher.publish(imu_msg);
}

double gazebo::ScoutRosImuSensor::GuassianKernel(double mu, double sigma)
{
  // generation of two normalized uniform random variables
  double U1 = ignition::math::Rand::DblUniform();
  double U2 = ignition::math::Rand::DblUniform();

  // using Box-Muller transform to obtain a varaible with a standard normal distribution
  double Z0 = sqrt(-2.0 * ::log(U1)) * cos(2.0*M_PI * U2);

  // scaling
  Z0 = sigma * Z0 + mu;
  return Z0;
}

bool gazebo::ScoutRosImuSensor::LoadParameters()
{
  //loading parameters from the sdf file

  //NAMESPACE
  if (sdf->HasElement("robotNamespace"))
  {
    robot_namespace =  sdf->Get<std::string>("robotNamespace") +"/";
    ROS_INFO_STREAM("<robotNamespace> set to: "<<robot_namespace);
  }
  else
  {
    std::string scoped_name = sensor->ParentName();
    std::size_t it = scoped_name.find("::");

    robot_namespace = "/" +scoped_name.substr(0,it)+"/";
    ROS_WARN_STREAM("missing <robotNamespace>, set to default: " << robot_namespace);
  }

  //TOPIC
  if (sdf->HasElement("topicName"))
  {
    topic_name =  sdf->Get<std::string>("topicName");
    ROS_INFO_STREAM("<topicName> set to: "<<topic_name);
  }
  else
  {
    topic_name = "imu_data";
    ROS_WARN_STREAM("missing <topicName>, set to /namespace/default: " << topic_name);
  }

  //BODY NAME
  if (sdf->HasElement("frameName"))
  {
    body_name =  sdf->Get<std::string>("frameName");
    ROS_INFO_STREAM("<frameName> set to: "<<body_name);
  }
  else
  {
    ROS_FATAL("missing <frameName>, cannot proceed");
    return false;
  }

  //UPDATE RATE
  if (sdf->HasElement("updateRateHZ"))
  {
    update_rate =  sdf->Get<double>("updateRateHZ");
    ROS_INFO_STREAM("<updateRateHZ> set to: " << update_rate);
  }
  else
  {
    update_rate = 1.0;
    ROS_WARN_STREAM("missing <updateRateHZ>, set to default: " << update_rate);
  }

  //NOISE
  const std::string model = sdf->HasElement("imuModel") ? sdf->Get<std::string>("imuModel") : "velocities";
  if (model != "velocities" && model != "pose_steps")
  {
    ROS_FATAL_STREAM("<imuModel> must be velocities or pose_steps, not " << model);
    return false;
  }
  pose_steps = model == "pose_steps";
  if (pose_steps) ROS_INFO_STREAM("<imuModel> set to: " << model);

  if (sdf->HasElement("kinematicDerivatives"))
  {
    kinematic_derivatives = sdf->Get<bool>("kinematicDerivatives");
    ROS_INFO_STREAM("<kinematicDerivatives> set to: " << kinematic_derivatives);
  }

  if (sdf->HasElement("averageSamples"))
  {
    average_samples = sdf->Get<bool>("averageSamples");
    ROS_INFO_STREAM("<averageSamples> set to: " << average_samples);
  }

  if (sdf->HasElement("gaussianNoise"))
  {
    gaussian_noise =  sdf->Get<double>("gaussianNoise");
    ROS_INFO_STREAM("<gaussianNoise> set to: " << gaussian_noise);
  }
  else
  {
    gaussian_noise = 0.0;
    ROS_WARN_STREAM("missing <gaussianNoise>, set to default: " << gaussian_noise);
  }

  //POSITION OFFSET, UNUSED
  if (sdf->HasElement("xyzOffset"))
  {
    offset.Pos() =  sdf->Get<ignition::math::Vector3d>("xyzOffset");
    ROS_INFO_STREAM("<xyzOffset> set to: " << offset.Pos()[0] << ' ' << offset.Pos()[1] << ' ' << offset.Pos()[2]);
  }
  else
  {
    offset.Pos() = ignition::math::Vector3d(0, 0, 0);
    ROS_WARN_STREAM("missing <xyzOffset>, set to default: " << offset.Pos()[0] << ' ' << offset.Pos()[1] << ' ' << offset.Pos()[2]);
  }

  //ORIENTATION OFFSET
  if (sdf->HasElement("rpyOffset"))
  {
    offset.Rot() = ignition::math::Quaterniond(sdf->Get<ignition::math::Vector3d>("rpyOffset"));
    ROS_INFO_STREAM("<rpyOffset> set to: " << offset.Rot().Roll() << ' ' << offset.Rot().Pitch() << ' ' << offset.Rot().Yaw());
  }
  else
  {
    offset.Rot() = ignition::math::Quaterniond::Identity;
    ROS_WARN_STREAM("missing <rpyOffset>, set to default: " << offset.Rot().Roll() << ' ' << offset.Rot().Pitch() << ' ' << offset.Rot().Yaw());
  }

  return true;
}

gazebo::ScoutRosImuSensor::~ScoutRosImuSensor()
{
  if (connection.get())
  {
    connection.reset();
    connection = gazebo::event::ConnectionPtr();
  }

  node->shutdown();
}
