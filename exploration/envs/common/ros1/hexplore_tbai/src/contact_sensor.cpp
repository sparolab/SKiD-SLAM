// Foot contact flag for the tbai controller: publishes std_msgs/Bool whenever the contact sensor's state changes.
// Same behaviour as tbai_ros_gazebo/ContactSensor (MIT, github.com/lnotspotl/tbai_ros, release_v3.1.0); the topic and
// the rate come from the plugin's SDF instead of tbai's YAML file:
//   <topic>        absolute topic name (default: /<sensor name>)
//   <updateRate>   Hz (default 200)
#include <functional>
#include <string>

#include <gazebo/gazebo.hh>
#include <gazebo/sensors/sensors.hh>
#include <ros/ros.h>
#include <std_msgs/Bool.h>

namespace gazebo {

class HexploreTbaiContact : public SensorPlugin {
   public:
    void Load(sensors::SensorPtr sensor, sdf::ElementPtr sdf) override {
        sensor_ = std::dynamic_pointer_cast<sensors::ContactSensor>(sensor);
        if (!sensor_) {
            ROS_FATAL("hexplore_tbai contact plugin: not a contact sensor");
            return;
        }
        if (!ros::isInitialized()) {
            ROS_FATAL("hexplore_tbai contact plugin: ROS is not initialized (gazebo_ros_api_plugin missing)");
            return;
        }
        const std::string topic = sdf->HasElement("topic") ? sdf->Get<std::string>("topic") : "/" + sensor_->Name();
        const double rate = sdf->HasElement("updateRate") ? sdf->Get<double>("updateRate") : 200.0;
        publisher_ = ros::NodeHandle().advertise<std_msgs::Bool>(topic, 1, true);
        connection_ = sensor_->ConnectUpdated(std::bind(&HexploreTbaiContact::OnUpdate, this));
        sensor_->SetUpdateRate(rate);
        sensor_->SetActive(true);
        ROS_INFO_STREAM("hexplore_tbai contact plugin: " << topic << " at " << rate << " Hz");
    }

    void OnUpdate() {
        const bool state = sensor_->Contacts().contact_size() != 0;
        if (state == last_) return;
        std_msgs::Bool msg;
        msg.data = state;
        publisher_.publish(msg);
        last_ = state;
    }

   private:
    sensors::ContactSensorPtr sensor_;
    event::ConnectionPtr connection_;
    ros::Publisher publisher_;
    bool last_ = false;
};

GZ_REGISTER_SENSOR_PLUGIN(HexploreTbaiContact)

}  // namespace gazebo
