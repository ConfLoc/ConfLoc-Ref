#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include "rclcpp/rclcpp.hpp"
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/create_timer_ros.h>
#include <tf2/exceptions.h>
#include "localization_server/robot_pose_publisher.hpp"

using namespace std::chrono_literals;
using std::placeholders::_1;

RobotPosePublisher::RobotPosePublisher():Node("robot_pose_publisher")
{
  p_pub = this->create_publisher<geometry_msgs::msg::PoseStamped>("robot_pose",20);

  map_frame = "map";              //this.get_parameter("map_frame").as_string();
  base_frame = "base_footprint";  //this.get_parameter("base_frame").as_string();
  is_stamped = false;             //this.get_parameter("is_stamped").as_bool();
  publish_frequency = 10;         //this.get_parameter("publish_frequency").as_double();

  //map_frame = this->declare_parameter("map_frame","/map");
  //base_frame = this->declare_parameter("base_frame","/base_footprint");
  //is_stamped = this->declare_parameter("is_stamped", false);
  //publish_frequency = this->declare_parameter("publish_frequency",20);

  currentTime = rclcpp::Node::now();

  // Initialization for frame lookup
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  // Publish rate
  ratePublisher = this->create_wall_timer(50ms, std::bind(&RobotPosePublisher::posePublisher, this));
}

RobotPosePublisher::~RobotPosePublisher()
{
  
}

void RobotPosePublisher::posePublisher()
{
  geometry_msgs::msg::TransformStamped transformStamped;
  try
  {
    transformStamped = tf_buffer_->lookupTransform(map_frame, base_frame, tf2::TimePointZero);

    // construct a pose message
    geometry_msgs::msg::PoseStamped pose_stamped;
    pose_stamped.header.frame_id = map_frame;
    pose_stamped.header.stamp = rclcpp::Node::now();

    pose_stamped.pose.orientation.x = transformStamped.transform.rotation.x; 
    pose_stamped.pose.orientation.y = transformStamped.transform.rotation.y; 
    pose_stamped.pose.orientation.z = transformStamped.transform.rotation.z; 
    pose_stamped.pose.orientation.w = transformStamped.transform.rotation.w; 

    pose_stamped.pose.position.x = transformStamped.transform.translation.x; 
    pose_stamped.pose.position.y = transformStamped.transform.translation.y;
    pose_stamped.pose.position.z = transformStamped.transform.translation.z; 

    p_pub->publish(pose_stamped);
  }
  catch (tf2::TransformException &ex)
  {
    RCLCPP_WARN(rclcpp::get_logger("Robot Pose Publisher"), "TF Transformation Error ...");
    // just continue on
  }
}

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RobotPosePublisher>());
  rclcpp::shutdown();
  return 0;
}
