#pragma once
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
#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/exceptions.h>

using namespace std;

class RobotPosePublisher : public rclcpp::Node
{
    public:
        RobotPosePublisher();
        ~RobotPosePublisher();

    private:
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr p_pub;
        rclcpp::TimerBase::SharedPtr ratePublisher;       
        std::string map_frame;
        std::string base_frame;
        double publish_frequency;
        bool is_stamped;
        rclcpp::Time currentTime;

        // Initialization for frame lookup
        std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};
        std::unique_ptr<tf2_ros::Buffer> tf_buffer_;

        //rclcpp::Publisher<auto>::SharedPtr p_pub;

        void posePublisher();
};