#pragma once
#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include "rclcpp/rclcpp.hpp"
#include <geometry_msgs/msg/twist.hpp>

using namespace std;

class FeedVelPublisher : public rclcpp::Node
{
    public:
        FeedVelPublisher();
        ~FeedVelPublisher();

    private:
        rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmdVelSub;
        rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr feedVelPub;
        rclcpp::TimerBase::SharedPtr ratePublisher;       
        double publish_frequency;
        bool cmdReceived;
        geometry_msgs::msg::Twist cmdVel;
        void cmdVelCallback(const geometry_msgs::msg::Twist &msg);
        void feedVelPublisher();
};
