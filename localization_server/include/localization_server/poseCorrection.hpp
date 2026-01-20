#pragma once
#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <iostream>
#include <fstream>
#include <tuple>
#include "rclcpp/rclcpp.hpp"
#include "yaml-cpp/yaml.h"
#include "math.h"
#include <mutex>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/message_filter.h>
#include <tf2/utils.h>
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "localization_server_msgs/msg/localization_states.hpp"

using namespace std;

class PoseCorrection : public rclcpp::Node
{
    public:
        PoseCorrection();
        ~PoseCorrection();
    
    private:
        bool firstInitalPose;
        bool firstSaveInitialPose;
        bool publishedPose;
        bool checkAfterPub;
        bool notRelocalized;
        bool robotPoseReceived;
        float maxDistTolerance;
        float maxAngleTolerance;
        float timeWaitToPub;
        int numberOfCheck;
        int maxNumberOfCheck;
        int _temp;
        std::string roPoseDirectory;
        geometry_msgs::msg::PoseStamped robotPose;
        localization_server_msgs::msg::LocalizationStates localizationState;
        rclcpp::Time lastStamp {0, 0, RCL_ROS_TIME};

        std::tuple<float, float, float, float> getLastPose();
        void saveCurrentPose(const std::tuple<float, float, float, float> &currentPose);

        // Subscribers
        rclcpp::Subscription<localization_server_msgs::msg::LocalizationStates>::SharedPtr localizationStateSub;
        rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initialPoseSub;
        rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr robotPoseSub;

        void localizationStateCallback(const localization_server_msgs::msg::LocalizationStates &msg);
        void initialPoseCallback(const geometry_msgs::msg::PoseWithCovarianceStamped &msg);
        void robotPoseCallback(const geometry_msgs::msg::PoseStamped &msg);

        // Publishers
        rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr lastInitalPosePub;
        void publishLastInitialPose();
};