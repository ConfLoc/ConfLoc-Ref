#pragma once
#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <iostream>
#include <fstream>
#include <tuple>
#include <math.h>
#include <yaml-cpp/yaml.h>
#include "rclcpp/rclcpp.hpp"
#include <mutex>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include <std_msgs/msg/header.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include "tf2_ros/message_filter.h"
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/exceptions.h>
#include <tf2/utils.h>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav2_costmap_2d/costmap_2d.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <rclcpp/qos.hpp>
#include <rmw/qos_profiles.h>
#include <message_filters/subscriber.h>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

//PCL
#include "pcl_conversions/pcl_conversions.h"
#include "pcl_ros/transforms.hpp"               // Later, create a transform function to remove "pcl_ros" dependency
#include <pcl/registration/icp.h>
#include <pcl/console/time.h>   
#include <pcl/filters/approximate_voxel_grid.h>
#include <pcl/filters/voxel_grid.h>

//Laserscan msg
#include <sensor_msgs/msg/laser_scan.hpp>
#include <laser_geometry/laser_geometry.hpp>

// Localization Server msg
#include "localization_server_msgs/msg/localization_states.hpp"
using namespace std;
namespace localizationServer
{
    typedef pcl::PointXYZ PointType;
    typedef pcl::PointCloud<PointType> PointCloud;

    class LocalizationServer : public rclcpp::Node
    {
        public:
            LocalizationServer();
            ~LocalizationServer();
        private:
            // Initialization for frame lookup
            std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};
            std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
            std::string map_frame;
            std::string lidar_frame;
            
            // Map data for 2D virtual scan generation
            std::string mapTopic;
            nav2_costmap_2d::Costmap2D map_;
            bool mapReceived;
            bool firstMapOnly;
            bool mapUpdate;
            bool partialMapExtracted;
            std::tuple<float, float, float> predictRoPose;
            PointCloud::Ptr mapPoint{nullptr};
            PointCloud::Ptr mapPointDownSample{nullptr};
            PointCloud::Ptr mapActivePoint{nullptr};
            PointCloud::Ptr mapActivePointDownSample{nullptr};
            PointCloud::Ptr mapActivePointICP{nullptr};
            // Pose Prediction for Partial Map Extraction
            std::string robotPosePath;
            std::tuple<float, float, float, float> getLastPose();
            rclcpp::Time timeNow {0, 0, RCL_ROS_TIME};      // Delete later, should replaced by changes of "translation" and "orientation" of robot
            rclcpp::Time timeLast {0, 0, RCL_ROS_TIME};     // Delete later, should replaced by changes of "translation" and "orientation" of robot
            std::tuple<float, float, float, float> lastGoodPose;
            std::tuple<float, float, float, float> lastPose;
            double transDist, rotDist;                      // Check how long the robot translated/rotated to start new ICP 
            bool newGoodCome;
            bool newICP;

            // Preprocess laser scan
            bool scanReceived;
            std::recursive_mutex mutex_;
            PointCloud::Ptr cloudScanF{nullptr};            // in lidar_link
            laser_geometry::LaserProjection laserProjector;
            double scanTime;                                // Only get new scan after every scanTime seconds [DELETE LATER]
            //rclcpp::Time currentTime {0, 0, RCL_ROS_TIME};  // Delete later, should replaced by changes of "translation" and "orientation" of robot
            //rclcpp::Time lastScanTime {0, 0, RCL_ROS_TIME}; // Delete later, should replaced by changes of "translation" and "orientation" of robot

            // ICP params
            pcl::IterativeClosestPoint<PointType, PointType> _icp;
            double maxCorrespondenceDistance;
            unsigned int maxIteration;
            double maxScoreFitnessDistance;
            double maxCountMatchingDistance;
            double downSampleSize;                          // Voxel size

            // Localization evaluation
            void LocalizationEvaluator(localization_server_msgs::msg::LocalizationStates &stateMsg);
            double l_lost_threshold;
            unsigned int l_lost_count_threshold;
            unsigned int l_lost_count;
            double l_delocalized_distance_threshold;
            double l_delocalized_angle_threshold;

            //PCL filters
            pcl::VoxelGrid<PointType> scanDownsample_;
            pcl::VoxelGrid<PointType> mapDownsample_;

            // Subscribers
            rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr mapSub;
            std::shared_ptr<message_filters::Subscriber<sensor_msgs::msg::LaserScan>> scanSub;
            rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr robotPoseSub;
            rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr feedVelSub;
            rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr amclPoseSub;

            void mapCallback(const nav_msgs::msg::OccupancyGrid &msg);
            void scanCallback(const sensor_msgs::msg::LaserScan &msg);
            void robotPoseCallback(const geometry_msgs::msg::PoseStamped &msg);
            void feedVelCallback(const geometry_msgs::msg::Twist &msg);
            void amclPoseCallback(const geometry_msgs::msg::PoseWithCovarianceStamped &msg);

            // Publishers
            rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr mapPointPub;
            rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr mapActivePointPub;
            rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr icpPointPub;
            rclcpp::Publisher<localization_server_msgs::msg::LocalizationStates>::SharedPtr localizationStatePub;

            // Matching Execution
            void extractPartialMap(const std::tuple<float, float, float> &currentEulerPose);
            void icpLocalizationExecution();
            rclcpp::TimerBase::SharedPtr matchingRate;

            // FOR POSE CORRECTION ONLY
            // Get current pose of the robot 
            geometry_msgs::msg::PoseStamped robotPose;
            bool robotPoseReceived;
            bool firstInitalPose;
            // Pose correction and parameters
            void poseCorrection(const localization_server_msgs::msg::LocalizationStates &msg);
            bool notRelocalized;
            bool checkAfterPub;
            int numberOfCheck;
            int maxNumberOfCheck;
            float maxDistTolerance;
            float maxAngleTolerance;
            float timeWaitToPub;
            rclcpp::Time lastStamp {0, 0, RCL_ROS_TIME};
            // Save localization pose and publish corrected pose of the robot
            void saveCurrentPose(const std::tuple<float, float, float, float> &currentPose);
            rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr lastInitalPosePub;
            rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr amclCloudCompensation;
            bool pub2AMCLInitial;
            void publishLastICP(std::tuple<float, float, float, float> pubPose);
            localization_server_msgs::msg::LocalizationStates localizationState;
            // Subscribe initial pose of the robot (from rviz or previous localization)
            rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initialPoseSub;
            void initialPoseCallback(const geometry_msgs::msg::PoseWithCovarianceStamped &msg);
    };
}

