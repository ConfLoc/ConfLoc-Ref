#include "localization_server/poseCorrection.hpp"

using namespace std::chrono_literals;
using std::placeholders::_1;

PoseCorrection::PoseCorrection():Node("icp_pose_correction")
{
    RCLCPP_INFO(rclcpp::get_logger("ICP Pose Correction"), "Initializing pose correction ...");
    publishedPose = false;
    notRelocalized = false;  
    robotPoseReceived = false;
    maxDistTolerance = 0.5;
    maxAngleTolerance = 0.05;  //default 0.1
    timeWaitToPub = 5; //5s
    _temp = 0;
    roPoseDirectory = "/home/mobyus/robot_ws/src/localization_server/robotPose/robot_pose.yaml";
    YAML::Node config = YAML::LoadFile(roPoseDirectory);   
    firstInitalPose = config["first_check"].as<bool>();
    rclcpp::sleep_for(std::chrono::milliseconds(500));

    numberOfCheck = 0;
    maxNumberOfCheck = 10;
    lastStamp = rclcpp::Node::now();
    firstSaveInitialPose = false;
    checkAfterPub = false;

    // Subscriptions
    localizationStateSub = this->create_subscription<localization_server_msgs::msg::LocalizationStates>("localization_states", 1, std::bind(&PoseCorrection::localizationStateCallback, this, _1));
    initialPoseSub = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>("initialpose", 10, std::bind(&PoseCorrection::initialPoseCallback, this, _1));
    robotPoseSub = this->create_subscription<geometry_msgs::msg::PoseStamped>("robot_pose", 10, std::bind(&PoseCorrection::robotPoseCallback, this, _1));

    // Publishers
    lastInitalPosePub = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("initialpose", 5);
}

PoseCorrection::~PoseCorrection()
{

}

void PoseCorrection::localizationStateCallback(const localization_server_msgs::msg::LocalizationStates &msg)
{
    if (!robotPoseReceived)
    {
        RCLCPP_WARN(rclcpp::get_logger("ICP Pose Correction"), "Waiting for the robot pose ...");
        return;
    }

    int stateInt = -99;
    stateInt = msg.state;

    RCLCPP_WARN(rclcpp::get_logger("ICP Pose Correction"), "Value of notRelocalized: %d",notRelocalized);
    if (!firstInitalPose || notRelocalized)
    {
        RCLCPP_WARN(rclcpp::get_logger("ICP Pose Correction"), "Please set the robot initial pose on Rviz ...");
        lastStamp = rclcpp::Node::now();

        if(stateInt != 1)
        {
            lastStamp = rclcpp::Node::now();
            notRelocalized = true;
        }
        else
        {
            lastStamp = rclcpp::Node::now();
            notRelocalized = false;
        }
        return;
    }

    RCLCPP_INFO(rclcpp::get_logger("ICP Pose Correction"), "Localization state: %d", stateInt);

    localizationState = msg;
    std::tuple<float, float, float, float> currentPose;
    std::tuple<float, float, float, float> lastPose = getLastPose();
    float distTolerance = 0.0;
    float angleTolerance = 0.0;
    float x_current, y_current, z_current, w_current;
    x_current = robotPose.pose.position.x;
    y_current = robotPose.pose.position.y;
    z_current = robotPose.pose.orientation.z;
    w_current = robotPose.pose.orientation.w;
    currentPose = std::make_tuple(x_current, y_current, z_current, w_current);
    tf2::Quaternion q;
    float x_last, y_last, z_last, w_last;
    tf2::Quaternion q_last;
    std::tie(x_last, y_last, z_last, w_last) = lastPose;

    q.setZ(z_current); q.setW(w_current);
    q_last.setZ(z_last); q_last.setW(w_last);
    distTolerance = sqrt((x_current-x_last)*(x_current-x_last) + (y_current-y_last)*(y_current-y_last));
    angleTolerance = tf2::getYaw(q) - tf2::getYaw(q_last);

    // Check error after published last pose
    // Based on the data of localizationState to get correct correct angle and distance
    if (checkAfterPub && numberOfCheck <= maxNumberOfCheck)
    {
        lastStamp = rclcpp::Node::now();
        numberOfCheck += 1;
        RCLCPP_INFO(rclcpp::get_logger("ICP Pose Correction"), "Check after published last pose: %d", numberOfCheck);
        if (numberOfCheck == 1)
        {
            return;
        }

        if (stateInt != 1)
        {
            std::tuple<float, float, float, float> correctPose;
            float x_correct, y_correct, z_correct, w_correct;
            geometry_msgs::msg::Transform correctTransform = localizationState.correct_transform;
            float correctAngle = localizationState.correct_angle;
            float translationX = correctTransform.translation.x;
            float translationY = correctTransform.translation.y;
            float currentAngle = tf2::getYaw(q_last);

            x_correct = x_last + translationX;
            y_correct = y_last + translationY;
            float correct_angle_ = currentAngle + correctAngle;
            tf2::Quaternion quat;
            quat.setRPY(0, 0, correct_angle_);
            geometry_msgs::msg::Quaternion quaternionCorrect;
            tf2::convert(quat, quaternionCorrect); 
            z_correct = quaternionCorrect.z;
            w_correct = quaternionCorrect.w;
            correctPose = std::make_tuple(x_correct, y_correct, z_correct, w_correct);
            RCLCPP_INFO(rclcpp::get_logger("ICP Pose Correction"), "Pose corrected ...");
            
            // Save corrected pose to robot_pose.yaml
            saveCurrentPose(correctPose);  // SHOULD SAVE POSE HERE ?????????

            // Publish last initial pose
            publishLastInitialPose();
            rclcpp::sleep_for(std::chrono::milliseconds(500));
        }

        if (numberOfCheck == maxNumberOfCheck)
        {
            checkAfterPub = false;
            numberOfCheck = 0;
            if (stateInt != 1)
            {
                notRelocalized = true;
                RCLCPP_WARN(rclcpp::get_logger("ICP Pose Correction"), "Not relocalized : %d", notRelocalized);
            }
            else
            {
                notRelocalized = false;
            }
        }
    }
    else if (distTolerance > maxDistTolerance || angleTolerance > maxAngleTolerance)
    {
        RCLCPP_WARN(rclcpp::get_logger("ICP Pose Correction"), "Tolerance exceeds threshold ...");
        if (stateInt == 1)
        {
            RCLCPP_INFO(rclcpp::get_logger("ICP Pose Correction"), "Localization is ok, and saving current pose ...");
            saveCurrentPose(currentPose);   // SHOULD SAVE POSE HERE ?????????
            lastPose = currentPose;
        }
        else
        {
            rclcpp::Time currentStamp {0, 0, RCL_ROS_TIME};
            currentStamp = rclcpp::Node::now();
            if ((currentStamp - lastStamp).seconds() < timeWaitToPub)
            {
                //publishLastInitialPose();  //WAIT 5s and DO NOT PUBLISH TO /intialpose IF ICP IS UNCONVERGED OR BIG ERRORS
                RCLCPP_WARN(rclcpp::get_logger("ICP Pose Correction"), "Relocalization waiting ...");
                return;
            }
            RCLCPP_INFO(rclcpp::get_logger("ICP Pose Correction"), "Let publish last pose ...");
            publishLastInitialPose();
            //rclcpp::sleep_for(std::chrono::milliseconds(500));
            checkAfterPub = true;
            lastStamp = rclcpp::Node::now();   
        }
    }
    else if (stateInt == 1 && distTolerance < maxDistTolerance && angleTolerance < maxAngleTolerance)
    {
        RCLCPP_INFO(rclcpp::get_logger("ICP Pose Correction"), "Localization is good, saving current pose ...");
        saveCurrentPose(currentPose);
        lastPose = currentPose;
        lastStamp = rclcpp::Node::now();
    }
    else if (stateInt != 1)
    {
        rclcpp::Time currentStamp {0, 0, RCL_ROS_TIME};
        currentStamp = rclcpp::Node::now();
        RCLCPP_ERROR(rclcpp::get_logger("ICP Pose Correction"), "Localization lost time: %f", (currentStamp - lastStamp).seconds());
        RCLCPP_INFO(rclcpp::get_logger("ICP Pose Correction"), "Let publish last pose ...");
        if ((currentStamp - lastStamp).seconds() < timeWaitToPub)
        {
            //publishLastInitialPose();  //WAIT 5s and DO NOT PUBLISH TO /intialpose IF ICP IS UNCONVERGED OR BIG ERRORS
            RCLCPP_WARN(rclcpp::get_logger("ICP Pose Correction"), "Relocalization waiting ...");
            return;
        }
        publishLastInitialPose();
        //rclcpp::sleep_for(std::chrono::milliseconds(500));
        checkAfterPub = true;
        lastStamp = currentStamp;
    }
}

void PoseCorrection::initialPoseCallback(const geometry_msgs::msg::PoseWithCovarianceStamped &msg)
{
    RCLCPP_INFO(rclcpp::get_logger("ICP Pose Correction"), "Received initial pose: %s",msg.header.frame_id.c_str());
    firstInitalPose = true;
    YAML::Node config = YAML::LoadFile(roPoseDirectory);
    ofstream fout(roPoseDirectory);
    config["first_check"] = true;
    fout << config;
    fout.close();
    firstSaveInitialPose = true;
}

void PoseCorrection::robotPoseCallback(const geometry_msgs::msg::PoseStamped &msg)
{
    robotPoseReceived = true;
    robotPose = msg;
}

void PoseCorrection::publishLastInitialPose()
{
    RCLCPP_INFO(rclcpp::get_logger("ICP Pose Correction"), "Publishing last pose ...");
    geometry_msgs::msg::PoseWithCovarianceStamped lastPoseMsg;
    YAML::Node config = YAML::LoadFile(roPoseDirectory);
    float x, y, z, w;
    x = config["last_pose"]["x"].as<float>();
    y = config["last_pose"]["y"].as<float>();
    z = config["last_pose"]["z"].as<float>();
    w = config["last_pose"]["w"].as<float>();

    lastPoseMsg.header.stamp = rclcpp::Node::now();
    lastPoseMsg.header.frame_id = "map";
    lastPoseMsg.pose.pose.position.x = x;
    lastPoseMsg.pose.pose.position.y = y;
    lastPoseMsg.pose.pose.orientation.z = z;
    lastPoseMsg.pose.pose.orientation.w = w;
    lastInitalPosePub->publish(lastPoseMsg);
}

void PoseCorrection::saveCurrentPose(const std::tuple<float, float, float, float> &currentPose)
{
    RCLCPP_INFO(rclcpp::get_logger("ICP Pose Correction"), "Saving current pose ...");
    float x, y, z, w;
    std::tie(x, y, z, w) = currentPose;
    YAML::Node config = YAML::LoadFile(roPoseDirectory);
    ofstream fout(roPoseDirectory);
    config["last_pose"]["x"] = x;
    config["last_pose"]["y"] = y;
    config["last_pose"]["z"] = z;
    config["last_pose"]["w"] = w;
    fout << config;
    fout.close();
}

std::tuple<float, float, float, float> PoseCorrection::getLastPose()
{
    float x, y, z, w;
    YAML::Node config = YAML::LoadFile(roPoseDirectory);
    x = config["last_pose"]["x"].as<float>();
    y = config["last_pose"]["y"].as<float>();
    z = config["last_pose"]["z"].as<float>();
    w = config["last_pose"]["w"].as<float>();
    return std::make_tuple(x, y, z, w);
}


int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PoseCorrection>());
    rclcpp::shutdown();
    return 0;
}