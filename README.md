<h1>Integrated Confidence-Aware Localization for Indoor Mobile Robots using Two-Dimensional Laser Scans</h1>
This repository provides a source-code reference implementation of ConfLoc:

- This is not a product-ready source-code, but a reference implementation mainly for debugging and further development, encompassing all key features described in the published paper.
- Besides, the repository includes simulation configurations, enabling re-implementation on both simulated and real robots.
- To faciliate the re-evaluation, ground truth from Gazebo is configured, and scripts are also provided to automate robot navigation from start to goal pose, subscribing to both ROS topics of the robot's current pose and Gazebo ground truth for comparison.

## Components of ConfLoc:
- A proposed Partial ICP provides rapid local convergence, (fast correct robot pose) by matching observed 2D laser scans to active virtual scan points (generated from prior map, around the current predicted robot pose). 
- An AMCL confidence metric to better evaluate the AMCL pose quality
- Integrations of Partial ICP and modified AMCL (based on their confidence metrics) to provide continuous localization for indoor mobile robot, exhibit complementary strengths between Partial ICP and modified AMCL.

**Demo Video:**
A demo video showcasing localization capabilities of some different methods: [Demo Video](https://www.youtube.com/watch?v=46jHJsPX8s8)  

## Source-Code:
- proto_bot: includes a description of the prototype robot, run robot with Gazebo, tf, rviz2, navigation2, and a node to publish /feed_vel
- nav2_amcl: this is an AMCL package with confidence metric integrated, and contact with Partial ICP through their confidences. The original "nav2_amcl" package was cloned from [Navigation2](https://github.com/ros-navigation/navigation2).
- localization_server and localization_server_msgs: provides source-code of Partial ICP (with its ROS message).
- poseDebugging: includes 2 Python scripts, to support debugging and data gathering.
   
## Re-Implementation:
At the very first step: git clone "ConfLoc package to your PC"
### Dependencies:
- Since the ConfLoc was tested with ROS2 Humble, you must install ROS2 Humble, Gazebo, and Navigation2 on your PC first.
- Before you build "Navigation2", you must replace original "nav2_amcl" in "Navigation2" folder by "nav2_amcl" in this repository.
- After installed Gazebo and built Navigation2 with provided nav2_amcl, you then build remaining packages in this repositories.
- **DO NOT FORGET** to change "robotPosePath" (in icpLocalization.cpp) to the current directory of the related .yaml file in your PC, because it is currently a absolute directory.
### RUN Robot and Localization:
####  In Simulation:
- **Make sure that you set use_sim_time = True**
- **(Step 1)**: In Termial 1, run: ros2 launch proto_bot proto_exc.launch.py
 => robot description, gazebo, rviz2, and navigation2 will automatically started => Then, you should set initial pose of the robot in RVIZ (for the first time).
- **(Step 2)**: In Terminal 2, run: ros2 launch localization_server localization_correct.launch.py
- **(Step 3)**: To automate robot navigation from a start to a goal pose, and save robot current poses and ground truth, you can change values in "locEval.py" ("poseDebugging" folder) and run. Or if you want to visualize the path of the robot, you can run "robotPoseVis.py" in the same folder. 

#### With real robot:
- You must replace the urdf file in "proto_bot" by the file containing the configurations of your robot. And, remember to set: "use_sim_time = False"
   
## Notes:
- The latest pose of the robot is saved in "localization_server/robotPose/robot_pose.yaml". This design helps the robot to know its last good pose in the previous execution. For example, if you powered off the robot and didn't relocate the robot, the pose in the .yaml file will be loaded and considered as the initial pose of the robot.
- [In the case: saved pose in yaml file is not same as the current pose of the robot] The pose in "localization_server/robotPose/robot_pose.yaml" will be automatically updated by a good AMCL pose (if AMCL pose's confidence **higher than 0.9**) after you set initial pose. OR, you can also change to the current pose manually every time before running Terminal 2.
- If the error related to cycletimes occurred, please install rmw-cyclonedds-cpp.
- Check "virtualMax" and "rangeCutoff" in "icpLocalization.cpp" for different maps. Currently, a fixed range is used for partial ICP. Later, this fixed range must be replaced by the maximum number of data. For example: get the real scan data in all angle, and check the number of data until the maximum number of data is reached, then the distance from the furthest scan point to the position of the robot (or lidar) is used as the range to extract partial map and get virtual scan.
- In "icpLocalization.cpp", "ro2Li = 0.36" is the length from "the origin of the robot coordinates" to "the origin of the lidar coordinates" (to consider partial map in lidar frame). If your scan data is in base frame, you should change it to 0.0 (Maybe you need to change it in the future when you apply to real robot. However, currently, it should be 0.36 if you run proto_bot in gazebo).

## Publications:
_[Please cite our paper if you are using this repository for your work] Check out our paper for more details of the work in this repository:_

Nguyen Van Toan, and Jo Jaewon, "_Integrated Confidence-Aware Localization for Indoor Mobile Robots using Two-Dimensional Laser Scans_," 2026.






























