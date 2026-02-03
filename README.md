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
- 
   
## Re-Implementation:

- proto_bot: description of the prototype robot (at Mobyus), run robot in Gazebo, tf, rviz2, navigation2, and a node to publish /feed_vel

- nav2_amcl: AMCL package with AMCL pose confidence, and contact with Partial ICP

- localization_server, and localization_server_msgs are Partial ICP, and its msg, respectively  

To run the proto_bot in simulation and test localization, do step-by-step as below: 
  - git clone package to your PC
  
  - Replace "original nav2_amcl in navigation2" by "nav2_amcl in this repository"
  
  - Do not forget to change robotPosePath (in icpLocalization.cpp) to absolute directory of your laptop

  - Build relevant packages in the relevant workspaces 

  - In Termial 1: ros2 launch proto_bot proto_exc.launch.py

    => robot description, gazebo, rviz2, and navigation2 will automatically started => set initial pose of the robot in RVIZ

  - [In the case: saved pose in yaml file is not same as the current pose of the robot] The pose in "localization_server/robotPose/robot_pose.yaml" will be automatically updated by a good AMCL pose (if AMCL pose's confidence **higher than 0.9**) after you set initial pose. OR, you can also change to the current pose manually

  - In Terminal 2: ros2 launch localization_server localization_correct.launch.py

    
## Notes:
- You do not need to care about turtblebot3 or nav2_bringup, you can also remove GAZEBO_MODEL_PATH in bashrc (this is not necessary)

- If the error related to cycletimes happened => please install rmw-cyclonedds-cpp

- [In the case: saved pose in yaml file is not same as the current pose of the robot] At this time, the pose in "localization_server/robotPose/robot_pose.yaml" will be automatically updated by a good AMCL pose (if AMCL pose's confidence **higher than 0.9**) after you set initial pose. OR, (you can also change to the current pose manually every time before running Terminal 2). Later, we can update by other ways 

- Check "virtualMax" and "rangeCutoff" in "icpLocalization.cpp" for different maps. At this moment, we use fixed range for partial ICP. Later, we must replace fixed range by the maximum number of data. Here’s an example: get the real scan data in all angle, and check the number of data until the maximum number of data is reached → the distance from the furthest scan point to the position of the robot (or lidar) is used as the range to extract partial map and get virtual scan.
  
- In "icpLocalization.cpp", ro2Li = 0.36 is the length from origin of the robot to lidar (to consider partial map in lidar frame). If your scan data is in base frame, you should change it to 0.0 (Maybe you need to change it in the future when you apply to real robot. However, at this moment, it should be 0.36 if you run proto_bot in gazebo)

- Upload data gathering and script to run robot and subscribe related topics for re-evaluation => to this repository

## Publications:
_Check out our paper for more details of the work in this repository. And, please cite our paper if you are using this package for your work:_

**Nguyen Van Toan, and Jo Jaewon, "Integrated Confidence-Aware Localization for Indoor Mobile Robots using Two-Dimensional Laser Scans,"**





















