cmake_minimum_required(VERSION 3.8)
project(localization_server)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(laser_geometry REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(localization_server_msgs REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

include_directories(
                include
                yaml-cpp
                /usr/include/yaml-cpp
                ${PROJECT_NAME}
                ${PCL_INCLUDE_DIRS} 
)

add_executable(robot_pose_publisher 
                src/robot_pose_publisher.cpp
                include/localization_server/robot_pose_publisher.hpp
)
ament_target_dependencies(robot_pose_publisher rclcpp geometry_msgs tf2_ros yaml-cpp tf2_geometry_msgs tf2)

add_executable(icp_localization_server
                src/icpLocalization.cpp
                include/localization_server/icpLocalization.hpp 
              )
ament_target_dependencies(icp_localization_server rclcpp localization_server_msgs geometry_msgs tf2_ros yaml-cpp tf2_geometry_msgs tf2 pcl_conversions nav_msgs nav2_costmap_2d pcl_ros laser_geometry sensor_msgs)     
target_link_libraries(icp_localization_server yaml-cpp) 

#add_executable(icp_pose_correction
#                src/poseCorrection.cpp
#                include/localization_server/poseCorrection.hpp)    
#ament_target_dependencies(icp_pose_correction rclcpp localization_server_msgs geometry_msgs tf2_ros yaml-cpp tf2_geometry_msgs tf2)
#target_link_libraries(icp_pose_correction yaml-cpp)   

#install(TARGETS
#          robot_pose_publisher
#          icp_localization_server
#          icp_pose_correction
#          DESTINATION lib/${PROJECT_NAME}) 

install(TARGETS
          robot_pose_publisher
          icp_localization_server
          DESTINATION lib/${PROJECT_NAME}) 

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
