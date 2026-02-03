#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped
from gazebo_msgs.msg import ModelStates, LinkStates
import time
import math
from scipy.spatial.transform import Rotation as R
#from tf2_ros import Buffer, TransformListener, LookupException, ConnectivityException, ExtrapolationException
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rosgraph_msgs.msg import Clock
import numpy as np
from localization_server_msgs.msg import LocalizationStates

class Localization_Error_Data(Node):
    def __init__(self):
        super().__init__('localization_error_data')
        
        if self.get_parameter("use_sim_time").value:
            self.get_logger().info(f'use_sim_time: {self.get_parameter("use_sim_time").value}')
        else:
            self.get_logger().info("Using system time.")
            
        # Define QoS for compatibility with publisher
        qos_profile =  QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,history=HistoryPolicy.KEEP_LAST)
            
        # Publisher to send goals to the robot
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', qos_profile)  
        self.amcl_pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/amcl_pose', qos_profile)
        self.initialpose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', qos_profile)

        # Subscribers
        self.localization_pose_sub = self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.localization_pose_callback, qos_profile)  	# Estimated pose from AMCL
        #self.ground_truth_sub = self.create_subscription(ModelStates, '/proto_bot/model_states_demo', self.ground_truth_callback, qos_profile)  	# Ground truth pose from Gazebo for whole robot model
        self.ground_truth_sub = self.create_subscription(LinkStates, '/proto_bot/link_states', self.link_states_callback, qos_profile) 			# Ground truth pose from Gazebo for links

        # Variables to hold current and ground truth poses
        self.current_pose = None
        self.ground_truth_pose = None

        # Initialize tf buffer and listener
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # Subscriber to the /robot_pose topic
        self.robot_pose_sub = self.create_subscription(PoseStamped, '/robot_pose', self.robot_pose_callback, qos_profile)
        self.current_robot_pose = None
        # Subscriber to /clock to get the simulation time
        self.clock_sub = self.create_subscription(Clock, '/clock', self.clock_callback, qos_profile=QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        
        '''while self.current_robot_pose == None:
            try:
                # Lookup the transformation from 'map' to 'base_link'
                transform = self.tf_buffer.lookup_transform('map','base_link', self.get_clock().now())
                # Create a Pose from the transform
                self.current_robot_pose = transform.transform
                self.get_logger().info(f"Current Robot Pose: {self.current_robot_pose}")
            except TransformException as e:
                self.get_logger().error(f"Could not transform base_link to map: {e}")   '''     	

        # State variables
        self.start_pose = None
        self.goal_pose = None
        self.error_threshold = 1.5  
        self.is_moving = False
        self.waiting_at_start = False
        self.recording_data = False
        self.error_added = False
        self.localization_timestamp = None
        self.ground_truth_timestamp = None
        self.last_clock_time = None
        self.timestamp_threshold = 5.0  # seconds
        #self.robot_name = 'proto_bot' 

        #self.AMCL_covariance_trace = None
        #self.AMCL_covariance_frobenius = None
        #self.AMCL_covariance_largest = None
        self.AMCL_confidence = None        
        self.icp_sub =  self.create_subscription(LocalizationStates, '/localization_states', self.icp_correction, qos_profile)
        self.icp_conrespondence = None
        self.icp_fitness = None

        self.pose_timer = self.create_timer(0.1, self.pose_tracking_callback)

    def icp_correction(self, msg):
        #print("OK ...", msg.correspondence_ratio, msg.fitness_score)
        self.icp_conrespondence = msg.correspondence_ratio
        self.icp_fitness = msg.fitness_score
        
    def clock_callback(self, msg):
        # This will store the latest simulation time
        #print("Clock ok ...")
        self.last_clock_time = msg.clock
        #self.get_logger().info(f"Current simulation time: {self.last_clock_time.sec}.{self.last_clock_time.nanosec}")


    def robot_pose_callback(self, msg):
        """Callback for /robot_pose subscriber. Stores the latest robot position."""
        #print("Robot pose OK ...")
        self.current_robot_pose = msg.pose

    def localization_pose_callback(self, msg):
        #print(" localization OK ...", msg.pose.covariance[35])
        self.localization_timestamp = msg.header.stamp
        self.current_pose = msg.pose.pose
        self.AMCL_confidence = msg.pose.covariance[35]
        '''cov_matrix = np.array(msg.pose.covariance).reshape(6, 6)
        self.AMCL_covariance_trace = np.trace(cov_matrix)
        self.AMCL_covariance_frobenius = np.linalg.norm(cov_matrix, 'fro')
        # Calculate Eigenvalues
        eigenvalues = np.linalg.eigvals(cov_matrix)
        largest_eigenvalue = np.max(eigenvalues)
        self.AMCL_covariance_largest = largest_eigenvalue'''
        #print(" localization OK ...", self.AMCL_covariance_trace, self.AMCL_covariance_frobenius,self.AMCL_covariance_largest)
    '''def ground_truth_callback(self, msg):
        try:
            index = msg.name.index(self.robot_name)
            self.ground_truth_pose = msg.pose[index]
        except ValueError:
            self.get_logger().error(f'Robot name "{self.robot_name}" not found in /model_states')'''
            
    def link_states_callback(self, msg):
        #print("Ground truth ok ...")
        try:
            # Get the index of the base_footprint
            index = msg.name.index("proto_bot::base_footprint")  
            self.ground_truth_pose = msg.pose[index]  
            self.ground_truth_timestamp = self.last_clock_time
            # Log the base_footprint pose
            #self.get_logger().info(f"Base Footprint Pose: {self.ground_truth_pose}")
        except ValueError:
            self.get_logger().error(f'Link "base_footprint" not found in /link_states')

    def send_pose(self, pose):
        self.get_logger().info(f'Sending pose: {pose}')
        self.goal_pub.publish(pose)

    def start_movement(self, start_pose, goal_pose):
        """Begins the robot's movement from start_pose to goal_pose."""
        self.start_pose = start_pose
        self.goal_pose = goal_pose
        self.send_pose(start_pose)
        self.is_moving = True
        self.get_logger().info("Starting movement.")
        
    def pose_tracking_callback(self):
        """Periodically called to track pose and update movement logic."""
        if not self.is_moving:
            return

        '''try:
            # Lookup the transformation from 'map' to 'base_link'
            transform = self.tf_buffer.lookup_transform(
                target_frame='map',  		# The frame you want the pose in
                source_frame='base_link',  	# The robot's frame
                time=self.get_clock().now()
            )
            # Create a Pose from the transform
            self.current_robot_pose = transform.transform
            self.get_logger().info(f"Current Robot Pose: {self.current_robot_pose}")

        except TransformException as e:
            self.get_logger().error(f"Could not transform base_link to map: {e}")'''

        # Check if we are currently waiting at the start pose
        if self.waiting_at_start and not self.recording_data:
            if self.has_reached_goal(self.start_pose):
                self.get_logger().info("Reached start pose, waiting for 1 second...")
                time.sleep(1)  # Wait for 1 second before moving to goal pose
                self.send_pose(self.goal_pose)  # Move to the goal pose
                self.recording_data = True  # Start recording data
                self.get_logger().info("Moving to goal pose.")
                self.is_moving = True  # Still moving until the goal is reached
                self.waiting_at_start = False  # Reset waiting status
        else:
            if self.has_reached_goal(self.start_pose):
                self.waiting_at_start = True  # Set waiting status once at start pose
                self.get_logger().info("Reached start pose, now waiting...")

        # Log and record pose data only while moving to the goal
        #if self.recording_data and self.current_pose and self.ground_truth_pose: 
        # and self.AMCL_covariance_trace and self.AMCL_covariance_frobenius and self.AMCL_covariance_largest: 
        if self.recording_data and self.current_pose and self.ground_truth_pose and self.icp_conrespondence and self.AMCL_confidence:
            if self.compare_timestamps():
                current_x, current_y, current_yaw = self.extract_position_and_yaw(self.current_pose)
                gt_x, gt_y, gt_yaw = self.extract_position_and_yaw(self.ground_truth_pose)

                with open('pose_data.txt', 'a') as file:
                    #file.write(f"{current_x} {current_y} {current_yaw} {gt_x} {gt_y} {gt_yaw}\n")
                    file.write(f"{current_x} {current_y} {current_yaw} {gt_x} {gt_y} {gt_yaw} {self.icp_conrespondence} {self.icp_fitness} {self.AMCL_confidence}\n")
                    #file.write(f"{current_x} {current_y} {current_yaw} {gt_x} {gt_y} {gt_yaw} {self.AMCL_covariance_trace} {self.AMCL_covariance_frobenius} {self.AMCL_covariance_largest}\n")

                if self.calculate_distance(self.start_pose.pose, self.current_robot_pose) > self.error_threshold and not self.error_added:
                    self.add_position_error()
                    self.error_added = True

                if self.has_reached_goal(self.goal_pose):
                    self.is_moving = False
                    self.recording_data = False  # Stop recording data when goal is reached
                    self.get_logger().info("Goal reached!") 
            else:
                self.get_logger().info("Skipping data saving: Timestamps do not match.")
                
    def compare_timestamps(self):
        """Compares the timestamps of AMCL pose and ground truth pose."""
        #print(f"\nTime gap: {self.ground_truth_timestamp} and {self.localization_timestamp}")
        if self.ground_truth_timestamp and self.localization_timestamp:
                ground_clock = self.ground_truth_timestamp.sec + self.ground_truth_timestamp.nanosec * 1e-9
                amcl_clock = self.localization_timestamp .sec + self.localization_timestamp .nanosec * 1e-9
                time_gap = abs(ground_clock - amcl_clock)
                if time_gap <= self.timestamp_threshold:
                    return True
                print(f"\nTime gap: {time_gap}")
        return False

    def extract_position_and_yaw(self, pose):
        """Extracts x, y, and yaw from a pose message."""
        x = pose.position.x
        y = pose.position.y
        
        quat = pose.orientation
        rotation = R.from_quat([quat.x, quat.y, quat.z, quat.w])
        _, _, yaw = rotation.as_euler('xyz', degrees=False)
        
        return x, y, yaw

    def calculate_distance(self, pose_a, pose_b):
        if pose_a and pose_b:
            dx = pose_a.position.x - pose_b.position.x
            dy = pose_a.position.y - pose_b.position.y
            return math.sqrt(dx**2 + dy**2)
        return float('inf')

    def add_position_error(self):
        """Adds a fixed error to the current localization estimate."""
        if not self.current_robot_pose:
            self.get_logger().warning("No current pose available to add error.")
            return

        error_x = 0.2
        error_y = 0.2
        error_theta = 0.5 # in radians

        modified_pose = PoseWithCovarianceStamped()
        modified_pose.header.frame_id = "map"
        modified_pose.header.stamp = self.get_clock().now().to_msg()
        modified_pose.pose.pose.position.x = self.current_robot_pose.position.x + error_x
        modified_pose.pose.pose.position.y = self.current_robot_pose.position.y + error_y

        quat = self.current_robot_pose.orientation
        current_rotation = R.from_quat([quat.x, quat.y, quat.z, quat.w])
        _, _, current_yaw = current_rotation.as_euler('xyz', degrees=False)
        new_yaw = current_yaw + error_theta
        new_rotation = R.from_euler('xyz', [0, 0, new_yaw])
        new_quat = new_rotation.as_quat()

        modified_pose.pose.pose.orientation.x = new_quat[0]
        modified_pose.pose.pose.orientation.y = new_quat[1]
        modified_pose.pose.pose.orientation.z = new_quat[2]
        modified_pose.pose.pose.orientation.w = new_quat[3]

        #self.amcl_pose_pub.publish(modified_pose)
        self.initialpose_pub.publish(modified_pose)

    def has_reached_goal(self, goal_pose):
        """Check if the robot has reached the goal position."""
        if self.current_robot_pose is None:
            self.get_logger().warning("No data from /robot_pose yet.")
            return False

        current_x = self.current_robot_pose.position.x
        current_y = self.current_robot_pose.position.y
        goal_x = goal_pose.pose.position.x
        goal_y = goal_pose.pose.position.y
        distance = math.sqrt((current_x - goal_x) ** 2 + (current_y - goal_y) ** 2)
        #self.get_logger().info(f"Distance to goal: {distance}")
        return distance < 0.2
        
def main(args=None):
    rclpy.init(args=args)
    error_observer = Localization_Error_Data()

    start_pose = PoseStamped()
    start_pose.header.frame_id = "map"
    start_pose.pose.position.x = 3.85
    start_pose.pose.position.y = 0.25
    start_pose.pose.orientation.z = 0.035
    start_pose.pose.orientation.w = 0.9999

    goal_pose = PoseStamped()
    goal_pose.header.frame_id = "map"
    goal_pose.pose.position.x = -2.85
    goal_pose.pose.position.y = -0.35
    goal_pose.pose.orientation.z = 0.045
    goal_pose.pose.orientation.w = 0.9999

    error_observer.start_movement(start_pose, goal_pose)

    rclpy.spin(error_observer)
    error_observer.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
