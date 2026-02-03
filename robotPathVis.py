import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Point, PoseWithCovarianceStamped
from gazebo_msgs.msg import LinkStates
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from visualization_msgs.msg import Marker
from math import atan2

class RobotPoseSaver(Node):
    def __init__(self):
        super().__init__('robot_pose_saver')

        # Define QoS profile
        qos_profile = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)

        # Subscribe to the /proto_bot/link_states (ground truth pose from Gazebo)
        self.ground_truth_sub = self.create_subscription(LinkStates,'/proto_bot/link_states',self.link_states_callback,qos_profile)

        # Subscribe to the /robot_pose (pose from /tf)
        self.robot_pose_sub = self.create_subscription(PoseStamped,'/robot_pose',self.robot_pose_callback,qos_profile)
        #self.localization_pose_sub = self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.localization_pose_callback, qos_profile) 
        
        # Save latest poses
        self.latest_ground_truth_pose = None
        self.latest_robot_pose = None

        # Path message to publish (Markers for colored paths)
        self.path_pub_ground_truth = self.create_publisher(Marker, '/ground_truth_path_marker', qos_profile)
        self.path_pub_robot = self.create_publisher(Marker, '/robot_path_marker', qos_profile)

        # Store the path of poses (for both ground truth and corrected)
        self.ground_truth_path = []
        self.robot_path = []

        # Set the frame_id (should match the frame used in RViz)
        self.frame_id = 'map'
        
        self.data_file_path = 'robot_poses.txt'
        
    '''def localization_pose_callback(self, msg):
        #print(" localization OK ...", msg.pose.covariance[35])
        position = msg.pose.pose.position
        orientation = msg.pose.pose.orientation

        # Convert quaternion to yaw (theta) using atan2 for yaw angle
        _, _, theta_2 = self.quaternion_to_euler(orientation)

        # Save the corrected robot pose
        self.latest_robot_pose = (position.x, position.y, theta_2)

        # Store the corrected robot pose in the path
        self.robot_path.append((position.x, position.y))

        # If we have both poses, save them to file and publish the paths
        if self.latest_ground_truth_pose is not None:
            self.save_poses_to_file()
            self.publish_paths()'''

    def link_states_callback(self, msg: LinkStates):
        """
        This callback is triggered when a new message from /proto_bot/link_states is received.
        """
        try:
            # Extract the robot's root (base_link) position from Gazebo's ground truth
            robot_index = msg.name.index('proto_bot::base_footprint')
            position = msg.pose[robot_index].position
            orientation = msg.pose[robot_index].orientation

            # Convert quaternion to yaw (theta) using atan2 for yaw angle
            _, _, theta_1 = self.quaternion_to_euler(orientation)

            # Save the ground truth pose
            self.latest_ground_truth_pose = (position.x + 2.0, position.y + 0.456, theta_1)

            # Store the ground truth pose in the path
            self.ground_truth_path.append((position.x + 2.0, position.y + 0.456))

            # If we have both poses, save them to file and publish the paths
            if self.latest_robot_pose is not None:
                self.save_poses_to_file()
                self.publish_paths()

        except ValueError:
            self.get_logger().warn("No base_footprint found in link states message.")

    def robot_pose_callback(self, msg: PoseStamped):
        """
        This callback is triggered when a new message from /robot_pose is received.
        """
        position = msg.pose.position
        orientation = msg.pose.orientation

        # Convert quaternion to yaw (theta) using atan2 for yaw angle
        _, _, theta_2 = self.quaternion_to_euler(orientation)

        # Save the corrected robot pose
        self.latest_robot_pose = (position.x, position.y, theta_2)

        # Store the corrected robot pose in the path
        self.robot_path.append((position.x, position.y))

        # If we have both poses, save them to file and publish the paths
        if self.latest_ground_truth_pose is not None:
            self.save_poses_to_file()
            self.publish_paths()

    def save_poses_to_file(self):
        """
        Save both ground truth and corrected robot poses to the file in the desired format.
        """
        x_1, y_1, theta_1 = self.latest_ground_truth_pose
        x_2, y_2, theta_2 = self.latest_robot_pose

        # Save to the file
        with open(self.data_file_path, 'a') as file:
            file.write(f"{x_1} {y_1} {theta_1} {x_2} {y_2} {theta_2}\n")

        self.get_logger().info(f"Saved poses: {x_1} {y_1} {theta_1} {x_2} {y_2} {theta_2}")

    def publish_paths(self):
        """
        Publish both ground truth and corrected paths to RViz with different colors.
        """
        # Create ground truth path marker
        ground_truth_marker = Marker()
        ground_truth_marker.header.frame_id = self.frame_id
        ground_truth_marker.header.stamp = self.get_clock().now().to_msg()
        ground_truth_marker.ns = 'ground_truth_path'
        ground_truth_marker.id = 0
        ground_truth_marker.type = Marker.LINE_STRIP
        ground_truth_marker.action = Marker.ADD
        ground_truth_marker.scale.x = 0.1  # Line width

        # Set color for ground truth path (green)
        ground_truth_marker.color.r = 0.0
        ground_truth_marker.color.g = 1.0
        ground_truth_marker.color.b = 0.0
        ground_truth_marker.color.a = 1.0

        # Add points to ground truth path marker
        for point in self.ground_truth_path:
            p = Point()
            p.x, p.y = point
            p.z = 0.0
            ground_truth_marker.points.append(p)

        # Create robot path marker
        robot_marker = Marker()
        robot_marker.header.frame_id = self.frame_id
        robot_marker.header.stamp = self.get_clock().now().to_msg()
        robot_marker.ns = 'robot_path'
        robot_marker.id = 1
        robot_marker.type = Marker.LINE_STRIP
        robot_marker.action = Marker.ADD
        robot_marker.scale.x = 0.1  # Line width

        # Set color for robot path (blue)
        robot_marker.color.r = 0.0
        robot_marker.color.g = 0.0
        robot_marker.color.b = 1.0
        robot_marker.color.a = 1.0

        # Add points to robot path marker
        for point in self.robot_path:
            p = Point()
            p.x, p.y = point
            p.z = 0.0
            robot_marker.points.append(p)

        # Publish markers to RViz
        self.path_pub_ground_truth.publish(ground_truth_marker)
        self.path_pub_robot.publish(robot_marker)

        self.get_logger().info(f"Published paths: Ground Truth ({len(self.ground_truth_path)} points), Robot ({len(self.robot_path)} points)")


    def quaternion_to_euler(self, orientation):
        """
        Convert quaternion orientation to Euler angles (roll, pitch, yaw).
        """
        qx, qy, qz, qw = orientation.x, orientation.y, orientation.z, orientation.w

        # Yaw (theta) calculation
        yaw = atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
        return 0.0, 0.0, yaw


def main(args=None):
    rclpy.init(args=args)

    # Create the RobotPoseSaver node
    pose_saver = RobotPoseSaver()

    # Spin the node to process incoming messages
    try:
        rclpy.spin(pose_saver)
    except KeyboardInterrupt:
        pass
    finally:
        # Destroy the node explicitly (optional, done automatically by rclpy when exiting)
        pose_saver.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()
