from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution, TextSubstitution
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression

def generate_launch_description():
    return LaunchDescription([
    
    	# Robot Pose Publisher
		Node(
		package='localization_server',
		executable='robot_pose_publisher',
		name='robot_pose_publisher'),
        
    	# ICP Localization (// OLD: Scan Re-registration) 
		Node(
		package='localization_server',
		executable='icp_localization_server',
		name='icp_localization_server')
        
    	# Robot Pose Correction
		#Node(
		#package='localization_server',
		#executable='icp_pose_correction',
		#name='icp_pose_correction')
    ])
    
