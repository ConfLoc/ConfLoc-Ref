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
    
        # Robot Description
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('proto_bot'),
                    'launch',
                    'proto_description.launch.py'
                ])
            ])
        ),
        
        # Feed Vel Publisher
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('proto_bot'),
                    'launch',
                    'feedVelPub.launch.py'
                ])
            ])
        ),
        
        # Navigation2 (Localization, Mapping and Navigation)       
	IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('proto_bot'),
                    'launch',
                    'proto_nav.launch.py'
                ])
            ]),
            launch_arguments={
            	 'slam': 'False',
            	 'use_sim_time': 'True',
            }.items()
        )        
        
    ])
