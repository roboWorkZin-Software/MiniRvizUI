import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.conditions import UnlessCondition
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import ThisLaunchFileDir
from launch.actions import ExecuteProcess
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():

    return LaunchDescription([
            DeclareLaunchArgument(
                'odom_topic',
                default_value='/odom_rf2o',
                description='RF2O odometry output topic.',
            ),
            DeclareLaunchArgument(
                'publish_tf',
                default_value='true',
                description='Whether RF2O publishes odom -> base_link.',
            ),
            DeclareLaunchArgument(
                'motion_confidence_threshold',
                default_value='2000.0',
                description=(
                    'Maximum covariance-normalized RF2O increment score; '
                    'derived from recorded stationary and motion scans.'
                ),
            ),

            Node(
                package='rf2o_laser_odometry',
                executable='rf2o_laser_odometry_node',
                name='rf2o_laser_odometry',
                output='screen',
                parameters=[{
                    'laser_scan_topic' : '/scan',
                    'odom_topic' : LaunchConfiguration('odom_topic'),
                    'publish_tf' : ParameterValue(
                        LaunchConfiguration('publish_tf'),
                        value_type=bool,
                    ),
                    'base_frame_id' : 'base_link',
                    'odom_frame_id' : 'odom',
                    'init_pose_from_topic' : '',
                    'freq' : 13.0,
                    'motion_confidence_threshold': ParameterValue(
                        LaunchConfiguration('motion_confidence_threshold'),
                        value_type=float,
                    )}],
            ),
    ])
