from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.substitutions import LaunchConfiguration, EnvironmentVariable
from launch.conditions import IfCondition
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    floam_share_dir = get_package_share_directory('floam_ros2')
    rviz_config_path = os.path.join(floam_share_dir, 'rviz', 'floam_mapping.rviz')
    print("###floam_share_dir: ", floam_share_dir)
    print("###rviz_config_path: ", rviz_config_path)

    return LaunchDescription([
        # Declare RViz toggle argument
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('scan_line', default_value='64'),
        DeclareLaunchArgument('scan_period', default_value='0.1'),
        DeclareLaunchArgument('vertical_angle', default_value='2.0'),
        DeclareLaunchArgument('max_dis', default_value='90.0'),
        DeclareLaunchArgument('min_dis', default_value='3.0'),
        DeclareLaunchArgument('map_resolution', default_value='0.4'),
        
        # Floam nodes with parameters
        Node(
            package='floam_ros2',
            executable='floam_odom_estimation_node',
            name='floam_odom_estimation_node',
            output='screen',
            parameters=[{'scan_line': LaunchConfiguration('scan_line'),
                         'scan_period': LaunchConfiguration('scan_period'),
                         'vertical_angle': LaunchConfiguration('vertical_angle'),
                         'max_dis': LaunchConfiguration('max_dis'),
                         'min_dis': LaunchConfiguration('min_dis'),
                         'map_resolution': LaunchConfiguration('map_resolution')
            }]
        ),

        Node(
            package='floam_ros2',
            executable='floam_laser_processing_node',
            name='floam_laser_processing_node',
            output='screen',
            parameters=[{'scan_line': LaunchConfiguration('scan_line'),
                         'scan_period': LaunchConfiguration('scan_period'),
                         'vertical_angle': LaunchConfiguration('vertical_angle'),
                         'max_dis': LaunchConfiguration('max_dis'),
                         'min_dis': LaunchConfiguration('min_dis')
            }]
        ),
        
         Node(
            package='floam_ros2',
            executable='floam_laser_mapping_node',
            name='floam_laser_mapping_node',
            output='screen',
            parameters=[{'scan_line': LaunchConfiguration('scan_line'),
                         'scan_period': LaunchConfiguration('scan_period'),
                         'vertical_angle': LaunchConfiguration('vertical_angle'),
                         'max_dis': LaunchConfiguration('max_dis'),
                         'min_dis': LaunchConfiguration('min_dis'),
                         'map_resolution': LaunchConfiguration('map_resolution')
            }]
        ),

        # Static transform publisher
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='word2map_tf',
            arguments=['0', '0', '0', '0', '0', '0', 'world', 'map'],
            output='screen'
        ),

        # RViz (conditionally launched)
        GroupAction([
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz',
                arguments=['-d', rviz_config_path],
                output='screen'
            )
        ], condition=IfCondition(LaunchConfiguration('rviz'))),

    ])
