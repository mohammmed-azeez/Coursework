#!/usr/bin/env python3
"""
Main Launch File for COMP4034 Coursework

Launches:
- Map server (with cwk_map.yaml)
- AMCL localization
- Nav2 navigation stack
- Perception node
- Explorer node
- Marker publisher node

Author: COMP4034 Student
ROS2 Humble | TurtleBot3 Burger
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Generate launch description for autonomous treasure hunt system."""
    
    # Package directories
    pkg_comp4034_cwk = get_package_share_directory('comp4034_cwk')
    pkg_nav2_bringup = get_package_share_directory('nav2_bringup')
    
    # ========================================================================
    # Launch Arguments
    # ========================================================================
    
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation clock if true'
    )
    
    map_arg = DeclareLaunchArgument(
        'map',
        default_value=os.path.join(pkg_comp4034_cwk, 'config', 'cwk_map.yaml'),
        description='Full path to map yaml file'
    )
    
    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(pkg_comp4034_cwk, 'config', 'nav2_params.yaml'),
        description='Full path to Nav2 params file'
    )
    

    
    rviz_config_arg = DeclareLaunchArgument(
        'rviz_config',
        default_value=os.path.join(pkg_comp4034_cwk, 'rviz', 'cwk_config.rviz'),
        description='Full path to RViz config file'
    )
    
    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Whether to launch RViz'
    )
    
    # Launch configurations
    use_sim_time = LaunchConfiguration('use_sim_time')
    map_yaml_file = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')

    rviz_config_file = LaunchConfiguration('rviz_config')
    use_rviz = LaunchConfiguration('use_rviz')
    
    # ========================================================================
    # Nav2 Bringup (includes map_server, amcl, and all Nav2 lifecycle nodes)
    # ========================================================================
    
    nav2_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2_bringup, 'launch', 'bringup_launch.py')
        ),
        launch_arguments={
            'map': map_yaml_file,
            'use_sim_time': use_sim_time,
            'params_file': params_file,
            'autostart': 'true'
        }.items()
    )
    
    # ========================================================================
    # Perception Node
    # ========================================================================
    
    perception_node = Node(
        package='comp4034_cwk',
        executable='perception_node',
        name='perception_node',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time
        }]
    )
    
    # ========================================================================
    # Explorer Node
    # ========================================================================
    
    explorer_node = Node(
        package='comp4034_cwk',
        executable='explorer_node',
        name='explorer_node',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'waypoints_file': os.path.join(pkg_comp4034_cwk, 'config', 'waypoints.yaml'),
            'safe_distance': 0.25,
            'stand_off_distance': 0.8,
            'mission_timeout': 290.0,
            'duplicate_threshold': 0.5
        }]
    )
    
    # ========================================================================
    # Marker Publisher Node
    # ========================================================================
    
    marker_publisher_node = Node(
        package='comp4034_cwk',
        executable='marker_publisher',
        name='marker_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'marker_scale': 0.2,
            'text_height': 0.4,
            'duplicate_radius': 0.3
        }]
    )
    
    # ========================================================================
    # RViz
    # ========================================================================
    
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file],
        parameters=[{
            'use_sim_time': use_sim_time
        }],
        condition=IfCondition(use_rviz)
    )
    
    # ========================================================================
    # Launch Description
    # ========================================================================
    
    return LaunchDescription([
        # Arguments
        use_sim_time_arg,
        map_arg,
        params_file_arg,

        rviz_config_arg,
        use_rviz_arg,
        
        # Nav2 stack (includes map_server and AMCL)
        nav2_bringup,
        
        # Coursework nodes
        perception_node,
        explorer_node,
        marker_publisher_node,
        
        # Visualization
        rviz_node
    ])
