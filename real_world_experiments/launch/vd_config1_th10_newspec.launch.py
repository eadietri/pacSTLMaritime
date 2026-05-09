#!/usr/bin/env python3
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    use_gui_arg = DeclareLaunchArgument('use_gui', default_value='false', description='Launch visualization for both vessels')

    include_args = {
        't_h': '10.0',
        'detection_method': 'pacstl',
        'use_conjunction': 'false',
        'ego_vessel_name': 'ego',
        'ego_vessel_model': 'voyager',
        'ego_vessel_pos_x': '5.0',
        'ego_vessel_pos_y': '-1.0',
        'ego_vessel_yaw': '3.14159',
        'other_vessel_name': 'other',
        'other_vessel_model': 'drillship',
        'other_vessel_pos_x': '-2.5',
        'other_vessel_pos_y': '1.5',
        'other_vessel_yaw': '-0.15',
        'use_gui': LaunchConfiguration('use_gui'),
    }

    multi_launch = os.path.join(get_package_share_directory('pacstl_vessel_experiments'), 'launch', 'multi.launch.xml')
    include = IncludeLaunchDescription(XMLLaunchDescriptionSource(multi_launch), launch_arguments=include_args.items())

    ld = LaunchDescription()
    ld.add_action(use_gui_arg)
    ld.add_action(include)
    return ld
