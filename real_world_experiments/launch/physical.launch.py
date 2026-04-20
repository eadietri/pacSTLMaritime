from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    # Declare launch arguments
    ego_vessel_name_arg = DeclareLaunchArgument(
        'ego_vessel_name', default_value='voyager',
        description='Name of the ego vessel'
    )
    other_vessel_name_arg = DeclareLaunchArgument(
        'other_vessel_name', default_value='drillship',
        description='Name of the other vessel'
    )
    t_h_arg = DeclareLaunchArgument(
        't_h', default_value='10.0',
        description='Time horizon for pacstl node'
    )
    t_c_arg = DeclareLaunchArgument(
        't_c', default_value='12.5',
        description='t_c value for tcpa in pacstl node'
    )
    configuration_arg = DeclareLaunchArgument(
        'configuration', default_value='VD',
        description='Configuration type for the experiment (VD or DD)'
    )
    detection_method_arg = DeclareLaunchArgument(
        'detection_method', default_value='stl',
        description='Method for collision detection (pacstl, stl, tcpa)'
    )
    use_conjunction_arg = DeclareLaunchArgument(
        'use_conjunction', default_value='false',
        description='Whether to use conjunction analysis for detection'
    )
    use_waves_arg = DeclareLaunchArgument(
        'use_waves', default_value='false',
        description='Whether to consider wave effects in the experiment'
    )

    pacstl_node = Node(
        package='pacstl_vessel_experiments',
        executable='run_monitoring.py',
        name='pacstl_node',
        output='screen',
        parameters=[{
            'ego_vessel_name': LaunchConfiguration('ego_vessel_name'),
            'other_vessel_name': LaunchConfiguration('other_vessel_name'),
            'configuration': LaunchConfiguration('configuration'),
            'detection_method': LaunchConfiguration('detection_method'),
            't_h': LaunchConfiguration('t_h'),
            't_c': LaunchConfiguration('t_c'),
            'use_conjunction': ParameterValue(
                LaunchConfiguration('use_conjunction'), value_type=bool
            ),
            'use_waves': ParameterValue(
                LaunchConfiguration('use_waves'), value_type=bool
            ),
        }],
    )

    return LaunchDescription([
        ego_vessel_name_arg,
        other_vessel_name_arg,
        t_h_arg,
        t_c_arg,
        configuration_arg,
        detection_method_arg,
        use_conjunction_arg,
        use_waves_arg,
        pacstl_node,
    ])