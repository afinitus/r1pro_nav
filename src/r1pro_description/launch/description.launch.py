"""
Launch robot_state_publisher with the R1 Pro xacro wrapper + our joint_state_bridge
so that TF is complete from map -> odom -> base_footprint -> base_link -> (all URDF links).

Skips Galaxea's legacy `body` frame entirely (that frame is only used by Galaxea's
own nav stack, which R1PROBody.d does not launch).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    urdf_path = PathJoinSubstitution([
        FindPackageShare('r1pro_description'), 'urdf', 'r1pro_nav.urdf.xacro'
    ])

    use_sim_time = LaunchConfiguration('use_sim_time')

    # Wrap Command(...) output with ParameterValue(value_type=str) so launch
    # does not try to YAML-parse the URDF XML blob as the parameter value.
    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', urdf_path]),
        value_type=str,
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': use_sim_time,
                'publish_frequency': 50.0,
            }],
        ),
        Node(
            package='r1pro_description',
            executable='joint_state_bridge',
            name='joint_state_bridge',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ),
    ])
