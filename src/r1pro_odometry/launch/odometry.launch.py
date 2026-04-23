"""
Launch swerve_odom + robot_localization EKF.

Starts the pipeline:
    /hdas/feedback_chassis  ->  swerve_odom  ->  /odometry/wheel
    /hdas/imu_chassis       ---------------------+
                                                  \\
                                 ekf_filter_node  /-> /odometry/filtered (+TF odom->base_footprint)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    ekf_yaml = PathJoinSubstitution([FindPackageShare('r1pro_nav'), 'config', 'ekf.yaml'])
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(
            package='r1pro_odometry',
            executable='swerve_odom',
            name='swerve_odom',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time, 'publish_tf': False}],
        ),
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_yaml, {'use_sim_time': use_sim_time}],
        ),
    ])
