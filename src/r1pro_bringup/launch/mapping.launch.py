"""
Mapping-mode launch. Identical to full_stack.launch.py except Nav2 localization +
navigation is REPLACED by SLAM Toolbox in mapping mode, and no /map comes from a
file. Also disables the collision_monitor + velocity smoother path so teleop RC
is the only velocity source (safer during mapping).

Use:
  ros2 launch r1pro_bringup mapping.launch.py
While a human drives the robot on RC and the map builds live.

To save the map when done:
  ros2 run nav2_map_server map_saver_cli -f ~/galaxea/maps/home \\
    --ros-args -p map_subscribe_transient_local:=true
  ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \\
    "{filename: '/home/nvidia/galaxea/maps/home_graph'}"
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    r1pro_nav_share = get_package_share_directory("r1pro_nav")
    r1pro_desc_share = get_package_share_directory("r1pro_description")
    r1pro_odom_share = get_package_share_directory("r1pro_odometry")

    slam_yaml = os.path.join(r1pro_nav_share, "config", "slam_toolbox_mapping.yaml")
    p2l_yaml = os.path.join(r1pro_nav_share, "config", "pointcloud_to_laserscan.yaml")
    rviz_default = os.path.join(r1pro_nav_share, "rviz", "nav2_default_view.rviz")

    use_sim_time_arg = DeclareLaunchArgument("use_sim_time", default_value="false")
    use_rviz_arg = DeclareLaunchArgument("use_rviz", default_value="true")

    use_sim_time = LaunchConfiguration("use_sim_time")

    description = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(r1pro_desc_share, "launch", "description.launch.py")),
        launch_arguments={"use_sim_time": use_sim_time}.items(),
    )
    odometry = TimerAction(period=2.0, actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(r1pro_odom_share, "launch", "odometry.launch.py")),
        launch_arguments={"use_sim_time": use_sim_time}.items(),
    )])
    p2l = TimerAction(period=3.0, actions=[Node(
        package="pointcloud_to_laserscan",
        executable="pointcloud_to_laserscan_node",
        name="pointcloud_to_laserscan",
        output="screen",
        parameters=[p2l_yaml, {"use_sim_time": use_sim_time}],
        remappings=[("cloud_in", "/hdas/lidar_chassis_left"),
                    ("scan", "/scan")],
    )])
    slam = TimerAction(period=5.0, actions=[Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        output="screen",
        parameters=[slam_yaml, {"use_sim_time": use_sim_time}],
    )])
    foxglove = TimerAction(period=6.0, actions=[Node(
        package="foxglove_bridge",
        executable="foxglove_bridge",
        name="foxglove_bridge",
        output="screen",
        parameters=[{"port": 8765, "address": "0.0.0.0", "use_sim_time": use_sim_time}],
    )])
    rviz = TimerAction(period=6.0, actions=[Node(
        package="rviz2", executable="rviz2", name="rviz2",
        arguments=["-d", rviz_default],
        condition=IfCondition(LaunchConfiguration("use_rviz")),
        parameters=[{"use_sim_time": use_sim_time}],
    )])

    return LaunchDescription([
        use_sim_time_arg, use_rviz_arg,
        description, odometry, p2l, slam, foxglove, rviz,
    ])
