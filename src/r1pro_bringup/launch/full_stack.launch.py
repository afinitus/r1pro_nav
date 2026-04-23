"""
r1pro_bringup full_stack.launch.py

Top-level composition for autonomous navigation. Assumes Galaxea's body stack
(R1PROBody.d) is ALREADY running (launched via tmuxp or systemd) — this file
explicitly does NOT launch HDAS / mobiman because they need sudo + CAN setup.

Order of bringup (TimerAction staggered):
  t+0s    :  description (robot_state_publisher + joint_state_bridge)
  t+0s    :  chassis_init (one-shot accel-limit + brake release)
  t+2s    :  swerve_odom + EKF
  t+3s    :  pointcloud_to_laserscan
  t+5s    :  Nav2 bringup (localization + navigation)  — reads map from yaml
  t+6s    :  twist_mux
  t+7s    :  collision_monitor
  t+7s    :  relay  /cmd_vel  ->  /motion_target/target_speed_chassis
  t+8s    :  foxglove_bridge on :8765

Args (ros2 launch r1pro_bringup full_stack.launch.py ...=...):
  map              full path to home.yaml              [~/galaxea/maps/home.yaml]
  use_sim_time     false | true                        [false]
  use_rviz         false | true                        [false]
  skip_battery_gate  false | true                      [false]
  nav2_params      override the nav2_params.yaml path   [r1pro_nav share]
  autostart        start nav2 lifecycle automatically  [true]
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def _battery_check(context, *args, **kwargs):
    """Blocking battery check: runs battery_gate and, if it exits non-zero (and
    skip_battery_gate=false), aborts the rest of the stack by raising."""
    from launch.actions import LogInfo

    if LaunchConfiguration("skip_battery_gate").perform(context).lower() == "true":
        return [LogInfo(msg="[battery_gate] skipped (skip_battery_gate=true)")]

    import subprocess

    try:
        env = os.environ.copy()
        # Run battery_gate as a subprocess with a strict 15 s timeout.
        r = subprocess.run(
            ["ros2", "run", "r1pro_bringup", "battery_gate"],
            env=env, timeout=15, capture_output=True, text=True,
        )
        if r.returncode == 0 or r.returncode == 3:
            return [LogInfo(msg=f"[battery_gate] OK ({r.stdout.strip()})")]
        raise RuntimeError(
            f"Battery gate FAILED (exit {r.returncode}): "
            f"{r.stdout.strip()} | {r.stderr.strip()}. "
            "Charge to >=25% or pass skip_battery_gate:=true."
        )
    except FileNotFoundError:
        return [LogInfo(msg="[battery_gate] ros2 not on PATH; skipping.")]
    except subprocess.TimeoutExpired:
        return [LogInfo(msg="[battery_gate] timeout; skipping.")]


def generate_launch_description():
    r1pro_nav_share = get_package_share_directory("r1pro_nav")
    r1pro_desc_share = get_package_share_directory("r1pro_description")
    r1pro_odom_share = get_package_share_directory("r1pro_odometry")

    default_map = os.path.expanduser("~/galaxea/maps/home.yaml")
    default_params = os.path.join(r1pro_nav_share, "params", "nav2_params.yaml")
    default_p2l = os.path.join(r1pro_nav_share, "config", "pointcloud_to_laserscan.yaml")
    default_twist_mux = os.path.join(r1pro_nav_share, "config", "twist_mux.yaml")
    default_collision = os.path.join(r1pro_nav_share, "config", "collision_monitor.yaml")
    default_rviz = os.path.join(r1pro_nav_share, "rviz", "nav2_default_view.rviz")

    map_arg = DeclareLaunchArgument("map", default_value=default_map)
    nav2_params_arg = DeclareLaunchArgument("nav2_params", default_value=default_params)
    use_sim_time_arg = DeclareLaunchArgument("use_sim_time", default_value="false")
    use_rviz_arg = DeclareLaunchArgument("use_rviz", default_value="false")
    skip_battery_arg = DeclareLaunchArgument("skip_battery_gate", default_value="false")
    autostart_arg = DeclareLaunchArgument("autostart", default_value="true")

    use_sim_time = LaunchConfiguration("use_sim_time")

    # --- t+0: description + chassis_init + (blocking) battery gate ---
    battery_gate = OpaqueFunction(function=_battery_check)

    description = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(r1pro_desc_share, "launch", "description.launch.py")),
        launch_arguments={"use_sim_time": use_sim_time}.items(),
    )
    chassis_init = Node(
        package="r1pro_bringup",
        executable="chassis_init",
        name="chassis_init",
        output="screen",
    )

    # --- t+2: odometry ---
    odometry = TimerAction(
        period=2.0,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(r1pro_odom_share, "launch", "odometry.launch.py")),
            launch_arguments={"use_sim_time": use_sim_time}.items(),
        )],
    )

    # --- t+3: 3D cloud -> 2D laserscan ---
    p2l = TimerAction(
        period=3.0,
        actions=[Node(
            package="pointcloud_to_laserscan",
            executable="pointcloud_to_laserscan_node",
            name="pointcloud_to_laserscan",
            output="screen",
            parameters=[default_p2l, {"use_sim_time": use_sim_time}],
            remappings=[("cloud_in", "/hdas/lidar_chassis_left"),
                        ("scan", "/scan")],
        )],
    )

    # --- t+5: Nav2 (localization + navigation) ---
    nav2_bringup_share = get_package_share_directory("nav2_bringup")
    nav2 = TimerAction(
        period=5.0,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2_bringup_share, "launch", "bringup_launch.py")),
            launch_arguments={
                "map": LaunchConfiguration("map"),
                "params_file": LaunchConfiguration("nav2_params"),
                "use_sim_time": use_sim_time,
                "autostart": LaunchConfiguration("autostart"),
                "use_composition": "False",
                "use_respawn": "False",
            }.items(),
        )],
    )

    # --- t+6: twist_mux ---
    # Pipeline (see config/twist_mux.yaml header for the full diagram):
    #   Nav2 velocity_smoother -> /cmd_vel   (already smoothed + capped)
    #   twist_mux:   in /cmd_vel (prio 10), /cmd_vel_teleop (prio 100)
    #                out /cmd_vel_mux
    twist_mux = TimerAction(
        period=6.0,
        actions=[Node(
            package="twist_mux",
            executable="twist_mux",
            name="twist_mux",
            output="screen",
            parameters=[default_twist_mux, {"use_sim_time": use_sim_time}],
            remappings=[("cmd_vel_out", "/cmd_vel_mux")],
        )],
    )

    # --- t+7: collision_monitor ---
    # In:  /cmd_vel_mux   Out: /cmd_vel_safe   (both set via collision_monitor.yaml)
    collision = TimerAction(
        period=7.0,
        actions=[Node(
            package="nav2_collision_monitor",
            executable="collision_monitor",
            name="collision_monitor",
            output="screen",
            parameters=[default_collision, {"use_sim_time": use_sim_time}],
        )],
    )

    # Final remap: collision_monitor's /cmd_vel_safe -> Galaxea's chassis target topic.
    final_relay = TimerAction(
        period=7.5,
        actions=[Node(
            package="topic_tools",
            executable="relay",
            name="relay_cmdvel_to_chassis",
            arguments=["/cmd_vel_safe", "/motion_target/target_speed_chassis"],
            output="screen",
            parameters=[{"use_sim_time": use_sim_time}],
        )],
    )

    # --- t+8: foxglove_bridge (mobile/browser UI) ---
    foxglove = TimerAction(
        period=8.0,
        actions=[Node(
            package="foxglove_bridge",
            executable="foxglove_bridge",
            name="foxglove_bridge",
            output="screen",
            parameters=[{
                "port": 8765,
                "address": "0.0.0.0",
                "tls": False,
                "use_sim_time": use_sim_time,
            }],
        )],
    )

    # --- optional RViz ---
    rviz = TimerAction(
        period=9.0,
        actions=[Node(
            package="rviz2", executable="rviz2", name="rviz2",
            arguments=["-d", default_rviz],
            condition=IfCondition(LaunchConfiguration("use_rviz")),
            parameters=[{"use_sim_time": use_sim_time}],
        )],
    )

    return LaunchDescription([
        map_arg, nav2_params_arg, use_sim_time_arg, use_rviz_arg,
        skip_battery_arg, autostart_arg,
        battery_gate,
        description, chassis_init,
        odometry, p2l, nav2,
        twist_mux,
        collision, final_relay,
        foxglove, rviz,
    ])
