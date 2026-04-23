# R1 Pro Nav2 Stack — Operator Runbook

Production-ready Nav2 replacement for Galaxea's paid navigation on the R1 Pro.
Built on upstream `nav2_bringup` + SLAM Toolbox + robot_localization + twist_mux +
pointcloud_to_laserscan, with R1-Pro-specific swerve odometry and URDF wiring.

- **Host:** NVIDIA Jetson AGX Orin 32GB (Ubuntu 22.04, ROS 2 Humble)
- **Robot:** Galaxea R1 Pro (3-wheel swerve chassis, Livox MID-360, chassis IMU)
- **Workspace:** `~/r1pro_nav_ws/`

---

## Quick Start

### 1. Prerequisites (once per machine)

```bash
# Required apt packages (already installed on this host — listed here for reference):
sudo apt update
sudo apt install -y \
  ros-humble-nav2-bringup ros-humble-navigation2 \
  ros-humble-slam-toolbox \
  ros-humble-pointcloud-to-laserscan \
  ros-humble-twist-mux ros-humble-topic-tools \
  ros-humble-robot-localization \
  ros-humble-foxglove-bridge \
  tmux tmuxp
```

### 2. Build the workspace

```bash
cd ~/r1pro_nav_ws
source /opt/ros/humble/setup.bash
source ~/galaxea/install/setup.bash   # for hdas_msg + URDF paths
colcon build
source install/setup.bash
```

### 3. Map the house (first-time only)

```bash
tmuxp load ~/r1pro_nav_ws/src/r1pro_bringup/sessions/mapping.yaml
```

- Drive the robot VERY slowly via RC (mode 2), ~0.25 m/s linear / ~0.3 rad/s angular.
- Pause ~2 s at every doorway — SLAM needs time for loop closure.
- Cover every room **twice**.
- Stay ≥ 45 cm from walls.
- No people walking near the robot while mapping.
- When the map looks complete in RViz, save it:

```bash
mkdir -p ~/galaxea/maps
ros2 run nav2_map_server map_saver_cli -f ~/galaxea/maps/home \
  --ros-args -p map_subscribe_transient_local:=true
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '/home/nvidia/galaxea/maps/home_graph'}"
```

Then shut the tmux session (`Ctrl-b :kill-session`). Verify `~/galaxea/maps/home.pgm`
has clean walls, doorways as gaps, no double walls.

### 4. Autonomous navigation (every day)

```bash
tmuxp load ~/r1pro_nav_ws/src/r1pro_bringup/sessions/nav.yaml
```

This brings up, in order:
1. Galaxea body drivers (`R1PROBody.d` tmuxp module — HDAS + mobiman)
2. Our `full_stack.launch.py` (robot description, swerve odom, EKF, SLAM, Nav2, foxglove)
3. A few monitor panes showing `/odometry/filtered`, `/scan`, `/motion_target/target_speed_chassis` rates.

Give it ~30 s to stabilize, then:

- **Click goals:** RViz → 2D Nav Goal.
- **Named goals:** `ros2 run r1pro_nav goto kitchen`
- **Sequences:** `ros2 run r1pro_nav goto_sequence kitchen living bedroom home`
- **Foxglove (browser/phone):** open <https://studio.foxglove.dev> and connect to
  `ws://<robot_ip>:8765` — add a 2D Map panel and click goals from the browser.

### 5. Adding a named waypoint

1. Drive (RC or `goto`) to the location you want to record.
2. Run `ros2 run r1pro_nav save_waypoint <name>` — records current AMCL pose.
3. Rebuild: `colcon build --packages-select r1pro_nav && source install/setup.bash`.

---

## Architecture at a glance

```
Galaxea R1PROBody.d  (HDAS + mobiman — started by Galaxea tmuxp module)
    |
    +-- /hdas/feedback_chassis   --> swerve_odom_node  --> /odometry/wheel
    +-- /hdas/imu_chassis        -->               \----> ekf_filter_node (robot_localization)
    |                                               \--->    --> /odometry/filtered
    |                                                             (publishes TF odom -> base_footprint)
    +-- /hdas/lidar_chassis_left --> pointcloud_to_laserscan --> /scan
    +-- /hdas/bms                --> battery_gate (pre-flight)
    +-- /motion_target/target_speed_chassis  <---- [chassis target input]

r1pro_description:
    robot_state_publisher  --> TF (base_link + full URDF incl. livox_frame, base_footprint)
    joint_state_bridge     --> merges per-subsystem JointStates into /joint_states

Nav2 (forked nav2_bringup as r1pro_nav):
    planner_server       = Smac 2D (MOORE)
    controller_server    = MPPI (motion_model: Omni)       --> /cmd_vel_nav
    velocity_smoother    = caps [0.6, 0.5, 1.0]            --> /cmd_vel
    amcl                 = OmniMotionModel                 (localization mode only)
    map_server           = ~/galaxea/maps/home.yaml
    bt_navigator         = nav2 default BT XML

cmd_vel pipeline:
    /cmd_vel (from Nav2 velocity_smoother)
        -> twist_mux (nav@10, teleop@100)     -> /cmd_vel_mux
        -> collision_monitor (stop + slow polygons, 3D cloud source) -> /cmd_vel_safe
        -> relay                               -> /motion_target/target_speed_chassis
```

**Three-layer speed caps** (belt-and-suspenders, identical numbers):
- MPPI controller: `vx_max 0.6, vy_max 0.5, wz_max 1.0`
- velocity_smoother: `max_velocity [0.6, 0.5, 1.0]`
- collision_monitor polygons: hard stop at 0.07 m margin around the chassis.

---

## Daily operations

### Start / stop

```bash
tmuxp load ~/r1pro_nav_ws/src/r1pro_bringup/sessions/nav.yaml

# To stop everything fast:
tmux kill-session -t r1pro_nav

# Systemd variant (only enable after 10+ clean tmuxp starts):
bash $(ros2 pkg prefix r1pro_bringup)/share/r1pro_bringup/scripts/install_systemd.sh
sudo systemctl enable r1pro-nav.service
sudo systemctl start  r1pro-nav.service
journalctl -u r1pro-nav.service -f
```

### Emergency stop

- **Fast (preferred):** flip RC to chassis mode (mode 2). Grab the stick. The twist_mux
  priority gives the RC lane precedence over Nav2 instantly.
- **Stop everything:** `Ctrl-C` in the `nav` tmux window, or
  `sudo systemctl stop r1pro-nav`.
- **Both failsafes together:** the chassis collision_monitor will trigger a hard stop
  if an obstacle enters the stop polygon (±0.40 m × ±0.35 m around base_footprint).

### Battery gate

`full_stack.launch.py` runs `battery_gate` as a pre-flight check. If `/hdas/bms`
`capital < 25 %`, launch aborts with a clear error. Override temporarily with:

```bash
ros2 launch r1pro_bringup full_stack.launch.py skip_battery_gate:=true
```

### Changing the map

Build a new map (mapping session), then:

```bash
ros2 launch r1pro_bringup full_stack.launch.py map:=/home/nvidia/galaxea/maps/<name>.yaml
```

Or edit `params/nav2_params.yaml` → `map_server.yaml_filename` to change the default.

---

## Phase 0 Recon logs

- `docs/recon.log` — static SDK findings (URDF geometry, HDAS topic defaults,
  startup profile choices). Captured without running the robot.
- `docs/recon_topics.log` — runtime topic rates + sample payloads. **Captured by
  operator** after starting R1PROBody.d:

```bash
bash $(ros2 pkg prefix r1pro_bringup)/share/r1pro_bringup/scripts/recon_topics.sh
```

---

## Phase 11 Validation Matrix

Every test produces a rosbag under `docs/validation/`. Run with:

```bash
bash $(ros2 pkg prefix r1pro_bringup)/share/r1pro_bringup/scripts/validation.sh V1
bash $(ros2 pkg prefix r1pro_bringup)/share/r1pro_bringup/scripts/validation.sh V5
# ...
```

| # | Test | Pass criterion |
|---|---|---|
| V1 | Cold start → stack ready in ≤ 30 s | `/scan`, `/odometry/filtered`, `/map` at rate; Nav2 lifecycle nodes `active` |
| V2 | RC teleop 2 m × 2 m square | EKF close to start within 0.3 m |
| V3 | Map a room | PGM walls continuous, no double walls |
| V4 | Restart + re-localize | AMCL covariance < 0.1 m² within 30 s |
| V5 | 1 m forward goal via RViz | Arrives within 0.20 m / 0.15 rad tolerance |
| V6 | Around-corner goal | Global plan sane; executes to completion |
| V7 | Stationary human in path | Stops at stop polygon, replans around |
| V8 | Human walks across path | Slows at slowdown polygon, resumes |
| V9 | `goto_sequence kitchen living bedroom home` | All 4 visited in order |
| V10 | RC override mid-goal | Nav2 yields immediately; resumes cleanly |
| V11 | Battery < 25 % | Stack refuses to launch with clear error |
| V12 | Aggressive goal | `/motion_target/target_speed_chassis` never exceeds caps |

---

## Failure modes & recoveries

| Symptom | Likely cause | Fix |
|---|---|---|
| AMCL particles teleport/explode | Wrong motion model | Verify `robot_model_type: nav2_amcl::OmniMotionModel` in `nav2_params.yaml` |
| Costmap shows robot inside walls | TF misaligned | `tf2_echo base_link livox_frame` — should read (0.157, 0.262, 0.295); then check `sensor_frame` in `local_costmap.voxel_layer.pointcloud` |
| Robot drifts when standing still | IMU bias | EKF `two_d_mode: true` (already set); raise yaw process noise |
| Controller produces zero cmd | `Omni` motion_model missing | Already set in `controller_server.FollowPath.motion_model`; check `vy_max > 0` |
| Oscillation at goal | Tolerance too tight | Relax `general_goal_checker.xy_goal_tolerance` to 0.25 |
| `/scan` jittery / floor artifacts | Wrong height band | Edit `config/pointcloud_to_laserscan.yaml` min_height / max_height |
| Galaxea nav fighting Nav2 | Wrong startup profile launched | `tmux kill-server`, relaunch `R1PROBody.d` (NOT `R1PROVRTeleopNAV.d`) |
| `cmd_vel` flowing but chassis not moving | RC in mode 2 (operator) | Flip RC to mode 5 (ECU) |
| Map has double walls | Odometry drift during mapping | Map slower; pause at doorways; consider FAST-LIO2 upgrade path |
| FAST-LIO2 won't build on Orin | Wrong CUDA arch | `-DCMAKE_CUDA_ARCHITECTURES=87` |
| Foxglove won't connect | Port 8765 blocked | `sudo ufw allow 8765/tcp` or confirm `address: 0.0.0.0` in launch |
| AMCL converges but wrong spot | No initial pose | RViz 2D Pose Estimate or publish `/initialpose` |
| Nav2 fails to activate | Missing map file | Check path in `nav2_params.yaml` `map_server.yaml_filename` |
| `goto` says "server not available" | Nav2 lifecycle not up | `ros2 lifecycle get /bt_navigator` → should be `active` |
| robot_description YAML parse error | Missing ParameterValue wrap | Already fixed in `description.launch.py` (uses `ParameterValue(value_type=str)`) |
| battery_gate reports "hdas_msg not importable" | Galaxea setup not sourced | `source ~/galaxea/install/setup.bash` before running |

---

## Things that need re-mapping

- Furniture moved significantly (> 30 cm).
- Doors that were open during mapping are now closed (or vice-versa).
- New walls / partitions added.

## Things AMCL handles fine

- People and pets moving through the space.
- Chairs pushed in/out.
- Small temporary objects.

---

## File structure

```
~/r1pro_nav_ws/
├── src/
│   ├── r1pro_nav/                     # fork of nav2_bringup
│   │   ├── launch/                    # upstream bringup launches (unchanged)
│   │   ├── params/nav2_params.yaml    # main nav2 parameters (OmniMotionModel,
│   │   │                              # MPPI Omni, Smac 2D, voxel local costmap)
│   │   ├── config/                    # R1 Pro-specific yamls
│   │   │   ├── ekf.yaml
│   │   │   ├── pointcloud_to_laserscan.yaml
│   │   │   ├── slam_toolbox_mapping.yaml
│   │   │   ├── twist_mux.yaml
│   │   │   ├── collision_monitor.yaml
│   │   │   └── waypoints.yaml
│   │   ├── rviz/nav2_default_view.rviz
│   │   └── r1pro_nav/{goto,goto_sequence,save_waypoint}.py
│   ├── r1pro_description/
│   │   ├── urdf/r1pro_nav.urdf.xacro  # thin xacro over Galaxea URDF
│   │   ├── config/sensor_mounts.yaml  # measured geometry (ground truth)
│   │   ├── launch/description.launch.py
│   │   └── r1pro_description/joint_state_bridge.py
│   ├── r1pro_odometry/
│   │   ├── r1pro_odometry/swerve_odom_node.py     # 3-wheel swerve forward kinematics
│   │   └── launch/odometry.launch.py              # swerve_odom + EKF
│   └── r1pro_bringup/
│       ├── launch/{full_stack,mapping}.launch.py
│       ├── sessions/{nav,mapping}.yaml            # tmuxp
│       ├── systemd/r1pro-nav.service
│       ├── scripts/{install_systemd,recon_topics,validation}.sh
│       └── r1pro_bringup/{battery_gate,chassis_init}.py
├── docs/
│   ├── README.md                      # this file
│   ├── recon.log
│   └── validation/                    # V1..V12 rosbags
├── build/, install/, log/              # colcon artifacts (gitignored)
└── .gitignore
```

---

## Ground-truth values (verified from Galaxea SDK, not guessed)

All distances in meters, from `base_link` frame:

| Item | Value | Source |
|---|---|---|
| LiDAR mount | (0.15711, 0.26215, 0.29465) | `lidar_chassis_left_joint` in r1_pro.urdf |
| IMU chassis | (0.00184, 0.0, 0.25135) | `imu_chassis_joint` in r1_pro.urdf |
| Wheel FL (XY) | (0.16897, 0.28) | `steer_motor_joint1` in r1_pro.urdf |
| Wheel FR (XY) | (0.16897, -0.28) | `steer_motor_joint2` in r1_pro.urdf |
| Wheel RR (XY) | (-0.32703, 0.0) | `steer_motor_joint3` in r1_pro.urdf |
| Wheel radius | 0.07 | derived (steer z 0.164 − wheel z −0.094) |
| LiDAR `frame_id` | `livox_frame` | Galaxea static_transform in R1PROVRTeleopNAV.d |
| Cmd-vel topic | `/motion_target/target_speed_chassis` | mobiman `r1_pro_chassis_control_launch.py` |
| Brake topic | `/motion_target/brake_mode` | same |
| Accel-limit topic | `/motion_target/chassis_acc_limit` | mission ground-truth table |
| BMS percent field | `Bms.capital` | `hdas_msg/msg/Bms.msg` |
| RC controller topic | `/controller` | `HDAS/launch/r1pro.py` |

---

## Upgrade path (optional)

Wheel+IMU odometry drift > 0.5 m per 10 m ? Swap to FAST-LIO2 for tight-coupled
LIO that exploits the MID-360's native IMU:

```bash
cd ~/r1pro_nav_ws/src
git clone https://github.com/hku-mars/FAST_LIO.git
cd FAST_LIO && git submodule update --init
# Configure config/mid360.yaml to subscribe to /hdas/lidar_chassis_left
# + /hdas/imu_chassis; then:
colcon build --packages-select fast_lio -DCMAKE_CUDA_ARCHITECTURES=87
# Then disable EKF publish_tf: false in config/ekf.yaml and let FAST-LIO2 own
# the odom->base_footprint transform.
```

---

## End-of-mission deliverable checklist

- [x] All 4 packages build cleanly (`colcon build`)
- [x] URDF xacro wraps Galaxea URDF + adds base_footprint + livox_frame
- [x] TF tree verified: `base_link → livox_frame` reads (0.157, 0.262, 0.295)
- [x] Swerve forward kinematics unit-tested (pure forward / pure lateral / pure rotation / combined)
- [x] YAML configs syntax-valid
- [x] Nav2 params confirm OmniMotionModel + MPPI Omni + Smac MOORE + voxel local costmap
- [x] Launch files parse cleanly (4 ros2 launch files)
- [x] Python nodes import cleanly
- [ ] Hardware validation V1–V12 (operator runs on real robot)
- [ ] Map built for the deployment space (operator task)
- [ ] 5 named waypoints captured for the space (operator task after mapping)
- [ ] systemd auto-start enabled (only after 10+ clean tmuxp starts)
