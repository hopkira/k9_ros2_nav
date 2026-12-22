# K9 ROS 2 navigation

Navigation bring-up and commissioning for K9: Ubuntu 24.04, ROS 2 Jazzy,
Raspberry Pi 5 and Jetson Orin NX.

## Current status

The LD06 driver has been built and tested on the Pi. Raw scans reach both the
Pi and Jetson at approximately 10 Hz, with 455 fixed angular bins. The driver
shuts down cleanly after the local fixes recorded here.

This repository now provides the installable `k9_ros2_nav` launch package.
The navigation defaults now use the simulation-validated 0.20 m/s K9
configuration: a 2.5 cm global/local costmap, a strict 32-heading 2.5 cm State
Lattice planner with a strict continuous-heading Hybrid-A* fallback, and
Regulated Pure Pursuit with dense exact-forward-arc footprint checking.
The configuration reached 21/21 goals in Lyrical simulation with zero driven
collisions and no overlapping aligned plans. Physical robot commissioning and
the existing drive safety gate/collision monitor remain mandatory before
autonomous deployment.

- [LD06 launch, configuration and reproduction instructions](commissioning/ld06_bringup/README.md)
- [Architecture and sensor geometry](docs/ARCHITECTURE.md)
- [Progress and next steps](docs/PROGRESS.md)

## Hardware

| Host | Role | Workspace |
| --- | --- | --- |
| `k9-ros2-ubuntu.local` | Pi 5: sensors, odometry, drive and local collision monitoring | `/home/hopkira/k9_ws` |
| `k9-ros2-jetson.local` | Orin NX: SLAM, Nav2 and heavier perception | `/home/hopkira/k9_ws` |

LD06 USB serial device: `/dev/lidar360` (existing udev rule).

## Run the LD06 on the Pi

With the patched driver built and this repository cloned locally:

```bash
source /opt/ros/jazzy/setup.bash
source ~/k9_ws/install/local_setup.bash
ros2 launch /path/to/k9_ros2_nav/commissioning/ld06_bringup/ld06.launch.py
```

Outputs: `/scan_raw` and `/scan` (`sensor_msgs/msg/LaserScan`), frame `base_laser`.
The filtered `/scan` replaces returns below 0.20 m with NaN and masks the
measured real forward occlusion wedge (`-58.7` to `+47.6 deg`, survey_006) as
unknown space; `/scan_raw` still preserves all returns.
Stop with Ctrl+C. No boot service is installed. For initial RViz inspection,
use `base_laser` as the fixed frame; full robot TF integration is still pending.

## Follow target provider and controller

The production Pi launch (`enable_follow:=true`) starts:

- `follow_target_provider`: consumes `/k9/uwb/tag_position`, `/scan` and
  `/odom`. It removes the 0.20 m right-pocket tag offset using the tracked
  person heading (initialised aligned with K9 during warm-up, then estimated
  from the target trajectory), fits the known 0.25 m LD06 torso arc with a
  multi-start circle fit, and prioritises fresh LD06 observations over UWB
  while the person is visible. UWB covers the forward LD06 blind wedge and
  dropouts. The gated alpha-beta tracker suppresses transient jumps and
  ignores UWB for 0.25 s after a fresh LD06 observation
  (`ld06_priority_s=0.25`, `ld06_alpha=0.85`, `ld06_beta=0.35`,
  `uwb_alpha=0.30`, `uwb_beta=0.08`, `ld06_update_gate_m=0.60`). Target
  heading follows a low-pass filtered velocity state after the 0.80 s
  heading warm-up (`heading_min_speed_mps=0.35`,
  `heading_velocity_tau_s=0.10`), avoiding turn-exit overshoot from
  trajectory-slope fitting. It publishes the person-centre pose in `odom`
  on `/k9/follow/target_pose`, a smoothed velocity on
  `/k9/follow/target_velocity` and the active source on
  `/k9/follow/target_source`.
- `follow_controller`: consumes `/k9/follow/heel_goal`, the target pose and
  target velocity, applies the risk-speed governor and heel motion law, and
  publishes `/k9/follow/cmd_vel` through
  `twist_mux → Collision Monitor → drive_safety_gate`. Its defaults match the
  validated sensor loop: `stationary_speed_mps=0.30`,
  `goal_velocity_window_s=0.15`, `goal_velocity_tau_s=0.10`,
  `target_velocity_tau_s=0.20`, `turn_safety_margin_m=0.20` and
  `person_brake_clearance_m=0.25`. The launch starts `k9_bt` with a 0.75 m
  right standoff instead of the 0.55 m ground-truth heel radius to leave
  margin for UWB/LD06 position uncertainty.

`collision_scan_filter` (started by `command_path.launch.py`) sits between the
LD06 filter and Collision Monitor. While a follow state is active and the
target pose is fresh it masks returns inside a 0.55 m cylinder around the
co-following person, publishing `/k9/safety_scan`; the raw `/scan` still feeds
the target provider. Outside follow, or when the target is stale, it passes
the scan through unchanged. Collision Monitor uses `/k9/safety_scan` together
with `/oak/obstacles` (and the ear scans on production), with a 1.5 s
`FootprintApproach` polygon plus a `FootprintStop` hard-stop polygon
(`x = -0.60..1.15 m`, `y = +/-0.33 m`) for nearby obstacles.

The tracker's survey_006-calibrated per-responder range biases are the
defaults in `k9_tracker_pkg/uwb_position_node.py`.

## Related repositories

- [K9 Gazebo model](https://github.com/hopkira/k9-gazebo): robot geometry and simulation.
- [K9 drive package](https://github.com/hopkira/k9_driver_pkg): real drive integration.
- [Upstream LD lidar driver](https://github.com/Myzhar/ldrobot-lidar-ros2): pinned revision and fixes are documented in the commissioning folder.

The robot description remains owned by the Gazebo/description repository;
this repository documents the intended shared frames rather than duplicating it.

## Standard system startup

`k9_system_pkg/k9.launch.py` includes this package's LD06, OAK camera and floor
filter launches, plus the shared robot description, on `platform:=pi` or
`platform:=all`. Jetson skips these hardware launches and consumes their topics.
Build `k9_ros2_nav`, `k9_description` and `k9_system_pkg` on the Pi.

```bash
ros2 launch k9_system_pkg k9.launch.py platform:=pi
```

Stop standalone commissioning instances before standard startup, or use
`enable_ld06:=false enable_robot_description:=false enable_oak:=false` while those instances
remain running. `enable_oak_floor_filter:=false` keeps OAK raw depth/cloud only
when `enable_oak` is true. The system launch starts other K9 nodes too.

Robot geometry is owned by `k9_description` in `k9-gazebo`; system bring-up
launches it with `sim:=false`. The OAK driver publishes its internal camera
calibration frames below the shared `oakd_link`; the mounting transform remains
owned by the robot description and needs adjustment for the final camera mount.
