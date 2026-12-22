# K9 LD06 commissioning — 2026-09-20

Installed on `hopkira@k9-ros2-ubuntu.local` in `/home/hopkira/k9_ws`.
Ubuntu 24.04 / ROS 2 Jazzy. USB serial `/dev/lidar360`, 230400 baud.

## Run on the Pi

```bash
source /opt/ros/jazzy/setup.bash
source ~/k9_ws/install/local_setup.bash
ros2 launch ~/k9_ws/ld06_bringup/ld06.launch.py
```

Stop with Ctrl+C. This is a manual commissioning launch, not a boot service.
It starts only the lidar component and its lifecycle manager, not robot motors.
Raw LaserScan output: `/scan_raw`, frame `base_laser`, 455 fixed bins.
The full robot description must supply the mounting TF. For standalone RViz
inspection use `base_laser` as the fixed frame. No standalone TF publisher is
started, avoiding conflicts with the eventual shared robot description.

## Reproducibility

Upstream: https://github.com/Myzhar/ldrobot-lidar-ros2
Commit: `4ee53a8b176037cf418a54b25007075bb2b1d3a0`
SDK submodule: `09d1003efe0ff5b6095a6f250ccf82d87a1a41cf`

Local fixes (saved as patches alongside this document):
- `driver-fixes.patch`: install SDK shared library; count subscribers on the
  actual publisher so topic remapping does not suppress output.
- `sdk-shutdown.patch`: join serial reader before closing its file descriptor.
  Apply this patch inside the SDK submodule, not the parent repository.

```bash
cd ~/k9_ws/src/ldrobot-lidar-ros2
git apply ~/k9_ws/ld06_bringup/driver-fixes.patch
git -C ldlidar_component/ldlidar_stl_sdk apply ~/k9_ws/ld06_bringup/sdk-shutdown.patch
cd ~/k9_ws
colcon build --packages-up-to ldlidar_node --parallel-workers 2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
```

Patches are already applied on the Pi; do not reapply there. Runtime dependencies
were present. BUILD_TESTING=OFF avoids an absent upstream clang-format test
package; no system apt changes were required.

## Verified

- Hardware communication and automatic lifecycle activation.
- Final Pi capture: 120 messages, 9.9635 Hz, consistently 455 bins, monotonically
  increasing timestamps and at least 397 finite returns per scan.
- Jetson capture over ROS 2: 119 messages at 9.9411 Hz.
- Final bounded run stopped cleanly with SIGINT, without forced termination.
- Pi results and launch log are in `~/k9_ws/ld06_bringup/`.

## Still to commission

Raw readings include values below the advertised 0.03 m range minimum. Filter
out-of-range returns before navigation; do not reinterpret rejected returns as
clear space. Physical orientation, scan ordering/timing semantics, true distance
accuracy, mounting TF and the head-obstructed sector still need validation.
No head mask, SLAM, Nav2, motor motion or automatic startup has been enabled.
Transport timestamp checks do not establish sensor acquisition-time accuracy.
The checker is a transport sanity check, not a navigation acceptance test.

## Configurable self-return filter

The main launch publishes `/scan`, with returns below `self_return_range_m`
(default 0.20 m) replaced by NaN, and the measured forward LD06 blind wedge
replaced by NaN. `/scan_raw` is preserved. The output `range_min` is at least
the cutoff; headers, scan geometry, timing, intensities and all other ranges are
preserved. This is a proximity/occlusion mask, not evidence of clearance
behind K9's buttons/panel.

Survey_006 measured the real forward blind wedge in `base_laser` at roughly
`-58.7 deg` to `+47.6 deg` around `+x` (about 106 deg wide). These defaults
are applied to both the physical robot and the simulator, so neither can treat
that sector as clear from LD06 alone. The defaults can be adjusted if the
physical head/panel mounting changes:

```bash
ros2 launch k9_ros2_nav ld06_filter.launch.py \
  forward_occlusion_start_deg:=-58.7 forward_occlusion_end_deg:=47.6
ros2 launch k9_ros2_nav ld06_filter.launch.py forward_occlusion_enabled:=false
```

The cutoff is configurable without editing code or YAML:

```bash
ros2 launch k9_ros2_nav ld06.launch.py self_return_range_m:=0.35
ros2 launch k9_ros2_nav ld06_filter.launch.py self_return_range_m:=0.35
# forwarded by the robot/system launches as well:
ros2 launch k9_robot_bringup k9_robot_gazebo.launch.py self_return_range_m:=0.35
ros2 launch k9_system_pkg k9.launch.py platform:=pi self_return_range_m:=0.35
```

The underlying filter node parameter is `minimum_range`. Widen the cutoff for
the real robot if the physical head/panel shadow is larger than the simulated
STL envelope; keep the default 0.20 m unless hardware testing justifies more.

For an already-running driver, start only the filter:

```bash
ros2 launch ~/k9_ws/ld06_bringup/ld06_filter.launch.py
```

Use the same ROS environment as the driver. At deployment the user's active
session used ROS_DOMAIN_ID=9, RMW_IMPLEMENTATION=rmw_cyclonedds_cpp,
ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET and
CYCLONEDDS_URI=file:///home/hopkira/.config/cyclonedds/k9.xml.

For immediate RViz comparison a standalone filter was started on the Pi as PID
8475, with output in `~/k9_ws/ld06_bringup/filter.log`. Stop that instance before
starting the updated full launch (to avoid duplicate /scan publishers):

```bash
# Verify the PID still belongs to filter_scan.py before stopping it.
ps -p 8475 -o args=
kill -TERM 8475
```

In RViz add a LaserScan display for `/scan`, Best Effort reliability, fixed frame
`base_laser`. Toggle `/scan_raw` off to see only filtered returns, or use different
colours to compare. The owner confirmed the 20 cm filtered scan is consistently clean in RViz.
