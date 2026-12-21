# Agreed navigation architecture

## Command routing and processing allocation

Normal Pi launch starts the LD06, ear bridge, Watch handover supervisor, ROS
`twist_mux`, lifecycle-managed Collision Monitor, final drive safety gate and RoboClaw drive. Jetson
launch starts the Watch notification receiver, OAK-D depth and XYZ pipeline,
floor filter, EKF and local costmap. The floor filter publishes
`/oak/obstacles` to both hosts. SLAM and the full Nav2 planner, controller
and velocity smoother are planned Jetson workloads.

All velocity commands use `geometry_msgs/msg/TwistStamped`. The Pi starts
in Watch mode. The supervisor gates `/k9/teleop/cmd_vel` into the mux and
locks the Logo and navigation inputs. A stopped or missing Watch heartbeat
blocks motion in Watch mode. The drive controller's stale-command timeout
handles periods when the mux emits no commands.

With the robot stationary, explicitly hand control to Logo and navigation:

```sh
ros2 service call /k9/mux/watch_mode std_srvs/srv/SetBool '{data: false}'
```

This enables Logo on `/k9/logo/cmd_vel` (priority 100), follow-me on
`/k9/follow/cmd_vel` (priority 60) and navigation on `/cmd_vel_nav`
(priority 50). An active Logo input takes precedence. Use `{data: true}`
with the same service to return to Watch mode. All enabled inputs feed
`/k9/mux/cmd_vel` to Collision Monitor. Its output,
`/k9/collision/cmd_vel`, passes through the Pi drive safety gate, the sole
normal publisher on `/diff_drive_controller/cmd_vel`. The collision
configuration requires fresh lidar and OAK observations within 0.5 seconds.
The drive starts inhibited.

The follow controller never publishes directly to the diff-drive controller.
Its risk governor starts in `RESTRICTED` (0.20 m/s) and permits normal walking
speed in `OPEN` space only after sustained LD06 clearance; tight clearance,
stale scans, Collision Monitor actions, cliff codes, e-stops and the drive
safety gate always retain final authority. Simulation uses the same command
chain with `drive_collision_sim.yaml` and a sanitized `/k9/sim/safety_scan`;
the production node keeps the full `/scan`, `/oak/obstacles` and ear sources.

### Cliff interlock

The gate reads the six positions in `/k9/cliff/states`. A cliff or unknown
reading blocks the following command components. Warnings remain advisory.

| Sensor | Translation blocked | Spin blocked |
| --- | --- | --- |
| Front left | Forward | Left |
| Front centre | Forward | Either |
| Front right | Forward | Right |
| Rear left | Reverse | Right |
| Rear centre | Reverse | Either |
| Rear right | Reverse | Left |

Restrictions combine across sensors. An arc passes only when both its translation
and rotation are permitted. The gate holds zero at startup until the first valid
sample. A missing stream at startup (2 s), stale heartbeat (0.65 s), malformed
vector, loss of every direction, or a newly unsafe ongoing command requests the
latched RoboClaw brake. Additional active-high Boolean protective inputs can be
listed alongside the mandatory cliff vector in the gate's `stop_topics` parameter.
Each requires a heartbeat and asserts a full stop.

A fresh one-corner flag at rest allows escape immediately. Following a latched
brake, inspect the robot, establish a safe direction, stop command sources and
call `/k9/safety_gate/reset` (std_srvs/srv/Trigger). Reset requires fresh inputs,
a permitted direction and a drive brake acknowledgement. The operator separately
clears the RoboClaw brake and releases the drive inhibit under the existing drive
rearm procedure. The gate never clears either hardware-side protection.

LD06 is the primary 2D mapping sensor. OAK-D supplies forward depth coverage,
especially in the head-obstructed laser sector; ears supplement front/side
coverage. Initial mapping does not require RGB-D SLAM.

TF ownership: SLAM/localisation owns `map -> odom`; wheel odometry or EKF owns
`odom -> base_link`; the robot description and joint states own sensor frames.
Only one publisher should own each transform.

## Sensor geometry and outstanding discrepancies

The active Gazebo source is
`src/k9_robot/src/description/k9.urdf.xacro` in `k9-gazebo`.
`base_link` is 0.0694 m above the nominal floor.

- LD06 `base_laser`: (-0.112, 0, 0.53) m relative to `base_link`, horizontal.
  Owner reports about 30 degrees forward occluded by the head. The angular
  mask must be measured, not assumed from this approximate description.
- OAK-D `oakd_link`: (0.26, 0, 0.255) m, level. This implies 0.3244 m above
  ground in the model, versus the owner's intended 0.26 m. Not yet corrected.
  Nose projects approximately 0.30 m ahead of the physical camera.
- Ear pivots: (0.27, +/-0.0425, 0.67) m relative to `base_link`.
  Confirmed servo axes tilt 7 degrees away from vertical. Each sensor has a
  further 30-degree downward mounting angle. Neutral forward beam pitch is
  therefore 37 degrees down. Local Gazebo model was corrected accordingly;
  that repository's changes are separate from this navigation commit.
- New sensor frames: `l_ear_sensor_link`, `r_ear_sensor_link`, with the existing
  7.5 mm local forward offset from each rotating ear and 30-degree pitch.

## Ear floor filtering

For servo angle q (zero forward), downward unit-ray component is:

```
d(q) = sin(7 deg)*cos(30 deg)*cos(q) + cos(7 deg)*sin(30 deg)
r_floor = h / d(q)
z_return = h - measured_range*d(q)
```

These equations assume a level base and floor, using the sensor origin height
h. In implementation, transform each reading's endpoint using its timestamp,
measured joint angle and actual sensor TF; account for chassis attitude and
floor plane. A positive height threshold identifies potential obstacles.
Missing readings are unknown; a long return alone does not establish a drop-off.

Keep the tested Espruino firmware for smooth servo motion and VL53L0X ranging.
The proposed Pi bridge consumes newline JSON such as:

```json
{"type":"LIDAR","sensor":"l_ear","distance":1.23,"angle":0.42}
```

Distance is metres; angle is radians from exposed potentiometer feedback.
Publish measured joint states, Range messages and filtered obstacle points.
Firmware currently samples the potentiometer before a single range measurement,
provides no acquisition timestamp and suppresses invalid readings. Receipt-time
stamping is an initial approximation, not precise acquisition synchronisation.
Reported firmware ranges are left 0..+45 degrees and right 0..-45 degrees;
calibration and Gazebo servo limits still need reconciliation. Position telemetry
is absent when no valid range messages are transmitted. Existing Pi command
transport also needs inspection before replacing it.
