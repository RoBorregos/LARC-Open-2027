# Architecture

The ROS packages are thin wrappers. The maths lives in `larc_core`, a plain Python library with no
ROS imports. The same code runs in four places: the ROS nodes, the WebUI mock mode (no ROS), the
pytest suites and the MuJoCo validation pipeline it was ported from.

## Node graph

```mermaid
flowchart TB
  subgraph sensors["Sensors / actuators"]
    ZED["ZED 2<br/>(zed_wrapper on the robot,<br/>mujoco_sim_node in sim)"]
    CAMS["C920 x2<br/>separator + benefits"]
    TEENSY["Teensy 4.1<br/>(teensy_bridge on the robot,<br/>mujoco_sim_node in sim)"]
  end

  ZED -- "/zed/left/image_raw" --> VIS[vision_node]
  CAMS -- "/camera/separator/image_raw<br/>/camera/benefits/image_raw" --> VIS
  ZED -- "/imu/zed" --> LOC[localization_node]
  TEENSY -- "/wheel/odom, /tof/ranges" --> LOC
  VIS -- "/vision/detections (capture-stamped)" --> LOC
  LOC -- "/localization/pose, /localization/status, TF map→base_link" --> MIS[mission_node]
  VIS -- "/vision/separator, /vision/benefits" --> MIS
  TEENSY -- "/vision/bean_candidates (intake pre-scan)" --> MIS
  TEENSY -- "/robot/health, /ir/state" --> MIS
  MIS -- "/cmd_vel, /actuators/cmd" --> TEENSY
  MIS -- "/mission/state, /mission/plan, /mission/bean_map" --> WEB[webui]
  VIS -- "/vision/overlay/compressed" --> WEB
  WEB -- "/mission/command, /teleop/cmd_vel, /teensy/test,<br/>/localization/init_control, /estop" --> MIS
  WEB -.-> TEENSY
```

## Topics

| Topic | Type | Publisher | Notes |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | mission_node, WebUI jog | body frame. Bridge zeroes it after `cmd_timeout_s` |
| `/teleop/cmd_vel` | `geometry_msgs/Twist` | WebUI (manual mode) | body-frame operator command. mission_node applies the heading lock and republishes it on `/cmd_vel` |
| `/actuators/cmd` | `ActuatorCommand` | mission_node | elevator, intakes, separator, benefit doors |
| `/estop` | `std_msgs/Bool` | WebUI | latched in firmware |
| `/wheel/odom` | `nav_msgs/Odometry` | teensy_bridge / sim | twist = body velocity from encoder ticks |
| `/imu/zed` | `sensor_msgs/Imu` | zed_wrapper / sim | 400 Hz gyro, used for yaw rate |
| `/zed/pose` | `geometry_msgs/PoseStamped` | zed_wrapper `~/pose` / sim | ZED SDK positional tracking (floor-aligned). Only the ZED position calibration uses it |
| `/imu/bno085` | `sensor_msgs/Imu` | teensy_bridge / sim | heading-hold IMU, informational on the host |
| `/tof/ranges` | `ToFRanges` | teensy_bridge / sim | FR, FL, RL, RR in metres |
| `/ir/state` | `IRState` | teensy_bridge / sim | FL, FR, RL, RR |
| `/robot/health` | `RobotHealth` | teensy_bridge / sim | link, reset cause, BNO state, loop time |
| `/vision/detections` | `FieldDetection` | vision_node | tape / tree base / corner floor points |
| `/vision/separator` | `SeparatorReading` | vision_node | bean colour under the separator |
| `/vision/benefits` | `BenefitsView` | vision_node | rear box check |
| `/vision/bean_candidates` | `BeanCandidates` | intake pre-scan (sim: truth stand-in) | see HARDWARE_MAP |
| `/localization/pose` | `PoseWithCovarianceStamped` | localization_node | `map` frame |
| `/mission/state` | `MissionState` | mission_node | state, abort reason, score estimate |
| `/mission/round` | `String` (JSON, transient local) | WebUI / sim | bean map, pools and boxes for the round |

Services: `/mission/command` (start, stop, reset, estop, release, manual, auto), `/teensy/test` (component tests,
waits for the firmware ACK), `/localization/init_control`, `/teensy/release` (`std_srvs/SetBool`: true
zeroes the drive and closes the serial port so `tools/flash_teensy.sh` can reflash the Teensy; false
reopens it and re-sends a latched e-stop, see [FLASHING.md](FLASHING.md)).

## Localization

`larc_core.localization.LocalizationCore` is an EKF over (x, y, yaw):

- **Prediction:** wheel odometry body velocity, with yaw rate from the ZED IMU gyro.
- **Delayed fixes:** AI field detections. Each `FieldDetection` is stamped with the image capture time.
  The core rolls back to that time, applies the fix and replays the odometry and ToF history after it,
  so 100 ms or more of inference latency does not bias the pose.
- **Front ToF:** wall-distance updates when the robot faces a known wall.
- **Gating:** innovation gating rejects outliers. The core state is `idle`, `init_scan` or
  `tracking`. The mission treats a pose standard deviation above `loc_lost_sd` as lost.
- **Operator estimate:** WebUI "Set pose" (`/localization/init_control set_estimate [x, y, yaw]`).
  With no EKF yet, the published pose is the estimate plus dead reckoning (the dashboard draws it
  dashed), and the start-sector init only searches ±8 cm / ±10° around it instead of all five
  look-alike sectors. Set while tracking, it re-initialises the filter there.

## Vision

`TinyFieldSegNet` (`larc_core/weights/field_seg.onnx`, about 150 kB) segments tape and tree bases in
the ZED left image. Backends, from fastest to slowest:

1. TensorRT FP16 engine, built on the Orin from the ONNX file at first start
2. ONNX Runtime (CUDA or CPU)
3. PyTorch (`field_seg.pt`)

The detected pixels are projected to floor points with the camera pose from `robot.yaml`
(ZED centre x -0.19, z 0.35, pitch 0°, yaw 180°: rear, level, looking backwards).
`larc_nodes.conv.zed_camera_params` turns the centre into the left-lens `CameraModel`. The separator and benefit cameras use the original HSV approach.

## Mission

`larc_core.mission.MissionCore` is the ported bean map, planner and state machine:

`INIT (elevator up + ±90° scan) → TO_TREES (pool-free lane) → PICK (per waypoint) → RETURN →
DEPOSIT (red / blue, rear to the box) → second sweep of unconfirmed slots if time is left → DEPOSIT → DONE`

`STOPPED` is reached only through the operator (WebUI stop or e-stop).

Fault policy: a critical fault (Teensy link, camera, localization) during PICK sets `abort_reason`.
The robot then RETURNs and DEPOSITs what it holds, so it is never left stopped in the field
holding beans. The sorting direction comes only from `SortingTable` (`sorting.yaml`).

### Robot tests

`/mission/command routine` (`args_json {"name": ..., params}`, WebUI → Operations → Robot tests)
runs a test with the mission's coroutine machinery, so pause, e-stop and Stop work the same way.
Progress and results are in `MissionState.status_json` under `routine`.

| Test | What it does | Result |
|---|---|---|
| `square` | Chassis only: wheel odometry + bias-corrected gyro, no camera. Strafes a square (`side`, `speed`, `laps`, `direction`), holding the starting heading | odometry closure (mm), yaw drift, max heading error; camera closure when localization tracks |
| `game_path` | The mission route for the current round on ZED localization (init scan unless already tracking, lanes, every pick pose, box poses). No elevator, intakes or doors | pick poses reached, max σ, abort reason, time |
| `zed_cal` | Spin CCW + CW, drive forward + back, on `/zed/pose` (ZED SDK tracking) and `/wheel/odom` | ZED centre x / y / z, pitch, roll, yaw, CCW/CW spread, warnings (`larc_core.zed_calib`) |

### Manual teleop

`/mission/command manual` (WebUI: the AUTO/MANUAL button in the header, or the M key) pre-empts the
mission. The mission coroutine stops being stepped and its clock is frozen, so `auto` resumes it with
its goto timeouts and time budget intact. mission_node stays the only `/cmd_vel` publisher: it takes
`/teleop/cmd_vel` through `larc_core.teleop.ManualDrive` and publishes the result.

| Keys | Command |
|---|---|
| W / S | forward / back |
| A / D | strafe left / right (W + D etc. for diagonals, normalised to the same speed) |
| Q / E | spin CCW / CW. Releases the heading lock |
| none held | stop |

- **Heading lock.** While translating with no spin, a PID loop holds the latched yaw: `kp` 2.5,
  derivative on the measured yaw rate, and a clamped integral against constant drift. The integral
  only runs within 8° of the target, so a bump does not wind it up.
- **Yaw source.** The lock uses the localization yaw while it is `tracking`, otherwise the integrated,
  bias-corrected gyro. The lock relatches when the source changes.
- **Relatching.**
  - After Q/E it waits for the spin-down (|yaw rate| < 0.05 rad/s, or 0.8 s) and latches where the
    robot stopped, so it does not snap back over the overshoot.
  - Pauses shorter than 1 s between key presses keep the old target.
- **Deadman.** The browser re-sends every 100 ms. Input older than 0.3 s (wall clock) is treated as
  zero.
- **Safety.** E-stop zeroes the teleop input, and the firmware's 300 ms command timeout still applies.
  Firmware heading hold stays off (`teensy_bridge` `heading_hold: false`), so there is only one yaw
  controller.

The parameters are `teleop_*` in `robot.yaml` (`mission` section). They apply live (mission_node
parameter callback), so they can be tuned from the WebUI while driving.

### WebUI tuning

Config → **PID & tunables** gathers every loop gain:

| Group | Values | Applied |
|---|---|---|
| Heading lock (manual drive) | `teleop_*` | live, ROS parameter on mission_node |
| Firmware yaw hold | `yaw_pid` kp, ki, kd, omega_max | live, `yaw_gains` TEST command (omega_min, deadband are compile-time) |
| Wheel velocity loop | `wheels.*` kp, ki, kd, ff_slope | live, `wheel_gains` (ff_offset is compile-time) |
| Mission speeds and timing | travel_speed, near_speed, flap_hold_m, ... | restart |

Component Tests → **Servos** shows each servo as a position bar (0-180°, the limit band shaded, the
poses ticked) with drag, nudge and go-to-pose controls. "Calibrate <pose> = current" stores the
commanded angle as that pose and sends `servo_pose_set`, so the mission's next `servo_pose` uses it.
The bar shows the last angle commanded from the page: the Teensy has no servo position feedback.

`POST /api/config {kind: "calibration", path, value, apply: true}` stores the value and sends the
matching TEST command; Save YAML keeps it on disk and Push to Teensy (`servo_limits`, `servo_pose_set`,
`wheel_gains`, `yaw_gains`, then `save_config`) writes it to the EEPROM.

## Sim / real parity

`mujoco_sim_node` publishes exactly the topics and the `/teensy/test` subset that `teensy_bridge` and
the cameras provide on the robot, plus `/clock`, `/sim/ground_truth` and `/sim/status`. Every other node
runs unchanged with `use_sim_time: true`. `teensy_bridge port:=emu://` runs the in-process Teensy
emulator, which matches the firmware ACK behaviour for every command, for CI and WebUI development.

## Firmware

See [firmware/README.md](../firmware/README.md). The protocol is specified in [PROTOCOL.md](PROTOCOL.md).
