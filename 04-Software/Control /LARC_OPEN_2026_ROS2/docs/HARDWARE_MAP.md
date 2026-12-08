# Hardware map

`firmware/include/HardwareMap.h` is the single source of truth. Every value in it is copied from the
original RoBorregos firmware (commit `2ab38ec`: `include/pins.h`, `Drive.cpp`, `Elevator.cpp`,
`BNO085.cpp`, `instances.cpp`). **No pin, inversion or encoder mapping was changed.** If you change
one, re-run the per-motor sign test (WebUI → Component Tests → Motors) before driving.

## Drive motors (L298N ×2, goBILDA 5202)

| Motor | Wheel | IN1 | IN2 | PWM | Invert | Enc A | Enc B | Odometry PPR |
|---|---|---|---|---|---|---|---|---|
| M1 | UL (upper-left) | 33 | 34 | 8 | yes | 0 | 1 | 475 |
| M2 | UR (upper-right) | 36 | 35 | 9 | yes | 13 | 2 | 482 |
| M3 | LL (lower-left) | 37 | 38 | 10 | yes | 32 | 31 | 495 |
| M4 | LR (lower-right) | 39 | 40 | 11 | **no** | 21 | 20 | 475 |

- FORWARD sets IN1 HIGH and IN2 LOW. `invert` swaps the two. Stop is PWM 0 with both inputs LOW.
- The wheels are 45° omni wheels on an X layout. `larc_core.kinematics` and `firmware/include/Kinematics.h`
  share the same matrix and are checked against each other by the golden tests.
- `Drive.hpp` also defines `UR_ENC_A/B = 7/6`. These are dead constants (those pins are the limit
  switches). The motor constructor values 13/2 are the ones the original firmware actually used.

## Elevator (M5)

| Signal | Pin |
|---|---|
| IN1 / IN2 / PWM | 16 / 17 / 12 |
| Limit1 (`kLimitSwitch`), reported as "top" | 7 |
| Limit2 (`kLimitSwitch2`), reported as "bottom" | 6 |

- The limit switches use external pull-ups and read HIGH when pressed.
- The original code only uses Limit1. The role of Limit2 is unconfirmed, so both limits are
  reported but **neither stops the motor by default** (`kElevatorUseTopLimit/BottomLimit = false`).
- Travel is time-based: PWM 150 for 9 s, as on the original robot. Positive test PWM means up
  (IN1 LOW, IN2 HIGH).

## I2C

| Bus | Device | Address | Notes |
|---|---|---|---|
| Wire (SDA 18 / SCL 19) | TCA9548A mux | 0x70 | |
| | VL53L1X FR / FL / RL / RR | 0x29 | TCA channels 0 / 2 / 3 / 4 |
| | PCA9685 servo driver | 0x40 | TCA channel 1. OE not wired |
| Wire2 (SDA 25 / SCL 24) | BNO085 | 0x4A, fallback 0x4B | 50 kHz (100 kHz never completed the SH-2 handshake) |

- **PCA9685 ALLCALL** answers at 0x70 by default, which is the TCA9548A's address. Our driver clears
  ALLCALL during init, which the Adafruit library does not do.
- **BNO085 RST/INT are not wired.** INT would be pin 13, which is already the UR encoder A. Recovery
  is therefore a soft reset. The firmware counts unexpected sensor resets as "brownouts" in HEALTH,
  re-enables reports and re-anchors yaw.
- **Yaw sign:** the original uses yaw = −raw yaw with EMA 0.30. This is kept.

## Servos (PCA9685 @ 50 Hz)

| Servo | Channel | Limits (deg) | Poses (deg) |
|---|---|---|---|
| Intake upper | 6 | 50–137 | home 54, deploy 93 |
| Intake lower | 4 | 50–168 | home 61, deploy 90 |
| Separator | 3 | 58–149 | neutral 101, left 57 → **clamped to 58**, right 148 |
| Benefit 1 (left, seen from the front) | 1 | 0–150 | closed 24, open 111 |
| Benefit 2 (right) | 2 | 10–160 | closed 153, open 72 |

Pulses are 500–2500 µs for 0–180°. Servos hold their pose on link loss and on e-stop.

**Known inconsistency:** `ros2_ws/src/larc_bringup/config/calibration.yaml` has separator `max_deg: 147`,
while the firmware default is 149. Pushing the YAML from the WebUI therefore clamps the "right"
pose (148) to 147. Measure the real mechanical limit and make both files agree.

## Analog mux and IR

- 74HC4067: S0–S3 = 27, 28, 29, 30. SIG front = 26, SIG rear = 22.
- IR FL = pin 15 and FR = pin 14, both digital (HIGH = detected).
- IR RL / RR = rear mux channels 7 / 15, thresholds 112 / 50, with a 50 µs settle time.
- Battery sense is not wired, so it is reported as 0 mV.

## Wheel speed control: units

The original code uses two different PPR sets:

- **Odometry** uses 475 / 482 / 495 / 475 counts per wheel revolution.
- **The PID** uses "controller" PPR values of about 188–190 with `rpm = edges / (4 × ppr)`.

The firmware keeps both:

- The PID runs in controller rpm, and so do the gains from the original calibration sketches.
  Commands in physical rpm are converted with `ctrl = rpm × odomPpr / (4 × pidPpr)`.
- Telemetry reports physical rpm, computed from encoder deltas every 20 ms with EMA 0.5.
- Open-loop mode keeps the original mapping `pwm = ctrl / 120 × 255`.

The four wheel commands are scaled together, so none exceeds 120 controller rpm and the direction of
travel is preserved.

The wheel controller is a line-for-line port of the original `WheelSpeedController`. One bug was
fixed in heading hold (`YawHold.h`): near ±180° the original `PIDController` moved the measurement
the wrong way and the robot turned the long way round. For example, yaw −3.0 with target +3.0 gave an
error of 12.3 instead of −0.28. The port takes the shortest path. Heading hold is only active in
twist mode, with the IMU healthy and |wz| < 0.01, and it latches the target heading when it engages.

**Wheel diameter:** `DriveConfig.h` uses 0.109 m, but the CAD omni wheel is 96 mm. The 0.109 value is
kept because it matches the original odometry tuning. Calibrate it by driving 2 m and comparing the
odometry.

## ToF reporting

The original firmware mapped VL53L1X status 2, 4 and 7 to "max range" and clipped at 600 mm. The new
firmware sends:

- the measured range up to 4000 mm
- 0xFFFF for "nothing in range" (raw > 4000, or status 2/4/7)
- the last good value when the raw reading is 0 or the status is doubtful

The raw status is forwarded so the host can apply its own policy. After 25 consecutive failures a
sensor is marked down. Down sensors are re-initialised every 3 s.

## Cameras

- **ZED 2:** mounted at the rear, level, looking backwards (away from the beans): pitch 0°, roll 0°,
  yaw 180°, laterally centred. `robot.yaml` `cam_x / cam_y / cam_z` are the ZED **centre** (between the
  lenses) in `base_link`; x -0.19 m and z 0.35 m are placeholders until the ZED position calibration
  below measures them. The URDF gets the same numbers (`zed_x/y/z/pitch_deg/yaw_deg` xacro args, passed
  by both launch files from `robot.yaml`).
  With `zed_source:=sdk`, `robot.launch.py` starts `zed_wrapper` (zed2, VGA, 15 FPS,
  `config/zed_overrides.yaml` turns on positional tracking with `floor_alignment`). It remaps
  `/zed/left/image_raw` → `/zed/zed_node/left/image_rect_color`, `/imu/zed` → `/zed/zed_node/imu/data`
  and `/zed/pose` → `/zed/zed_node/pose`.
- **ZED without the SDK (`zed_source:=usb2`, the current default).** Our ZED 2 (serial 21904602) only
  links at USB 2.0 on every port and computer (fault in the camera or its fixed cable, 2026-12-07), and the
  SDK refuses USB 2. Two nodes replace the wrapper: `zed_imu_node` reads the IMU from the camera's sensor
  MCU over USB HID (`/zed/imu_hid/data`, 200 Hz; raw axes → `imu_link` = `[-z, -y, -x]` measured on the
  robot; gyro gain 1.025, measured with 1 and 3 hand turns) and `zed_uvc_node` streams the left image as a
  UVC webcam (1344×376 side-by-side, 15 fps) rectified with the factory calibration
  (`/zed/uvc/left/image_rect_color`, `SN21904602.conf`, downloaded once into `/usr/local/zed/settings`).
  No depth and no `/zed/pose`, so the ZED position calibration needs the SDK. `tools/zed_imu_probe.py`
  measures the IMU on any computer (`pip install hidapi numpy`).
- **What the rear ZED sees:** at the start, facing the trees, it looks back over the processing area,
  which has no tape, so the init scan turns ±90° (`mission.scan_deg`) to bring the sector dividers and
  the processing line into view. Verified in the sim: the init finds the sector on every seed tried and
  full rounds track with 2-14 mm RMS.
- **ZED position calibration** (WebUI → Robot tests → ZED position calibration). It spins CCW then CW
  in place and drives 0.3 m forward and back, recording the ZED SDK's own tracked pose. The camera's
  circle around the turning axis gives x / y. The floor-aligned tracking gives the height, pitch and roll.
  The drive gives the mount yaw. The robot never turns exactly about `base_link`: the encoder-visible
  part is removed and a slow wander is fitted, but a turning centre that is off **without** the encoders
  seeing it (a slipping wheel) looks exactly like a camera offset. It shows as the CCW/CW spread (warning
  above 15 mm). If the camera is laterally centred, tick "laterally centred" to fix y = 0. "Apply"
  writes the numbers to `localization`, `vision` and `mission` (Save YAML, then restart).
- **Bean visibility:** the ZED looks away from the trees, so it cannot see beans on them. `/vision/bean_candidates` must come from a close-range intake pre-scan camera, for
  example the separator camera or a dedicated one. In the sim, `mujoco_sim_node` publishes a
  truth-based stand-in. This is the main open item for the real robot.
- **C920 ×2:** separator and benefit cameras, 320×240 via `v4l2_camera` (`cams:=true`). Give them
  stable names with udev, using each camera's serial number from `udevadm info -a /dev/videoN`:

```
# /etc/udev/rules.d/99-larc-cams.rules
SUBSYSTEM=="video4linux", ATTRS{idVendor}=="046d", ATTRS{idProduct}=="082d", ATTRS{serial}=="<SEP_SERIAL>", ATTR{index}=="0", SYMLINK+="video_sep"
SUBSYSTEM=="video4linux", ATTRS{idVendor}=="046d", ATTRS{idProduct}=="082d", ATTRS{serial}=="<BEN_SERIAL>", ATTR{index}=="0", SYMLINK+="video_ben"
```

Then run `sudo udevadm control --reload && sudo udevadm trigger`. The Teensy's `/dev/teensy` symlink
(matched on its serial number) and PJRC's access rules are installed by `tools/setup_jetson_flash.sh`
from `tools/udev/`. See [FLASHING.md](FLASHING.md).

## Sorting

`sorting.yaml` maps bean colour to separator direction and box. It is the only place the sorting
direction is defined: `larc_core.sorting.SortingTable` reads it for the mission, the sim and the WebUI.
Before a run, verify on the robot that a "mature" bean on the separator lands in the box the
table says.
