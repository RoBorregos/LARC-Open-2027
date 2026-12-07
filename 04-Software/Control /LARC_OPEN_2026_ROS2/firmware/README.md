# Teensy 4.1 firmware

This is the low-level controller for the LARC OPEN 2026 robot, built with PlatformIO and the Arduino
framework. The pinout, motor inversions, encoder mapping and sensor wiring are exactly those of the
original RoBorregos firmware (see [docs/HARDWARE_MAP.md](../docs/HARDWARE_MAP.md)).

```bash
pio run -e teensy41                 # build
pio run -e teensy41 -t upload       # flash (Teensy Loader GUI; works on Windows)
pio device monitor                  # binary protocol: use the WebUI or ros2 topics, not the monitor
```

On the robot, the Teensy stays plugged into the Jetson: flash it from the laptop over SSH with
`tools/flash_teensy.sh --remote <user>@<jetson>` or from the WebUI. See
[docs/FLASHING.md](../docs/FLASHING.md).

## Layout

| File | Contents |
|---|---|
| `include/Protocol.h` | v2/v3 frame parser and encoders, telemetry packers (pure C++) |
| `include/CommandHandler.h` | decodes and validates every command, then calls a `CommandSink` (pure C++) |
| `include/HardwareMap.h` | pins and addresses, copied from the original |
| `include/Calibration.h` | gains, servo limits and poses, timeouts, EEPROM layout |
| `include/Kinematics.h` | X-drive inverse/forward kinematics, same matrix as `larc_core.kinematics` |
| `include/WheelSpeedController.h` | port of the original wheel PID + feedforward + ramp |
| `include/YawHold.h` | BNO085 heading hold (original PID_v1 behaviour, with the angle-wrap fix) |
| `include/ServoMath.h` | degrees ↔ µs ↔ PCA ticks with limit clamping |
| `src/Drivers.*` | DC motor, TCA9548A, PCA9685 (ALLCALL off), elevator, IR, reset cause, WDOG1 |
| `src/Imu.*` | non-blocking BNO085 state machine (absent / ok / stalled / resetting / recovered) |
| `src/TofArray.*` | 4× VL53L1X behind the TCA, round-robin polling, auto re-init |
| `src/Robot.*` | modes (IDLE, TWIST, WHEELS, TEST_PWM, TEST_RPM), safety, telemetry |
| `src/main.cpp` | serial RX, dispatch, telemetry scheduling, watchdog feed |

Everything in `include/` builds without Arduino headers, so the native unit tests exercise the real
protocol, command validation, kinematics and controllers.

## Safety

| Event | Reaction |
|---|---|
| No valid frame for 500 ms (USB unplugged, Jetson crash) | safe stop: wheels and elevator off, servos hold, mode IDLE |
| CMD_DRIVE / CMD_WHEELS older than 300 ms | zero velocity, IDLE |
| ESTOP | latched until released: wheels and elevator stop, streamed motion is ignored, motor / elevator tests get ACK_ESTOP |
| `loop()` stalls for 2 s | WDOG1 hardware reset. HEALTH reports the reset cause after reboot |
| BNO085 silent for 1.5 s | soft reset and re-init, one attempt per loop (never blocks) |
| ToF fails 25 times in a row | marked down, re-initialised every 3 s |
| `save_config` while moving | ACK_BUSY |

## Tests

The native tests (`test/test_native`, 24 Unity tests) cover:

- CRC
- golden frames from `protocol.py`: parse, re-encode, resync after garbage
- telemetry byte layout
- every command, plus 34 out-of-range cases
- e-stop
- kinematics against Python
- wheel controller convergence
- yaw shortest path
- servo math
- EEPROM CRC, and the v1 → v2 migration (servo poses and yaw gains added)
- a hardware-map guard rail

They need a host g++. On Windows, run them in Docker from the repository root:

```bash
docker build -f docker/firmware-test.Dockerfile -t larc-fw-test .
docker run --rm larc-fw-test          # gen_golden --check, then pio test -e native
```

After changing `larc_core/protocol.py` or `kinematics.py`, regenerate the vectors with
`python tools/gen_golden.py`.

## Bring-up checklist

1. Flash, open the WebUI and check that HEALTH shows link up, PCA ok, ToF mask 0x0F and BNO ok.
2. Lift the robot. In Component Tests → Motors, spin each wheel at +PWM. Each wheel must turn
   forward and its encoder count must increase. If not, fix the **wiring**, not `HardwareMap.h`.
3. In Component Tests → Servos, drag each servo's position bar (or nudge ±1 / ±5) to every pose and
   press "Calibrate <pose> = current"; "set min" / "set max" store the mechanical limits. Each press
   is applied on the Teensy at once (`servo_pose_set` / `servo_limits`). Save YAML, then Push to
   Teensy to write them to the EEPROM.
4. Elevator: test up and down with short durations first. Enable a limit in `Calibration.h` once its
   role is confirmed.
5. Use the RPM test to tune the gains per wheel in Config → PID & tunables (kp, ki, kd and ff_slope
   apply live through `wheel_gains`; ff_offset is compile-time), then Push to Teensy.
