# Jetson ↔ Teensy serial protocol

The link is USB CDC (the baud rate is ignored). There are two implementations that must stay
byte-identical:

- Python: `ros2_ws/src/larc_core/larc_core/protocol.py`
- C++: `firmware/include/Protocol.h`

`tools/gen_golden.py` generates `firmware/test/test_native/golden.h` from the Python side. The firmware
native tests parse and re-encode those frames, so a change on only one side fails CI.

## Framing

```
v2  AA 55 | 02 | SEQ | PHASE | PAYLOAD | STATUS | CRC8                 8 bytes, original VisionProtocol
v3  AA 55 | 03 | SEQ | TYPE  | LEN | PAYLOAD[LEN] | CRC8               LEN <= 64
```

- The CRC is CRC-8, poly 0x07, init 0x00, MSB first. It is computed over VER..PAYLOAD (SOF excluded).
- All multi-byte fields are little-endian.
- The parser works one byte at a time. On a bad CRC, a bad version, a reserved bit or a bad length it
  drops one byte and resyncs on the next `AA 55`.
- v2 is accepted unchanged, so the original Orin vision node still works:
  - BEANS: bit0 upper intake, bit1 lower intake, bits 2–3 separator (3 = invalid → neutral)
  - BENEFITS: bit0 benefit 1, bit1 benefit 2, bit2 box visible
  - HALT: stops the wheels and the elevator

## Host → Teensy

| Type | Name | Payload | ACK |
|---|---|---|---|
| 0x10 | CMD_DRIVE | `<hhhB` vx, vy (mm/s), wz (mrad/s), flags (bit0 heading hold, bit1 open loop) | no (streamed) |
| 0x11 | CMD_ACT | `<BBBB` elevator (0 stop / 1 up / 2 down), intakes (bit0 upper, bit1 lower), separator (0 neutral / 1 left / 2 right), doors (bit0 benefit1, bit1 benefit2) | no |
| 0x12 | HEARTBEAT | `<BI` status (7 bits), host ms | no |
| 0x13 | ESTOP | `<B` 1 = latch, 0 = release | yes |
| 0x14 | CMD_WHEELS | `<4h` wheel rpm × 10, order UL UR LL LR | no |
| 0x20 | TEST | `<B` test id + arguments (table below) | yes |

Drive and wheel commands older than 300 ms are treated as zero. If no valid frame arrives for 500 ms,
the firmware safe-stops: wheels and elevator stop, and the servos hold their pose.

### TEST ids

| Id | Name | Arguments | Range |
|---|---|---|---|
| 0x01 | motor_pwm | `B h H` motor, pwm, ms | 0..3, −255..255, ≤ 10000 |
| 0x02 | motor_rpm | `B h H` motor, rpm × 10, ms | 0..3, ±200 rpm, ≤ 10000 |
| 0x03 | servo_us | `B H` PCA channel, µs | 0..15, 400..2600 |
| 0x04 | servo_deg | `B H` channel, deg × 10 | 0..15, 0..180 |
| 0x05 | elevator | `h H` pwm (+ up), ms | ±255, ≤ 15000 |
| 0x06 | tof_rescan | none | |
| 0x07 | bno_reset | none (pulses RST if wired, else a soft reset) | |
| 0x08 | enc_zero | none | |
| 0x09 | servo_limits | `B H H h h` channel, min µs, max µs, min deg × 10, max deg × 10 | must be a robot servo channel |
| 0x0A | wheel_gains | `B f f f f` wheel (255 = all), kp, ki, kd, kff | 0..100 |
| 0x0B | save_config | none (EEPROM, CRC-checked; only when IDLE, else BUSY) | |
| 0x0C | servo_pose | `B B` servo id, pose id | 0..4, 0..2 |
| 0x0D | servo_pose_set | `B B H` servo id, pose id, deg × 10. Re-applies it if the servo is in that pose now | 0..4, 0..2 (2 = separator only), 0..180 |
| 0x0E | yaw_gains | `f f f f` heading-hold kp, ki, kd, omega_max | 0..100, omega_max 0 < w ≤ 1 |

Servo ids: 0 intake_upper, 1 intake_lower, 2 separator, 3 benefit1, 4 benefit2. Pose ids: 0 home /
closed / neutral, 1 deploy / open / left, 2 right (separator only), the same order as the `poses` keys
in `calibration.yaml` (`larc_core.protocol.SERVO_POSES`).

`servo_limits`, `wheel_gains`, `servo_pose_set` and `yaw_gains` change the running values only;
`save_config` writes them to the EEPROM. The EEPROM block is version 2 (servo limits, wheel gains,
servo poses, yaw gains, CRC-32). A version-1 block from older firmware is migrated on boot: its
servo limits and wheel gains are kept and the poses and yaw gains start from the compiled defaults.
Firmware older than 0x0D / 0x0E answers UNKNOWN to them, so reflash before using the WebUI pose
calibration or yaw tuning ([FLASHING.md](FLASHING.md)).

## Teensy → host

| Type | Name | Rate | Payload |
|---|---|---|---|
| 0x80 | TELEM_FAST | 100 Hz | `<I4i4hhB` (31 B): ms, encoder ticks UL UR LL LR, wheel rpm × 10, BNO yaw (centidegrees), flags |
| 0x81 | TELEM_SENSORS | 50 Hz | `<4H4BBBBH` (17 B): ToF mm FR FL RL RR (0xFFFF = nothing in range), ToF status ×4, IR bits FL FR RL RR, limits (bit0 top, bit1 bottom), elevator state, battery mV |
| 0x82 | HEALTH | 5 Hz | `<IBBHBBBBHHHBB` (20 B): uptime, reset cause, BNO state, BNO resets, ToF ok mask, PCA ok, link up, e-stop, max loop µs, rx bad CRC, BNO brownouts (unexpected sensor resets), fw major, fw minor |
| 0x83 | ACK | on command | `[type, seq, result]`, result 0 OK, 1 BAD_ARGS, 2 BUSY, 3 ESTOP, 4 UNKNOWN |
| 0x84 | LOG | rare | ASCII text |

The TELEM_FAST flags are: 0x01 link up, 0x02 e-stop, 0x04 heading hold active, 0x08 open loop, 0x10 IMU ok.

The elevator state values are: 0 unknown, 1 up, 2 down, 3 moving up, 4 moving down, 5 fault.

The reset cause comes from SRC_SRSR: power-on, watchdog, lockup, software, pin, brownout, jtag,
temp, csu.
