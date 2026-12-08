# Flashing the Teensy remotely

The Teensy 4.1 stays plugged into the Jetson over USB, and you work from the laptop over SSH (WiFi).
`tools/flash_teensy.sh` builds the firmware, puts the robot in a safe state, flashes the Teensy and
hands it back to ROS in one step. You don't unplug anything or press the Teensy's program button.

```mermaid
sequenceDiagram
  participant L as Laptop
  participant J as Jetson (flash_teensy.sh)
  participant B as teensy_bridge
  participant T as Teensy 4.1
  L->>L: pio run -e teensy41 (or build on the Jetson)
  L->>J: scp firmware.hex, ssh flash_teensy.sh --hex
  J->>B: /mission/command stop + estop
  J->>B: /teensy/release true (bridge closes /dev/teensy)
  J->>T: open the port at 134 baud (soft reboot)
  T-->>J: HalfKay bootloader (USB 16c0:0478)
  J->>T: teensy_loader_cli --mcu=TEENSY41 -w -v -s
  T-->>J: new firmware boots, serial device is back
  J->>B: /teensy/release false (bridge reopens and re-sends the e-stop)
  B-->>J: /robot/health link_up, firmware version
```

## One-time setup on the Jetson

```bash
cd ~/LARC_OPEN_2026_ROS2
tools/setup_jetson_flash.sh            # Teensy plugged in: it reads its serial number for /dev/teensy
# tools/setup_jetson_flash.sh --no-pio   if you only ever build on the laptop
```

The script asks for sudo where it needs it. It does the following:

| What | Details |
|---|---|
| Packages | `build-essential git libusb-dev usbutils psmisc curl python3-venv` |
| `teensy_loader_cli` | built from PJRC's source (PaulStoffregen/teensy_loader_cli) into `/usr/local/bin` |
| PlatformIO | official installer into `~/.platformio`, `pio` linked into `~/.local/bin`, then a test build of `firmware -e teensy41`. If the Teensy toolchain is not available for aarch64, the script tells you, and you build on the laptop instead |
| udev rules | `tools/udev/00-teensy.rules` (PJRC's rules: user access to the Teensy and its bootloader, ModemManager off) and `99-larc-teensy.rules` made from `tools/udev/99-larc-teensy.rules.in`: `/dev/teensy` points to *this* Teensy, matched on its USB serial number |
| Groups | adds you to `dialout` (log out and back in once) |

The udev rules mean nothing in the flash path needs sudo. To pin a different board, run
`tools/setup_jetson_flash.sh --serial <n>`. Find the number with
`udevadm info -q property -n /dev/ttyACM0 | grep ID_SERIAL_SHORT`.

`teensy_bridge` uses `/dev/teensy` by default (`robot.yaml`, `robot.launch.py port:=`). If the symlink
does not exist yet, it falls back to the single `/dev/serial/by-id/*Teensyduino*` device.

For SSH sessions to reach the running ROS graph, the script sources `/opt/ros/<distro>` and the
workspace's `install/setup.bash`. If your robot uses a non-default `ROS_DOMAIN_ID` or RMW, put the
exports in `~/.larc_env` on the Jetson, for example `export ROS_DOMAIN_ID=7`. The script reads that
file before calling `ros2`.

## Workflows

**From the laptop: build here, flash there.** This is the usual one, and it is the fastest because the
laptop compiles. The laptop needs PlatformIO and bash (Linux/macOS, or Git Bash/WSL on Windows):

```bash
tools/flash_teensy.sh --remote larc@jetson.local
tools/flash_teensy.sh --remote larc@jetson.local --ssh-opt -i --ssh-opt ~/.ssh/jetson   # a specific key
```

**From the laptop: build and flash on the Jetson.** Push or rsync your firmware changes to the Jetson
first, because it builds its own checkout:

```bash
tools/flash_teensy.sh --remote larc@jetson.local --build-remote
```

**From the laptop: flash a given .hex** (for example one from CI):

```bash
tools/flash_teensy.sh --remote larc@jetson.local --hex firmware.hex
```

**On the Jetson itself** (in an SSH shell):

```bash
tools/flash_teensy.sh                     # build with PlatformIO, then flash
tools/flash_teensy.sh --hex firmware.hex  # flash a prebuilt image
tools/flash_teensy.sh --no-ros            # robot stack not running
```

`--remote-dir` sets the checkout path on the Jetson (default `~/LARC_OPEN_2026_ROS2`). `-y` skips the
confirmation prompt. `--help` lists every option. The script is also installed with `larc_bringup`
as `share/larc_bringup/scripts/flash_teensy.sh`.

### What the script does

1. **Preflight.** Checks for `teensy_loader_cli` and whether `teensy_bridge` is running
   (`/teensy/release`).
2. **Firmware image.** Builds with `pio run -e teensy41`, or checks the given `.hex` (Intel HEX with an
   end record). It prints the sha256.
3. **Safe state.** Sends `/mission/command` `auto`, `stop` and `estop`, then `/teensy/release true`,
   which zeroes the drive and closes the port. If another process still holds the port (`fuser`), the
   script stops here and gives the port back.
4. **Bootloader.** Opens the port at 134 baud. Teensyduino's USB serial treats that as "reboot into
   the bootloader". The script waits for the HalfKay device (`16c0:0478`).
5. **Flash.** Runs `teensy_loader_cli --mcu=TEENSY41 -w -v -s <hex>`. With `-s`, a Teensy that missed
   the 134-baud request is soft-rebooted by the loader itself.
6. **Re-enumeration.** Waits for `/dev/teensy` to come back (up to 20 s).
7. **Reconnect.** Sends `/teensy/release false` and waits for `/robot/health` `link_up`, then prints the
   firmware version.

If any step fails, an exit trap still gives the port back to the bridge. A lock file
(`$TMPDIR/larc_flash.lock`) stops two flashes running at once from the CLI and the WebUI.

**The e-stop is left ON on purpose.** A rebooted Teensy starts with its e-stop cleared, so
`teensy_bridge` re-sends the latched operator e-stop when it reopens the port. Release it in the
WebUI once you have checked the robot.

## From the WebUI

**Component tests → Teensy firmware** runs the same script on the Jetson. It is enabled only when the
WebUI runs with the real robot (`robot.launch.py`, backend mode `robot`):

- **Upload .hex** sends a file from the browser. The server checks the record checksums, the end record,
  and that every address is in the Teensy 4.1's flash (0x60000000 to 0x607FFFFF), so a file for another
  board is rejected.
- **Flash .hex** or **Build + flash** asks for confirmation. Before starting the script, it zeroes the
  jog and teleop commands, switches back to AUTO, stops the mission and engages the e-stop.
- A progress bar shows the script's 7 steps, and the full log streams below it.

To dry-run the panel anywhere, set `LARC_FLASH_CMD` to a stand-in command. `LARC_FLASH_SCRIPT`
overrides the script path.

## Troubleshooting

| Symptom | Fix |
|---|---|
| `teensy_loader_cli not found` | run `tools/setup_jetson_flash.sh` |
| `serial port busy (pid …)` | something other than the bridge has the port open (a `pio device monitor`, `screen`). Close it |
| no HalfKay device after the 134-baud reboot | the running firmware crashed or its USB stack is down. Press the Teensy's program button once: the script keeps waiting until `--timeout` |
| `error writing to Teensy` / permission denied | the udev rules are missing (`ls /etc/udev/rules.d/*teensy*`), or you are not in `dialout` yet (log out and in) |
| link does not come back | check `ros2 topic echo /robot/health`. A firmware that does not speak protocol v3 never reports `link_up` |
| `/dev/teensy` missing | wrong serial number in `99-larc-teensy.rules`. Rerun the setup with the board plugged in |
| PlatformIO cannot install the Teensy toolchain on the Jetson | build on the laptop (`--remote` without `--build-remote`) |
