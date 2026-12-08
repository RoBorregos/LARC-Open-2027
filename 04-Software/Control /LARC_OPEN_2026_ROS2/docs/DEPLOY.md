# Deploying to the Jetson

You work on the laptop and the code runs on the Jetson Orin. `tools/deploy_jetson.sh` copies the
checkout over SSH, then builds, tests or flashes on the Jetson. It only needs `ssh` and `tar`, so it
works from Git Bash on Windows (no rsync). The Teensy stays plugged into the Jetson, and flashing
works as described in [FLASHING.md](FLASHING.md).

## Laptop, once

| What | How |
|---|---|
| bash, ssh, tar | Linux/macOS, or Git Bash on Windows |
| PlatformIO, to build the firmware here | `uv tool install --python 3.12 platformio` or `pip install platformio`. Check with `cd firmware && pio run -e teensy41` |
| SSH key on the Jetson | `ssh-keygen -t ed25519` if you have none, then `ssh-copy-id USER@HOST`, or append `~/.ssh/id_ed25519.pub` to the Jetson's `~/.ssh/authorized_keys` |
| Default Jetson (optional) | `echo larc@jetson > ~/.larc_jetson`, or `export LARC_JETSON=larc@jetson`. Then the scripts need no host argument |
| Find the Jetson on any link (optional) | An `~/.ssh/config` alias whose `ProxyCommand` is `tools/jetson_proxy.py` (setup in that file's header). It tries direct Ethernet, the hotspots and mDNS at once and uses the best link that answers. Put the alias in `~/.larc_jetson`. `python tools/jetson_proxy.py --probe` shows what it found |

The Jetson is usually reached over Tailscale. The laptop must be signed in to the **same tailnet** as
the Jetson (`tailscale status` lists it). Use its MagicDNS name or its `100.x.y.z` address as HOST.

## Jetson, once

```bash
tools/deploy_jetson.sh USER@HOST --setup      # sync, then tools/setup_jetson.sh on the Jetson (asks for sudo)
```

Run on the Jetson itself with no host set, `tools/deploy_jetson.sh` skips the sync and runs its steps on that
checkout, so `--setup`, `--test` and `--flash` work there too. Don't point `~/.larc_jetson` on the Jetson at
itself: the sync would stream the checkout into itself.

`tools/setup_jetson.sh` can be run again safely. It does the following:

| What | Details |
|---|---|
| ROS 2 | Humble on Ubuntu 22.04 (JetPack 6), Jazzy on 24.04. Uses the official `ros2-apt-source` repository |
| apt | `ros-base`, xacro, robot_state_publisher, joint_state_publisher, tf2_ros, v4l2_camera, ament_cmake_pytest, colcon, rosdep, pyserial, pytest, urdfdom tools |
| pip (`--user`) | fastapi, uvicorn, httpx, mujoco (tests and mock mode), opencv only if JetPack's OpenCV is missing. numpy stays at the distro version |
| ONNX Runtime | keeps a GPU build if there is one. Otherwise tries `onnxruntime-gpu` from the Jetson AI Lab index for JetPack 6, or from `--ort-index URL`. Falls back to CPU onnxruntime |
| Shell | adds ROS + workspace sourcing to `~/.bashrc` and creates `~/.larc_env` for `ROS_DOMAIN_ID` and similar settings |
| ZED 2 | runs `tools/setup_jetson_zed.sh` unless `--setup-arg --no-zed`. Installs what is missing: the ZED SDK for this L4T (default 5.6, from `download.stereolabs.com/zedsdk/<ver>/l4t<L4T>/jetsons`, silent, JetPack's CUDA) and `zed-ros2-wrapper` at the matching tag (`v5.6.0`), built Release in its own workspace `~/zed_ws` (15-30 min the first time; one package at a time so an 8 GB Orin Nano does not run out of RAM). `~/.larc_env` sources it. `--setup-arg --zed-sdk 5.1` picks another SDK; `tools/setup_jetson_zed.sh --force` reinstalls. A failed download only warns, the rest of the setup still runs |
| Teensy | runs `tools/setup_jetson_flash.sh`: teensy_loader_cli, PlatformIO, udev rules, `/dev/teensy` (use `--setup-arg --no-pio` to skip PlatformIO) |
| Build | `colcon build --symlink-install` |

Not automated: the C920 udev names (see [HARDWARE_MAP.md](HARDWARE_MAP.md)). The script reports what is missing at the end.
Log out and back in once afterwards for the `dialout` group.

## Wi-Fi: working mode and competition mode

`tools/setup_jetson_wifi.sh` (or `setup_jetson.sh --wifi-client SSID [--wifi-ap SSID]`) sets up the
Jetson's Wi-Fi to work both ways, with no change between modes:

| Mode | When | Jetson address |
|---|---|---|
| Working | the laptop hotspot (or another saved Wi-Fi) is on when the robot boots. The Jetson joins it and has internet | `<hostname>.local` (DHCP from the laptop) |
| Competition | no known Wi-Fi within 30 s of boot. The Jetson starts its own hotspot (default `LARC-ROBOT`) and the laptop joins it | `10.42.0.1`, also `<hostname>.local` |

```bash
LARC_WIFI_CLIENT_PSK='<laptop hotspot password>' tools/setup_jetson_wifi.sh --client-ssid <laptop hotspot SSID>
# the robot hotspot password: LARC_WIFI_AP_PSK, a prompt, or generated and printed
```

It creates two NetworkManager profiles, `larc-client` (autoconnect, priority 20) and `larc-ap`
(hotspot, no autoconnect). At boot, `larc-wifi.service` waits for a known network and only then
falls back to the hotspot, because an AP profile with autoconnect could win before the scan has seen
the laptop's hotspot. The radio has one mode at a time, so the choice is made at boot. Switch later
with `larc-wifi-mode client`, `larc-wifi-mode ap` or `larc-wifi-mode status`.

It also makes the wired profile stay up without a DHCP server (DHCP retries forever, IPv6 link-local
always up), so a direct cable to the laptop keeps working. Without that change, NetworkManager drops
the link every ~45 s. Windows Mobile Hotspot gives out 192.168.137.x. On Windows, check its SSID under
Settings → Network → Mobile hotspot.

## Every time

```bash
tools/deploy_jetson.sh USER@HOST                 # sync + colcon build
tools/deploy_jetson.sh USER@HOST --test          # + colcon test, exit code is the verdict
tools/deploy_jetson.sh USER@HOST --flash         # + build the firmware here and flash the Teensy there
tools/deploy_jetson.sh USER@HOST --no-sync --no-build --test   # only rerun the tests
```

**From VS Code (Windows).** Double-click `vscode-jetson.bat` in the repo root. It opens the repo in
VS Code and runs the deploy in VS Code's terminal. Use `vscode-jetson.bat test` or
`vscode-jetson.bat flash` for the other steps, and `vscode-jetson.bat open` to only open VS Code.
The bat leaves a flag file, `.vscode/.deploy-on-open`, and a folder-open task in `.vscode/tasks.json`
runs the deploy only when that flag is there. Opening the folder any other way does nothing.

- The first time, VS Code asks to *Allow automatic tasks*. Allow it.
- If the folder is already open in VS Code, close it first, or use the tasks directly: **Ctrl+Shift+B**
  = *Jetson only: sync + build*, and *Terminal → Run Task* has *Teensy only: flash* (no sync, no colcon
  build), *Jetson + Teensy: sync, build, flash*, *deploy + test*, *launch robot stack* and *SSH shell*.
  The tasks run in Git Bash.
- Sim tasks (Docker Desktop running): *Sim: full ROS stack (Docker, :8080)* (`docker compose up sim`),
  *Sim: WebUI only, no ROS (Docker, :8081)* (`docker compose up mock`, starts in seconds) and *Sim: stop*.
- *Open dashboard* (`tools/open_dashboard.sh`) opens every WebUI that answers: the robot, the ROS sim
  and the no-ROS sim, so one, two or all three. It finds the robot from `~/.larc_jetson` through its
  hotspot address, the SSH host name, or the IPv4 / `.local` names the Jetson reports over SSH. If the only
  route is the cable's IPv6 link-local address, which browsers cannot open, it starts an SSH tunnel
  and opens `http://localhost:18080`. `tools/open_dashboard.sh robot|sim` limits the search, and `--print`
  lists the URLs without opening them.

**What is sent.** Every file git tracks, plus untracked files that are not ignored, so uncommitted
edits go too. Files that an earlier deploy sent and that are gone now are deleted on the Jetson.
`ros2_ws/build`, `install`, `log` and `firmware/.pio` on the Jetson are never touched. The
`.deploy_info` file on the Jetson records the commit, the number of uncommitted files and the time.

The build uses `--symlink-install`, so a Python change takes effect when you restart
`robot.launch.py`. A running stack is not restarted for you.
