#!/usr/bin/env bash
# Build and flash the Teensy 4.1 firmware without touching the robot (docs/FLASHING.md).
#
# On the Jetson (Teensy plugged in there):
#   flash_teensy.sh                      build with PlatformIO on the Jetson, then flash
#   flash_teensy.sh --hex firmware.hex   flash a prebuilt .hex
# From the laptop (over SSH):
#   flash_teensy.sh --remote larc@jetson.local                 build here, scp the .hex, flash there
#   flash_teensy.sh --remote larc@jetson.local --build-remote  build and flash on the Jetson
#   flash_teensy.sh --remote larc@jetson.local --hex my.hex    flash a given .hex
#
# Steps on the Jetson: build (optional) -> e-stop + stop the mission -> release the serial port held by
# teensy_bridge (/teensy/release) -> soft-reboot the Teensy into its bootloader (134-baud trick, then
# teensy_loader_cli -s) -> teensy_loader_cli -w -v -> wait for the serial device -> give the port back
# to the bridge and wait for the link. The operator e-stop is left ON: release it in the WebUI.
#
# Progress lines for the WebUI: "::step <i>/<n> <text>", "::done <text>", "::fail <text>".
set -Eeuo pipefail

PORT="${LARC_TEENSY_PORT:-/dev/teensy}"
MCU="${LARC_TEENSY_MCU:-TEENSY41}"
PIO_ENV="${LARC_PIO_ENV:-teensy41}"
FW_DIR="${LARC_FW_DIR:-}"
HEX=""
BUILD=""                 # "" = decide (build when no --hex)
USE_ROS=1
REACQUIRE=1
YES=0
BOOT_TIMEOUT=60
REMOTE=""
REMOTE_DIR="${LARC_REMOTE_DIR:-~/LARC_OPEN_2026_ROS2}"
BUILD_REMOTE=0
SSH_OPTS=()

usage() { sed -n '2,17p' "$0" | sed 's/^# \{0,1\}//'; cat <<'EOF'
Options:
  --hex FILE          flash this Intel HEX instead of building
  --build             build with PlatformIO first (default when no --hex)
  --fw-dir DIR        firmware directory (default: <repo>/firmware, found from this script)
  --env NAME          PlatformIO environment (default teensy41)
  --port DEV          Teensy serial device (default /dev/teensy, udev symlink)
  --mcu NAME          teensy_loader_cli --mcu (default TEENSY41)
  --no-ros            do not call ROS (no bridge running)
  --keep-released     do not give the port back to teensy_bridge afterwards
  --timeout S         bootloader + flash timeout in seconds (default 60)
  -y, --yes           do not ask for confirmation
  --remote USER@HOST  run the flash on the Jetson over SSH (laptop side)
  --remote-dir DIR    repository on the Jetson (default ~/LARC_OPEN_2026_ROS2)
  --build-remote      with --remote: build on the Jetson instead of here
  --ssh-opt OPT       extra ssh/scp option (repeatable), e.g. --ssh-opt -i --ssh-opt ~/.ssh/jetson
EOF
}

PASS=()                  # options forwarded to the Jetson in --remote mode
while [[ $# -gt 0 ]]; do
  case "$1" in
    --hex) HEX="$2"; shift 2 ;;
    --build) BUILD=1; shift ;;
    --fw-dir) FW_DIR="$2"; shift 2 ;;
    --env) PIO_ENV="$2"; PASS+=(--env "$2"); shift 2 ;;
    --port) PORT="$2"; PASS+=(--port "$2"); shift 2 ;;
    --mcu) MCU="$2"; PASS+=(--mcu "$2"); shift 2 ;;
    --no-ros) USE_ROS=0; PASS+=(--no-ros); shift ;;
    --keep-released) REACQUIRE=0; PASS+=(--keep-released); shift ;;
    --timeout) BOOT_TIMEOUT="$2"; PASS+=(--timeout "$2"); shift 2 ;;
    -y|--yes) YES=1; shift ;;
    --remote) REMOTE="$2"; shift 2 ;;
    --remote-dir) REMOTE_DIR="$2"; shift 2 ;;
    --build-remote) BUILD_REMOTE=1; shift ;;
    --ssh-opt) SSH_OPTS+=("$2"); shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "unknown option: $1 (see --help)" >&2; exit 2 ;;
  esac
done

STEP=0; NSTEPS=7
step() { STEP=$((STEP + 1)); echo "::step ${STEP}/${NSTEPS} $*"; }
log() { echo "    $*"; }
die() { echo "::fail $*"; exit 1; }

# ---------------------------------------------------------------- locate the firmware
find_fw_dir() {
  [[ -n "$FW_DIR" ]] && { echo "$FW_DIR"; return; }
  local here; here="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
  local c
  for c in "$here/../../../../firmware" "$here/../firmware" "$here/../../../../../../firmware" \
           "$here/../../../../../firmware"; do
    [[ -f "$c/platformio.ini" ]] && { (cd "$c" && pwd); return; }
  done
  echo ""
}

pio_cmd() {
  if command -v pio >/dev/null 2>&1; then echo pio
  elif command -v platformio >/dev/null 2>&1; then echo platformio
  elif [[ -x "$HOME/.platformio/penv/bin/pio" ]]; then echo "$HOME/.platformio/penv/bin/pio"
  elif [[ -x "$HOME/.platformio/penv/Scripts/pio.exe" ]]; then echo "$HOME/.platformio/penv/Scripts/pio.exe"
  else echo ""; fi
}

build_fw() {
  local fw; fw="$(find_fw_dir)"
  [[ -n "$fw" ]] || die "firmware directory not found (use --fw-dir)"
  local pio; pio="$(pio_cmd)"
  [[ -n "$pio" ]] || die "PlatformIO not found (tools/setup_jetson_flash.sh installs it, or build on the laptop with --remote)"
  log "pio run -e $PIO_ENV in $fw"
  if ! "$pio" run -d "$fw" -e "$PIO_ENV" 2>&1 | sed 's/^/    | /'; then die "build failed"; fi
  HEX="$fw/.pio/build/$PIO_ENV/firmware.hex"
  [[ -f "$HEX" ]] || die "build produced no $HEX"
}

check_hex() {
  [[ -f "$1" ]] || die "no such file: $1"
  [[ "$(head -c 1 "$1")" == ":" ]] || die "$1 is not an Intel HEX file"
  tail -n 3 "$1" | tr -d '\r' | grep -i '^:00000001FF$' >/dev/null || die "$1 has no Intel HEX end record (truncated?)"
}

confirm() {
  [[ $YES -eq 1 || ! -t 0 ]] && return 0
  read -r -p "The robot will be e-stopped and the Teensy reflashed. Continue? [y/N] " a
  [[ "$a" == [yY]* ]] || { echo "aborted"; exit 1; }
}

# ================================================================ laptop side: --remote
if [[ -n "$REMOTE" ]]; then
  NSTEPS=3
  confirm
  RFLAGS=(--yes "${PASS[@]}")
  TTY=(); [[ -t 0 ]] && TTY=(-t)
  if [[ $BUILD_REMOTE -eq 1 ]]; then
    [[ -z "$HEX" ]] || die "--hex and --build-remote are exclusive"
    step "build and flash on $REMOTE"
    exec ssh "${SSH_OPTS[@]}" "${TTY[@]}" "$REMOTE" "bash -lc \"$REMOTE_DIR/tools/flash_teensy.sh --build ${RFLAGS[*]}\""
  fi
  step "firmware image"
  if [[ -z "$HEX" ]]; then build_fw; fi
  check_hex "$HEX"
  log "$HEX ($(wc -c <"$HEX") bytes)"
  step "copy to $REMOTE"
  RHEX="/tmp/larc_firmware_$(date +%s).hex"
  scp "${SSH_OPTS[@]}" -q "$HEX" "$REMOTE:$RHEX" || die "scp failed"
  step "flash on $REMOTE"
  exec ssh "${SSH_OPTS[@]}" "${TTY[@]}" "$REMOTE" "bash -lc \"$REMOTE_DIR/tools/flash_teensy.sh --hex $RHEX ${RFLAGS[*]}; rc=\\\$?; rm -f $RHEX; exit \\\$rc\""
fi

# ================================================================ Jetson side
[[ "$(uname -s)" == Linux ]] || die "flashing runs on the Jetson (Linux). From here use --remote USER@HOST"
[[ -z "$BUILD" && -z "$HEX" ]] && BUILD=1
[[ -n "$BUILD" && -n "$HEX" ]] && die "--build and --hex are exclusive"

# one flash at a time (CLI and WebUI)
exec 9>"${TMPDIR:-/tmp}/larc_flash.lock"
flock -n 9 || die "another flash is running"

ros_ok() {
  [[ $USE_ROS -eq 1 ]] || return 1
  if ! command -v ros2 >/dev/null 2>&1; then
    # ROS setup scripts read unset variables: under set -u that silently ended this script over SSH
    set +u
    [[ -f "$HOME/.larc_env" ]] && source "$HOME/.larc_env"
    local distro="${ROS_DISTRO:-}"
    [[ -z "$distro" ]] && for d in jazzy humble; do [[ -d /opt/ros/$d ]] && distro=$d && break; done
    [[ -n "$distro" && -f /opt/ros/$distro/setup.bash ]] && source "/opt/ros/$distro/setup.bash" >/dev/null 2>&1 || true
    local fw; fw="$(find_fw_dir)"
    [[ -n "$fw" && -f "$fw/../ros2_ws/install/setup.bash" ]] && source "$fw/../ros2_ws/install/setup.bash" >/dev/null 2>&1 || true
    set -u
  fi
  command -v ros2 >/dev/null 2>&1
}
svc() {  # svc <name> <type> <yaml>
  timeout 20 ros2 service call "$1" "$2" "$3" 2>&1 | grep -E "success|ok=|message" | sed 's/^/    /' || true
}
real_port() {  # the configured device, else the single by-id Teensy
  if [[ -e "$PORT" ]]; then readlink -f "$PORT"; return; fi
  local d=(/dev/serial/by-id/*Teensyduino*)
  [[ ${#d[@]} -eq 1 && -e "${d[0]}" ]] && readlink -f "${d[0]}" || echo ""
}
halfkay() { lsusb -d 16c0:0478 >/dev/null 2>&1; }

RELEASED=0
cleanup() {
  local rc=$?
  if [[ $RELEASED -eq 1 && $REACQUIRE -eq 1 ]]; then
    echo "    giving the serial port back to teensy_bridge"
    svc /teensy/release std_srvs/srv/SetBool "{data: false}"
  fi
  exit $rc
}
trap cleanup EXIT

step "preflight"
command -v teensy_loader_cli >/dev/null 2>&1 || die "teensy_loader_cli not installed (tools/setup_jetson_flash.sh)"
HAVE_ROS=0
if ros_ok && timeout 15 ros2 service list 2>/dev/null | grep -x /teensy/release >/dev/null; then
  HAVE_ROS=1; log "teensy_bridge found (/teensy/release)"
else
  log "teensy_bridge not reachable over ROS: flashing without it"
fi
[[ -n "$HEX" ]] && check_hex "$HEX"
confirm

step "firmware image"
if [[ -n "$BUILD" ]]; then build_fw; check_hex "$HEX"; fi
log "$HEX ($(wc -c <"$HEX") bytes, sha256 $(sha256sum "$HEX" | cut -c1-12))"

step "robot to a safe state, release the serial port"
if [[ $HAVE_ROS -eq 1 ]]; then
  svc /mission/command larc_interfaces/srv/MissionCommand "{command: auto}"
  svc /mission/command larc_interfaces/srv/MissionCommand "{command: stop}"
  svc /mission/command larc_interfaces/srv/MissionCommand "{command: estop}"
  svc /teensy/release std_srvs/srv/SetBool "{data: true}"
  RELEASED=1
  sleep 0.5
fi
DEV="$(real_port)"
if [[ -n "$DEV" ]] && command -v fuser >/dev/null 2>&1 && fuser "$DEV" >/dev/null 2>&1; then
  log "$DEV is still open by: $(fuser "$DEV" 2>&1 | tr -s ' ')"
  die "serial port busy: stop the process above (or teensy_bridge) and retry"
fi

step "reboot the Teensy into its bootloader"
if halfkay; then
  log "already in the bootloader"
elif [[ -n "$DEV" ]]; then
  log "134-baud soft reboot on $DEV"
  stty -F "$DEV" 134 >/dev/null 2>&1 || true
  for _ in $(seq 1 50); do halfkay && break; sleep 0.1; done
  halfkay && log "bootloader is up" || log "no bootloader yet, teensy_loader_cli -s will retry"
else
  log "no serial device; waiting for a bootloader (press the button if this times out)"
fi

step "flash"
if ! timeout "$BOOT_TIMEOUT" teensy_loader_cli --mcu="$MCU" -w -v -s "$HEX" 2>&1 | sed 's/^/    | /'; then
  die "teensy_loader_cli failed (timeout ${BOOT_TIMEOUT}s?). A Teensy left in the bootloader is safe: rerun to retry"
fi

step "wait for the serial device"
for _ in $(seq 1 200); do
  if ! halfkay && [[ -n "$(real_port)" ]]; then break; fi
  sleep 0.1
done
DEV="$(real_port)"
[[ -n "$DEV" ]] || die "the Teensy did not come back as a serial device within 20 s"
log "$PORT -> $DEV"

step "reconnect teensy_bridge"
if [[ $HAVE_ROS -eq 1 && $REACQUIRE -eq 1 ]]; then
  svc /teensy/release std_srvs/srv/SetBool "{data: false}"
  RELEASED=0
  up=0
  for _ in $(seq 1 6); do
    h="$(timeout 5 ros2 topic echo --once /robot/health 2>/dev/null || true)"
    if grep "link_up: true" >/dev/null <<<"$h"; then
      up=1; log "link up, firmware $(grep -m1 '^firmware:' <<<"$h" | cut -d: -f2- | tr -d " '")"; break
    fi
  done
  [[ $up -eq 1 ]] || die "flashed, but teensy_bridge did not get a link (check robot.launch port:=$PORT)"
else
  log "bridge not reconnected (--keep-released or no ROS)"
fi
echo "::done flashed $(basename "$HEX"). The e-stop is still ON: release it in the WebUI when the robot is safe"
