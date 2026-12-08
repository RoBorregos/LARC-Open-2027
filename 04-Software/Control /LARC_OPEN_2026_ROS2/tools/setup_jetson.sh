#!/usr/bin/env bash
# One-time setup of the Jetson Orin to run, test and flash this stack (docs/DEPLOY.md). Run on the Jetson
# as the robot user from the synced checkout (it calls sudo where needed), or from the laptop with
# tools/deploy_jetson.sh USER@HOST --setup. Safe to run again: every step skips what is already there.
#
#   tools/setup_jetson.sh                    everything
#   tools/setup_jetson.sh --no-pio           no PlatformIO on the Jetson (build firmware on the laptop)
#   tools/setup_jetson.sh --serial 1234560   pin /dev/teensy to that Teensy (default: the one plugged in)
#   tools/setup_jetson.sh --no-flash-setup   skip teensy_loader_cli / udev (tools/setup_jetson_flash.sh)
#   tools/setup_jetson.sh --ort-index URL    pip index with a CUDA/TensorRT onnxruntime-gpu for this JetPack
#   tools/setup_jetson.sh --wifi-client SSID two-way Wi-Fi (tools/setup_jetson_wifi.sh): join SSID (the
#                                            laptop hotspot) when it is there at boot, else be the hotspot
#   tools/setup_jetson.sh --wifi-ap SSID     name of the robot hotspot (default LARC-ROBOT)
#   tools/setup_jetson.sh --no-zed           skip the ZED SDK + zed-ros2-wrapper (tools/setup_jetson_zed.sh),
#                                            which are otherwise installed when missing
#   tools/setup_jetson.sh --zed-sdk 5.6      ZED SDK major.minor for this JetPack (default: setup_jetson_zed.sh)
#
# Ubuntu 22.04 (JetPack 6) gets ROS 2 Humble, Ubuntu 24.04 gets Jazzy. Not automated: the C920 udev names
# (docs/HARDWARE_MAP.md).
set -Eeuo pipefail
HERE="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
REPO="$(cd "$HERE/.." && pwd)"
FLASH_ARGS=(); FLASH_SETUP=1; ORT_INDEX=""; WIFI_ARGS=(); ZED=1; ZED_ARGS=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --no-pio) FLASH_ARGS+=(--no-pio); shift ;;
    --serial) FLASH_ARGS+=(--serial "$2"); shift 2 ;;
    --no-flash-setup) FLASH_SETUP=0; shift ;;
    --ort-index) ORT_INDEX="$2"; shift 2 ;;
    --wifi-client) WIFI_ARGS+=(--client-ssid "$2"); shift 2 ;;
    --wifi-ap) WIFI_ARGS+=(--ap-ssid "$2"); shift 2 ;;
    --no-zed) ZED=0; shift ;;
    --zed-sdk) ZED_ARGS+=(--sdk "$2"); shift 2 ;;
    -h|--help) sed -n '2,19p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) echo "unknown option $1" >&2; exit 2 ;;
  esac
done
say() { echo; echo "==> $*"; }
warn() { echo "!! $*"; }

. /etc/os-release
case "${VERSION_ID:-}" in
  22.04) DISTRO=humble ;;
  24.04) DISTRO=jazzy ;;
  *) echo "Ubuntu ${VERSION_ID:-?} is not supported (22.04 -> Humble, 24.04 -> Jazzy)" >&2; exit 1 ;;
esac
JETPACK="$(dpkg-query -W -f='${Version}' nvidia-jetpack 2>/dev/null || true)"
echo "Ubuntu $VERSION_ID ($(uname -m)), ROS 2 $DISTRO, JetPack ${JETPACK:-not found}"

if [[ ${#WIFI_ARGS[@]} -gt 0 ]]; then   # first: on a fresh Jetson this is what brings the internet
  [[ " ${WIFI_ARGS[*]} " == *" --client-ssid "* ]] || WIFI_ARGS+=(--no-client)
  say "two-way Wi-Fi (tools/setup_jetson_wifi.sh)"
  "$HERE/setup_jetson_wifi.sh" "${WIFI_ARGS[@]}"
fi

say "ROS 2 $DISTRO apt repository"
if [[ -f /opt/ros/$DISTRO/setup.bash ]]; then
  echo "already installed: /opt/ros/$DISTRO"
else
  sudo apt-get update -qq
  sudo apt-get install -y -qq software-properties-common curl locales
  sudo add-apt-repository -y universe >/dev/null
  if ! dpkg -s ros2-apt-source >/dev/null 2>&1; then
    v="$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | sed -n 's/.*"tag_name": *"\([^"]*\)".*/\1/p')"
    curl -fsSL -o /tmp/ros2-apt-source.deb \
      "https://github.com/ros-infrastructure/ros-apt-source/releases/download/$v/ros2-apt-source_$v.${UBUNTU_CODENAME}_all.deb"
    sudo dpkg -i /tmp/ros2-apt-source.deb
  fi
fi

say "apt packages (ROS 2 base, colcon, build/test tools, robot runtime)"
sudo apt-get update -qq
sudo apt-get install -y -qq \
  ros-$DISTRO-ros-base ros-$DISTRO-xacro ros-$DISTRO-robot-state-publisher ros-$DISTRO-joint-state-publisher \
  ros-$DISTRO-tf2-ros ros-$DISTRO-v4l2-camera ros-$DISTRO-ament-cmake-pytest \
  python3-colcon-common-extensions python3-rosdep python3-pip python3-yaml python3-numpy python3-serial \
  python3-pytest liburdfdom-tools v4l-utils usbutils psmisc
[[ -f /etc/ros/rosdep/sources.list.d/20-default.list ]] || sudo rosdep init || true
rosdep update --rosdistro "$DISTRO" >/dev/null 2>&1 || warn "rosdep update failed (offline?), not needed for the build"

say "Python packages (numpy stays at the distro version: the ROS message extensions need it)"
export PIP_BREAK_SYSTEM_PACKAGES=1 PIP_DISABLE_PIP_VERSION_CHECK=1
python3 -c "import numpy; print('numpy==' + numpy.__version__)" >/tmp/larc_constraints.txt
PIP=(python3 -m pip install --user -q -c /tmp/larc_constraints.txt)
"${PIP[@]}" "fastapi>=0.110" "uvicorn>=0.29" "httpx>=0.27" "mujoco>=3.2,<4"
# fastapi/httpx pull in anyio, whose pytest plugin needs pytest >= 7. Ubuntu 22.04 (Humble) ships 6.2.5,
# and with it every pytest run (colcon test) dies at startup on "No module named '_pytest.scope'".
if ! python3 -m pytest --version >/dev/null 2>&1; then "${PIP[@]}" "pytest>=7.4,<8"; fi
python3 -m pytest --version
# JetPack ships its own OpenCV build; keep it when it imports, else use the PyPI wheel.
python3 -c "import cv2" 2>/dev/null && echo "cv2 $(python3 -c 'import cv2; print(cv2.__version__)') (system)" \
  || "${PIP[@]}" "opencv-python-headless>=4.9"

say "ONNX Runtime (vision_node: TensorRT -> CUDA -> CPU, see larc_core/ai_detector.py)"
ort_providers() { python3 -c "import onnxruntime as o; print(' '.join(o.get_available_providers()))" 2>/dev/null || true; }
if [[ "$(ort_providers)" == *CUDAExecutionProvider* ]]; then
  echo "already installed with GPU: $(ort_providers)"
else
  if [[ -z "$ORT_INDEX" && "$JETPACK" == 6.* ]]; then ORT_INDEX="https://pypi.jetson-ai-lab.io/jp6/cu126"; fi
  if [[ -n "$ORT_INDEX" ]] && "${PIP[@]}" --extra-index-url "$ORT_INDEX" onnxruntime-gpu; then
    echo "onnxruntime-gpu from $ORT_INDEX"
  else
    warn "no GPU onnxruntime for this JetPack: installing the CPU build. The AI detector works but is slower."
    warn "Get a matching wheel from https://pypi.jetson-ai-lab.io and rerun with --ort-index <url>."
    "${PIP[@]}" "onnxruntime>=1.18"
  fi
  echo "providers: $(ort_providers)"
fi

say "shell environment (~/.bashrc, ~/.larc_env)"
[[ -f "$HOME/.larc_env" ]] || cat >"$HOME/.larc_env" <<'EOF'
# Sourced by tools/flash_teensy.sh and tools/deploy_jetson.sh before calling ros2. Put ROS settings here.
# export ROS_DOMAIN_ID=7
EOF
grep -q "LARC_OPEN_2026_ROS2" "$HOME/.bashrc" || cat >>"$HOME/.bashrc" <<EOF

# LARC_OPEN_2026_ROS2 (tools/setup_jetson.sh)
[ -f ~/.larc_env ] && . ~/.larc_env
. /opt/ros/$DISTRO/setup.bash
[ -f "$REPO/ros2_ws/install/setup.bash" ] && . "$REPO/ros2_ws/install/setup.bash"
export PATH="\$HOME/.local/bin:\$PATH"
EOF
echo "ok"

if [[ $FLASH_SETUP -eq 1 ]]; then
  say "Teensy flashing (tools/setup_jetson_flash.sh ${FLASH_ARGS[*]:-})"
  "$HERE/setup_jetson_flash.sh" "${FLASH_ARGS[@]}"
fi

if [[ $ZED -eq 1 ]]; then
  say "ZED SDK + zed-ros2-wrapper (tools/setup_jetson_zed.sh ${ZED_ARGS[*]:-})"
  # a failed download (offline) must not stop the rest of the setup: it is reported at the end
  bash "$HERE/setup_jetson_zed.sh" "${ZED_ARGS[@]}" || warn "ZED setup failed (see above): rerun tools/setup_jetson_zed.sh"
  set +u; [[ -f "$HOME/zed_ws/install/setup.bash" ]] && . "$HOME/zed_ws/install/setup.bash"; set -u
fi

say "colcon build"
set +u; . /opt/ros/$DISTRO/setup.bash; set -u
(cd "$REPO/ros2_ws" && colcon build --symlink-install --event-handlers console_cohesion- status-)

say "checks"
if [[ -d /usr/local/zed/include/sl ]]; then echo "ZED SDK: installed"; else
  warn "ZED SDK missing: tools/setup_jetson_zed.sh (or rerun without --no-zed)"; fi
ros2 pkg prefix zed_wrapper >/dev/null 2>&1 && echo "zed_wrapper: $(ros2 pkg prefix zed_wrapper)"   || warn "zed_wrapper not found: robot.launch.py zed:=true will skip the camera"
ls /dev/video_sep /dev/video_ben >/dev/null 2>&1 || warn "/dev/video_sep and /dev/video_ben missing: add the C920 udev rules (docs/HARDWARE_MAP.md) before cams:=true"
echo
echo "Done. Log out and back in once (dialout group). Then from the laptop: tools/deploy_jetson.sh USER@HOST --test"
