#!/usr/bin/env bash
# ZED 2 on the Jetson: StereoLabs ZED SDK + zed-ros2-wrapper (docs/DEPLOY.md). tools/setup_jetson.sh runs
# this unless --no-zed. Run on the Jetson as the robot user (it calls sudo where needed). Safe to run
# again: an installed SDK of the right version and a built wrapper at the right tag are left alone.
#
#   tools/setup_jetson_zed.sh                     install what is missing
#   tools/setup_jetson_zed.sh --sdk 5.6           ZED SDK major.minor (default below; the wrapper tag follows)
#   tools/setup_jetson_zed.sh --wrapper-ref REF   zed-ros2-wrapper tag / branch (default v<sdk>.0)
#   tools/setup_jetson_zed.sh --ws DIR            wrapper workspace (default ~/zed_ws)
#   tools/setup_jetson_zed.sh --force             reinstall the SDK and rebuild the wrapper
#
# The wrapper lives in its own workspace so deploys of this repo never rebuild it (~15-30 min on an
# Orin Nano); ~/.larc_env sources it, so ros2 launch / deploy_jetson.sh / the WebUI all see zed_wrapper.
set -Eeuo pipefail
SDK="5.6"                        # zed-ros2-wrapper v5.6.0 needs SDK 5.6 (v5.0.7+ supported, README)
WRAPPER_REF=""
WS="$HOME/zed_ws"
FORCE=0
while [[ $# -gt 0 ]]; do
  case "$1" in
    --sdk) SDK="$2"; shift 2 ;;
    --wrapper-ref) WRAPPER_REF="$2"; shift 2 ;;
    --ws) WS="$2"; shift 2 ;;
    --force) FORCE=1; shift ;;
    -h|--help) sed -n '2,13p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) echo "unknown option $1" >&2; exit 2 ;;
  esac
done
[[ "$SDK" =~ ^[0-9]+\.[0-9]+$ ]] || { echo "--sdk wants major.minor, e.g. 5.6" >&2; exit 2; }
WRAPPER_REF="${WRAPPER_REF:-v$SDK.0}"
say() { echo; echo "==> $*"; }
warn() { echo "!! $*"; }

# ---------------------------------------------------------------- platform
if [[ ! -f /etc/nv_tegra_release ]]; then
  warn "not a Jetson (/etc/nv_tegra_release missing): the ZED SDK installer here is the Jetson one. Skipping."
  exit 0
fi
# "# R36 (release), REVISION: 4.4, ..." -> 36.4 (StereoLabs builds per L4T major.minor)
L4T="$(sed -n 's/^# R\([0-9]*\) (release), REVISION: \([0-9]*\)\..*/\1.\2/p' /etc/nv_tegra_release)"
[[ -n "$L4T" ]] || { echo "cannot read the L4T version from /etc/nv_tegra_release" >&2; exit 1; }
. /etc/os-release
case "${VERSION_ID:-}" in 22.04) DISTRO=humble ;; 24.04) DISTRO=jazzy ;; *) echo "Ubuntu ${VERSION_ID:-?} not supported" >&2; exit 1 ;; esac
echo "L4T $L4T, ROS 2 $DISTRO, ZED SDK $SDK, zed-ros2-wrapper $WRAPPER_REF, workspace $WS"

sdk_version() {   # installed SDK as major.minor.patch, "unknown" if present but unreadable, empty if none
  local z=/usr/local/zed v
  [[ -d $z/include/sl || -d $z/lib ]] || return 0
  v="$(sed -n 's/.*PACKAGE_VERSION *"\([0-9][0-9.]*\)".*/\1/p' "$z"/zed-config-version.cmake 2>/dev/null | head -n1)"
  if [[ -z "$v" && -f $z/include/sl/Camera.hpp ]]; then
    local p=() n
    for n in MAJOR MINOR PATCH; do
      p+=("$(sed -n "s/^#define ZED_SDK_${n}_VERSION\(_NUMBER\)\{0,1\} *\([0-9]*\).*/\2/p" $z/include/sl/Camera.hpp | head -n1)")
    done
    [[ -n "${p[0]}" ]] && v="${p[0]}.${p[1]:-0}.${p[2]:-0}"
  fi
  echo "${v:-unknown}"
}

# ---------------------------------------------------------------- CUDA (the SDK uses JetPack's, the wrapper build needs nvcc)
say "CUDA"
if [[ -x /usr/local/cuda/bin/nvcc ]]; then
  echo "ok: $(/usr/local/cuda/bin/nvcc --version | sed -n 's/.*release \([0-9.]*\).*/CUDA \1/p')"
else
  echo "nvcc missing: installing nvidia-jetpack-dev (CUDA toolkit from JetPack, a few GB)"
  sudo apt-get update -qq
  sudo apt-get install -y -qq nvidia-jetpack-dev
fi

# ---------------------------------------------------------------- ZED SDK
say "ZED SDK $SDK for L4T $L4T"
have="$(sdk_version)"
if [[ -n "$have" && $FORCE -eq 0 && ( "$have" == "$SDK".* || "$have" == unknown ) ]]; then
  echo "already installed: $have"
else
  [[ -n "$have" ]] && echo "installed: $have, wanted $SDK: reinstalling"
  sudo apt-get update -qq
  sudo apt-get install -y -qq --no-install-recommends curl zstd libpng-dev libgomp1 libusb-1.0-0-dev
  cache="$HOME/.cache/larc"; mkdir -p "$cache"
  run="$cache/ZED_SDK_L4T${L4T}_v${SDK}.run"
  url="https://download.stereolabs.com/zedsdk/$SDK/l4t$L4T/jetsons"
  if [[ ! -s "$run" ]]; then
    echo "download $url"
    curl -fL --retry 3 --connect-timeout 20 -o "$run.part" "$url"
    mv "$run.part" "$run"
  fi
  # An unknown SDK / L4T pair redirects to the StereoLabs home page (HTML, HTTP 200): the installer is a
  # makeself shell archive.
  if [[ "$(head -c 2 "$run")" != "#!" ]]; then
    rm -f "$run"
    echo "no ZED SDK $SDK for L4T $L4T at $url (got a web page). Pick a version listed for this JetPack on" >&2
    echo "https://www.stereolabs.com/developers/release and pass --sdk X.Y (setup_jetson.sh --zed-sdk X.Y)." >&2
    exit 1
  fi
  chmod +x "$run"
  sudo -v                                   # the installer calls sudo itself; it refuses to run as root
  # silent: no prompts; skip_cuda: JetPack provides CUDA; the tools (ZED_Diagnostic, ZED_Explorer) stay
  "$run" -- silent skip_cuda
  have="$(sdk_version)"
  [[ -n "$have" ]] || { echo "the ZED SDK installer finished but /usr/local/zed has no SDK" >&2; exit 1; }
  echo "installed: $have"
fi

# ---------------------------------------------------------------- zed-ros2-wrapper
say "zed-ros2-wrapper $WRAPPER_REF in $WS"
set +u; . "/opt/ros/$DISTRO/setup.bash"; set -u
src="$WS/src/zed-ros2-wrapper"
stamp="$WS/.larc_built"                    # "<wrapper ref> <sdk version>" of the last good build
want="$WRAPPER_REF $have"
if [[ $FORCE -eq 0 && -f "$stamp" && "$(cat "$stamp")" == "$want" && -d "$WS/install/zed_wrapper" ]]; then
  echo "already built: $want"
else
  mkdir -p "$WS/src"
  if [[ -d "$src/.git" ]]; then
    git -C "$src" fetch -q --tags origin
  else
    git clone -q https://github.com/stereolabs/zed-ros2-wrapper.git "$src"
  fi
  git -C "$src" -c advice.detachedHead=false checkout -q "$WRAPPER_REF"
  echo "source: $(git -C "$src" describe --tags --always)"
  # zed_msgs etc. come from apt through rosdep (no longer a submodule)
  sudo apt-get update -qq
  rosdep update --rosdistro "$DISTRO" >/dev/null 2>&1 || warn "rosdep update failed (offline?)"
  rosdep install --from-paths "$WS/src" --ignore-src -r -y --rosdistro "$DISTRO"
  # One package at a time and half the cores: the wrapper's components need a lot of RAM to compile and
  # an 8 GB Orin Nano runs out with the default parallelism.
  jobs=$(( $(nproc) / 2 )); (( jobs < 1 )) && jobs=1
  (cd "$WS" && MAKEFLAGS="-j$jobs" colcon build --symlink-install --parallel-workers 1 \
     --packages-skip zed_debug --cmake-args=-DCMAKE_BUILD_TYPE=Release \
     --event-handlers console_cohesion- status-)
  echo "$want" >"$stamp"
fi

# ---------------------------------------------------------------- environment
say "environment (~/.larc_env sources the wrapper workspace)"
line="[ -f \"$WS/install/setup.bash\" ] && . \"$WS/install/setup.bash\"   # zed-ros2-wrapper (tools/setup_jetson_zed.sh)"
[[ -f "$HOME/.larc_env" ]] || : >"$HOME/.larc_env"
{ grep -vF "(tools/setup_jetson_zed.sh)" "$HOME/.larc_env" || true; printf '%s\n' "$line"; } >"$HOME/.larc_env.new"
mv "$HOME/.larc_env.new" "$HOME/.larc_env"
set +u; . "$WS/install/setup.bash"; set -u
ros2 pkg prefix zed_wrapper >/dev/null && echo "zed_wrapper: $(ros2 pkg prefix zed_wrapper)"
echo
echo "ZED ready: SDK $have, zed-ros2-wrapper $WRAPPER_REF. Open the ZED 2 once while the Jetson has internet"
echo "(ros2 launch larc_bringup robot.launch.py): the SDK downloads the camera's factory calibration into"
echo "/usr/local/zed/settings and needs no internet after that."
