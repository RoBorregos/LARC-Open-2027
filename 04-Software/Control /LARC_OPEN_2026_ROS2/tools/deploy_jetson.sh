#!/usr/bin/env bash
# Push this checkout to the Jetson over SSH, then build, test and/or flash there (docs/DEPLOY.md).
# Runs from the laptop (Linux, macOS, or Git Bash on Windows: only ssh and tar are needed, no rsync).
#
#   tools/deploy_jetson.sh larc@jetson.local                 sync + colcon build
#   tools/deploy_jetson.sh larc@jetson.local --test          sync + build + colcon test
#   tools/deploy_jetson.sh larc@jetson.local --flash         sync + build + flash the Teensy (built here)
#   tools/deploy_jetson.sh larc@jetson.local --setup         sync + one-time setup (tools/setup_jetson.sh)
#   tools/deploy_jetson.sh --no-build --test                 host from $LARC_JETSON or ~/.larc_jetson
#   tools/deploy_jetson.sh --setup                           on the Jetson itself (no host set): no sync,
#                                                            the steps run on this checkout
#
# What is sent: every file git tracks plus untracked files that are not ignored, so uncommitted edits go
# too. Files that an earlier deploy sent and that are gone now are deleted on the Jetson. Build output
# (ros2_ws/build, install, log, firmware/.pio) is never touched.
set -Eeuo pipefail

REPO="$(cd "$(dirname "$0")/.." && pwd)"
HOST="${LARC_JETSON:-}"
[[ -z "$HOST" && -f "$HOME/.larc_jetson" ]] && HOST="$(tr -d '[:space:]' <"$HOME/.larc_jetson")"
REMOTE_DIR="${LARC_REMOTE_DIR:-~/LARC_OPEN_2026_ROS2}"
BUILD=1; TEST=0; FLASH=0; SETUP=0; SYNC=1
SSH_OPTS=(); SETUP_ARGS=(); FLASH_ARGS=()

usage() { sed -n '2,15p' "$0" | sed 's/^# \{0,1\}//'; cat <<'EOF'
Options:
  --remote-dir DIR    checkout on the Jetson (default ~/LARC_OPEN_2026_ROS2)
  --no-sync           do not copy files, only run the steps below
  --no-build          skip colcon build
  --test              colcon test + colcon test-result (exit code is the verdict)
  --flash             flash the Teensy: build the firmware here, flash it there (tools/flash_teensy.sh)
  --flash-arg ARG     extra flash_teensy.sh option (repeatable), e.g. --flash-arg --build-remote
  --setup             run tools/setup_jetson.sh on the Jetson first (asks for sudo)
  --setup-arg ARG     extra setup_jetson.sh option (repeatable), e.g. --setup-arg --no-pio
  --ssh-opt OPT       extra ssh option (repeatable), e.g. --ssh-opt -i --ssh-opt ~/.ssh/jetson
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --remote-dir) REMOTE_DIR="$2"; shift 2 ;;
    --no-sync) SYNC=0; shift ;;
    --no-build) BUILD=0; shift ;;
    --test) TEST=1; shift ;;
    --flash) FLASH=1; shift ;;
    --flash-arg) FLASH_ARGS+=("$2"); shift 2 ;;
    --setup) SETUP=1; shift ;;
    --setup-arg) SETUP_ARGS+=("$2"); shift 2 ;;
    --ssh-opt) SSH_OPTS+=("$2"); shift 2 ;;
    -h|--help) usage; exit 0 ;;
    -*) echo "unknown option: $1 (see --help)" >&2; exit 2 ;;
    *) HOST="$1"; shift ;;
  esac
done
# Run on the Jetson itself with no host configured: nothing to copy, run the steps here on this checkout.
# (Pointing the host at the Jetson itself would stream the checkout into itself and can truncate files.)
LOCAL=0
if [[ -z "$HOST" && -f /etc/nv_tegra_release ]]; then LOCAL=1; HOST="$(hostname)"; SYNC=0; REMOTE_DIR="$REPO"; fi
[[ -n "$HOST" ]] || { echo "no Jetson given: pass USER@HOST, set LARC_JETSON, or write it to ~/.larc_jetson" >&2; exit 2; }

say() { echo; echo "==> $*"; }
TTY=(); [[ -t 0 ]] && TTY=(-t)
# Runs a bash script on the Jetson: remote <script> [args...]. ~ in REMOTE_DIR is expanded there.
remote() {
  local script="$1"; shift
  local cmd=(bash -s -- "$REMOTE_DIR" "$@")
  [[ $LOCAL -eq 1 ]] || cmd=(ssh "${SSH_OPTS[@]}" "$HOST" "${cmd[@]}")
  "${cmd[@]}" <<<"set -Eeo pipefail   # no -u: ROS setup scripts read unset variables
d=\"\$1\"; shift; [[ \"\$d\" == '~/'* ]] && d=\"\$HOME/\${d#\~/}\"
$script"
}
# Same, with a terminal (sudo prompts, colours) when we have one.
remote_tty() { if [[ $LOCAL -eq 1 ]]; then bash -c "$1"; else ssh "${SSH_OPTS[@]}" "${TTY[@]}" "$HOST" "$1"; fi; }
ros_env='[[ -f ~/.larc_env ]] && source ~/.larc_env
for r in "${ROS_DISTRO:-}" jazzy humble; do [[ -n "$r" && -f /opt/ros/$r/setup.bash ]] && { source /opt/ros/$r/setup.bash; break; }; done
command -v colcon >/dev/null || { echo "!! ROS 2 / colcon not found on the Jetson: run tools/deploy_jetson.sh --setup"; exit 1; }'

info='echo "    $(hostname) $(uname -m), $(. /etc/os-release && echo "$PRETTY_NAME"), $(cat /etc/nv_tegra_release 2>/dev/null | head -c 40 || true)"'
if [[ $LOCAL -eq 1 ]]; then
  say "running on this Jetson, no sync: $REPO"; bash -c "$info"
else
  say "connect to $HOST"; ssh "${SSH_OPTS[@]}" -o ConnectTimeout=10 "$HOST" "$info"
fi

if [[ $SYNC -eq 1 ]]; then
  say "sync $(git -C "$REPO" rev-parse --short HEAD)$([[ -z "$(git -C "$REPO" status --porcelain)" ]] || echo '+uncommitted') -> $HOST:$REMOTE_DIR"
  tmp="$(mktemp -d)"; trap 'rm -rf "$tmp"' EXIT
  (cd "$REPO" && git ls-files -co --exclude-standard | while IFS= read -r f; do [[ -f "$f" ]] && printf '%s\n' "$f"; done) >"$tmp/manifest"
  (cd "$REPO" && git ls-files -s | awk '$1 == "100755" { print $4 }') >"$tmp/exec"
  printf 'commit %s\ndirty %s\nfrom %s\ndate %s\n' "$(git -C "$REPO" rev-parse HEAD)" \
    "$(git -C "$REPO" status --porcelain | wc -l | tr -d ' ')" "$(hostname)" "$(date -u +%FT%TZ)" >"$tmp/info"
  echo "    $(wc -l <"$tmp/manifest" | tr -d ' ') files"
  remote 'mkdir -p "$d"; [[ -f "$d/.deploy_manifest" ]] && cp "$d/.deploy_manifest" "$d/.deploy_manifest.prev" || : >"$d/.deploy_manifest.prev"'
  # Original mtimes are kept, so colcon only rebuilds the CMake packages whose files really changed.
  mv "$tmp/manifest" "$tmp/.deploy_manifest"; mv "$tmp/exec" "$tmp/.deploy_exec"; mv "$tmp/info" "$tmp/.deploy_info"
  (cd "$REPO" && tar -cf - -T "$tmp/.deploy_manifest" -C "$tmp" .deploy_manifest .deploy_exec .deploy_info) \
    | ssh "${SSH_OPTS[@]}" "$HOST" "d=$REMOTE_DIR; tar -xf - -C \"\$d\""
  remote 'cd "$d"
gone="$(comm -23 <(sort .deploy_manifest.prev) <(sort .deploy_manifest))"
if [[ -n "$gone" ]]; then echo "    removing $(wc -l <<<"$gone") deleted file(s)"; xargs -r -d "\n" rm -f -- <<<"$gone"; fi
xargs -r -d "\n" chmod +x -- <.deploy_exec
rm -f .deploy_manifest.prev'
fi

if [[ $SETUP -eq 1 ]]; then
  say "one-time setup on the Jetson (tools/setup_jetson.sh)"
  remote_tty "bash -lc '$REMOTE_DIR/tools/setup_jetson.sh ${SETUP_ARGS[*]:-}'"
fi

if [[ $BUILD -eq 1 ]]; then
  say "colcon build on the Jetson"
  remote "$ros_env"'
cd "$d/ros2_ws"
colcon build --symlink-install --event-handlers console_cohesion- status- 2>&1 | tail -n 40
exit "${PIPESTATUS[0]}"'
fi

if [[ $TEST -eq 1 ]]; then
  say "colcon test on the Jetson"
  remote "$ros_env"'
cd "$d/ros2_ws" && source install/setup.bash
colcon test --event-handlers console_cohesion- status- >/tmp/larc_colcon_test.log 2>&1 || true
tail -n 5 /tmp/larc_colcon_test.log
colcon test-result --verbose'
fi

if [[ $FLASH -eq 1 ]]; then
  say "flash the Teensy (tools/flash_teensy.sh)"
  fargs=()
  if [[ $LOCAL -eq 0 ]]; then
    fargs=(--remote "$HOST" --remote-dir "$REMOTE_DIR")
    for o in "${SSH_OPTS[@]}"; do fargs+=(--ssh-opt "$o"); done
  fi
  bash "$REPO/tools/flash_teensy.sh" "${fargs[@]}" "${FLASH_ARGS[@]}"
fi

say "done"
