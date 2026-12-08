#!/usr/bin/env bash
# Open the WebUI of whatever is running: the robot (Jetson), the Docker sim (:8080, ROS stack) and/or the
# mock sim (:8081, no ROS). Each candidate is asked for /api/health, which says what it is.
#
#   tools/open_dashboard.sh          every dashboard that answers
#   tools/open_dashboard.sh robot    only the robot          tools/open_dashboard.sh sim   only the sims
#   tools/open_dashboard.sh --print  list them, open nothing
#
# The robot is found from LARC_JETSON / ~/.larc_jetson (user@host or an ~/.ssh/config alias): its hotspot
# address 10.42.0.1, the SSH host name, then the IPv4 addresses and <hostname>.local the Jetson reports over
# SSH. Over a bare cable the only route is often an IPv6 link-local address, which browsers cannot open:
# then an SSH tunnel (localhost:18080 -> Jetson :8080) is started in the background and opened instead.
set -uo pipefail
WHICH="all"; PRINT=0
for a in "$@"; do
  case "$a" in
    robot|sim|all) WHICH="$a" ;;
    --print) PRINT=1 ;;
    -h|--help) sed -n '2,12p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) echo "unknown argument $a" >&2; exit 2 ;;
  esac
done
PORT=8080; TUNNEL=18080

# /api/health -> the backend mode (robot | sim | mock), empty when nothing answers
mode_of() {
  curl -fsS --connect-timeout 1 --max-time 3 "$1/api/health" 2>/dev/null \
    | sed -n 's/.*"mode" *: *"\([a-z]*\)".*/\1/p'
}
open_url() {
  case "$(uname -s)" in
    MINGW*|MSYS*|CYGWIN*) cmd.exe //c start "" "$1" ;;
    Darwin) open "$1" ;;
    *) if grep -qi microsoft /proc/version 2>/dev/null; then cmd.exe /c start "" "$1"
       else xdg-open "$1" >/dev/null 2>&1 & fi ;;
  esac
}
FOUND=()   # "label url"
add() { FOUND+=("$1 $2"); echo "  $1: $2"; }

# ---------------------------------------------------------------- sims (and an earlier robot tunnel)
robot_url=""
echo "looking for dashboards..."
for p in 8080 8081 $TUNNEL; do
  m="$(mode_of "http://localhost:$p")"
  case "$m" in
    sim)  [[ $WHICH != robot ]] && add "sim (ROS stack)" "http://localhost:$p" ;;
    mock) [[ $WHICH != robot ]] && add "sim (no ROS)" "http://localhost:$p" ;;
    robot) robot_url="http://localhost:$p" ;;          # the tunnel from a previous run
  esac
done

# ---------------------------------------------------------------- robot
host="${LARC_JETSON:-}"
[[ -z "$host" && -f "$HOME/.larc_jetson" ]] && host="$(tr -d '[:space:]' <"$HOME/.larc_jetson")"
if [[ $WHICH != sim && -n "$host" && -z "$robot_url" ]]; then
  try() { [[ -n "$1" && "$(mode_of "http://$1:$PORT")" == robot ]] && robot_url="http://$1:$PORT"; }
  name="$(ssh -G "$host" 2>/dev/null | sed -n 's/^hostname //p')"
  try 10.42.0.1
  [[ -z "$robot_url" && -n "$name" && "$name" != *:* ]] && try "$name"
  if [[ -z "$robot_url" ]]; then
    # ask the Jetson (works over any route SSH has, link-local included)
    info="$(ssh -o ConnectTimeout=4 -o BatchMode=yes "$host" \
      'echo "H $(hostname)"; hostname -I; curl -fsS --max-time 2 http://localhost:'$PORT'/api/health >/dev/null && echo UP' 2>/dev/null)"
    if [[ -n "$info" ]]; then
      for ip in $(sed -n '2p' <<<"$info"); do
        [[ "$ip" == *:* ]] && continue
        try "$ip" && break
      done
      [[ -z "$robot_url" ]] && try "$(sed -n 's/^H //p' <<<"$info").local"
      if [[ -z "$robot_url" ]] && grep -q '^UP$' <<<"$info"; then
        echo "  robot only reachable over SSH: tunnel localhost:$TUNNEL -> Jetson :$PORT"
        if ssh -f -N -o ExitOnForwardFailure=yes -o ServerAliveInterval=15 -o BatchMode=yes \
             -L "$TUNNEL:localhost:$PORT" "$host" 2>/dev/null \
           && [[ "$(mode_of "http://localhost:$TUNNEL")" == robot ]]; then
          robot_url="http://localhost:$TUNNEL"
        fi
      elif [[ -z "$robot_url" ]]; then
        echo "  robot: the Jetson answers SSH but its WebUI is not running (task \"Jetson: launch robot stack\")"
      fi
    else
      echo "  robot: $host not reachable over SSH"
    fi
  fi
fi
[[ -n "$robot_url" && $WHICH != sim ]] && add "robot" "$robot_url"

if [[ ${#FOUND[@]} -eq 0 ]]; then
  echo
  echo "No dashboard is running. Start one with a VS Code task:"
  echo "  Sim: full ROS stack (Docker, :8080) | Sim: WebUI only, no ROS (Docker, :8081) | Jetson: launch robot stack"
  exit 1
fi
[[ $PRINT -eq 1 ]] && exit 0
for f in "${FOUND[@]}"; do open_url "${f##* }"; done
echo "opened ${#FOUND[@]} dashboard(s)"
