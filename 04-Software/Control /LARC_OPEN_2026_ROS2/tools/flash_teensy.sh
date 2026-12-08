#!/usr/bin/env bash
# Build + flash the Teensy from the laptop (--remote USER@HOST) or on the Jetson. See --help and
# docs/FLASHING.md. The implementation is installed with larc_bringup (share/larc_bringup/scripts).
exec bash "$(dirname "$0")/../ros2_ws/src/larc_bringup/scripts/flash_teensy.sh" "$@"
