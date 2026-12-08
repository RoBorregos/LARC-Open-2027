#!/usr/bin/env bash
# One-time Jetson setup for remote Teensy flashing (docs/FLASHING.md). Run on the Jetson as the robot
# user (it calls sudo where needed):
#   tools/setup_jetson_flash.sh                  everything
#   tools/setup_jetson_flash.sh --serial 1234560 udev symlink for that serial (default: the Teensy plugged in now)
#   tools/setup_jetson_flash.sh --no-pio         skip PlatformIO (build on the laptop and use --remote)
set -Eeuo pipefail
HERE="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
REPO="$(cd "$HERE/.." && pwd)"
SERIAL=""; PIO=1
while [[ $# -gt 0 ]]; do
  case "$1" in
    --serial) SERIAL="$2"; shift 2 ;;
    --no-pio) PIO=0; shift ;;
    -h|--help) sed -n '2,7p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) echo "unknown option $1" >&2; exit 2 ;;
  esac
done
say() { echo; echo "==> $*"; }

say "packages (libusb for teensy_loader_cli, usbutils, psmisc for fuser)"
sudo apt-get update -qq
sudo apt-get install -y -qq build-essential git libusb-dev usbutils psmisc curl python3-venv

say "teensy_loader_cli"
if command -v teensy_loader_cli >/dev/null 2>&1; then
  echo "already installed: $(command -v teensy_loader_cli)"
else
  tmp="$(mktemp -d)"
  git clone -q --depth 1 https://github.com/PaulStoffregen/teensy_loader_cli "$tmp/tlc"
  make -s -C "$tmp/tlc"                    # OS=LINUX, libusb-0.1 (libusb-dev)
  sudo install -m 0755 "$tmp/tlc/teensy_loader_cli" /usr/local/bin/teensy_loader_cli
  rm -rf "$tmp"
  echo "installed /usr/local/bin/teensy_loader_cli"
fi

if [[ $PIO -eq 1 ]]; then
  say "PlatformIO (the firmware is a PlatformIO project)"
  if command -v pio >/dev/null 2>&1 || [[ -x "$HOME/.platformio/penv/bin/pio" ]]; then
    echo "already installed"
  else
    curl -fsSL -o /tmp/get-platformio.py https://raw.githubusercontent.com/platformio/platformio-core-installer/master/get-platformio.py
    python3 /tmp/get-platformio.py
  fi
  mkdir -p "$HOME/.local/bin"
  ln -sf "$HOME/.platformio/penv/bin/pio" "$HOME/.local/bin/pio"
  ln -sf "$HOME/.platformio/penv/bin/platformio" "$HOME/.local/bin/platformio"
  say "PlatformIO toolchain for teensy41 (first build downloads ~200 MB)"
  if ! "$HOME/.platformio/penv/bin/pio" run -d "$REPO/firmware" -e teensy41; then
    echo "!! the build on the Jetson failed. Build on the laptop instead: tools/flash_teensy.sh --remote USER@HOST"
  fi
fi

say "udev rules"
sudo install -m 0644 "$HERE/udev/00-teensy.rules" /etc/udev/rules.d/00-teensy.rules
if [[ -z "$SERIAL" ]]; then
  dev="$(ls /dev/serial/by-id/*Teensyduino* 2>/dev/null | head -n1 || true)"
  if [[ -n "$dev" ]]; then
    SERIAL="$(udevadm info -q property -n "$dev" | sed -n 's/^ID_SERIAL_SHORT=//p')"
  fi
fi
if [[ -n "$SERIAL" ]]; then
  sed "s/@SERIAL@/$SERIAL/" "$HERE/udev/99-larc-teensy.rules.in" | sudo tee /etc/udev/rules.d/99-larc-teensy.rules >/dev/null
  echo "/dev/teensy -> Teensy serial $SERIAL"
else
  echo "!! no Teensy found (plug it in, or pass --serial). Writing a rule without the serial match"
  sed 's/, ATTRS{serial}=="@SERIAL@"//' "$HERE/udev/99-larc-teensy.rules.in" | sudo tee /etc/udev/rules.d/99-larc-teensy.rules >/dev/null
fi
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=tty --subsystem-match=usb
sudo usermod -aG dialout "$USER" || true

say "check"
sleep 1
ls -l /dev/teensy 2>/dev/null || echo "/dev/teensy not present yet (Teensy unplugged?)"
command -v teensy_loader_cli
echo
echo "Done. Log out and back in once (dialout group). Then: tools/flash_teensy.sh --help"
