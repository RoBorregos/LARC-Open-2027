"""scripts/flash_teensy.sh against fake ros2 / stty / lsusb / teensy_loader_cli / pio / fuser (Linux only).

The fakes model the USB side: "stty 134" removes the serial device and brings up the HalfKay
bootloader; teensy_loader_cli programs it and brings the serial device back.
"""
import os
import pathlib
import shutil
import stat
import subprocess
import sys

import pytest

pytestmark = pytest.mark.skipif(not sys.platform.startswith("linux") or shutil.which("flock") is None,
                                reason="the flash script runs on the Jetson (Linux)")

SCRIPT = pathlib.Path(__file__).resolve().parents[1] / "scripts" / "flash_teensy.sh"
HEX = ":020000040000FA\n:10000000000102030405060708090A0B0C0D0E0F78\n:00000001FF\n"

FAKES = {
    "ros2": r"""#!/bin/bash
echo "ros2 $*" >> "$FAKE/calls"
case "$1 $2" in
  "service list") [[ -f "$FAKE/no_bridge" ]] || echo /teensy/release; echo /mission/command ;;
  "service call") echo "response: success=True, message='ok'" ;;
  "topic echo") printf "link_up: true\nfirmware: '1.0'\n---\n" ;;
esac
""",
    "stty": r"""#!/bin/bash
echo "stty $*" >> "$FAKE/calls"
if [[ "$*" == *" 134"* ]]; then rm -f "$FAKE/port"; touch "$FAKE/halfkay"; fi
""",
    "lsusb": r"""#!/bin/bash
[[ -f "$FAKE/halfkay" ]]
""",
    "teensy_loader_cli": r"""#!/bin/bash
echo "teensy_loader_cli $*" >> "$FAKE/calls"
[[ -f "$FAKE/tlc_fail" ]] && { echo "error writing to Teensy"; exit 1; }
echo "Programming.........."; echo "Booting"
rm -f "$FAKE/halfkay"; touch "$FAKE/port"
""",
    "pio": r"""#!/bin/bash
echo "pio $*" >> "$FAKE/calls"
d="$3"; mkdir -p "$d/.pio/build/$5"; cp "$FAKE/good.hex" "$d/.pio/build/$5/firmware.hex"
""",
    "fuser": r"""#!/bin/bash
[[ -f "$FAKE/busy" ]] && { echo " 4242"; exit 0; }
exit 1
""",
}


@pytest.fixture
def fake(tmp_path):
    b = tmp_path / "bin"
    b.mkdir()
    for name, body in FAKES.items():
        f = b / name
        f.write_text(body)
        f.chmod(f.stat().st_mode | stat.S_IEXEC)
    (tmp_path / "good.hex").write_text(HEX)
    (tmp_path / "port").touch()
    (tmp_path / "calls").touch()
    env = dict(os.environ, PATH=f"{b}:{os.environ['PATH']}", FAKE=str(tmp_path), HOME=str(tmp_path),
               TMPDIR=str(tmp_path))
    env.pop("ROS_DISTRO", None)

    def run(*args):
        p = subprocess.run(["bash", str(SCRIPT), "--port", str(tmp_path / "port"), "--yes", *args],
                           env=env, capture_output=True, text=True, timeout=120, stdin=subprocess.DEVNULL)
        calls = (tmp_path / "calls").read_text().splitlines()
        return p, calls
    return tmp_path, run


def idx(calls, needle):
    return next(i for i, c in enumerate(calls) if needle in c)


def test_flash_hex_full_sequence(fake):
    d, run = fake
    p, calls = run("--hex", str(d / "good.hex"))
    assert p.returncode == 0, p.stdout + p.stderr
    assert "::done" in p.stdout and "::step 7/7" in p.stdout
    order = [idx(calls, "{command: stop}"), idx(calls, "{command: estop}"),
             idx(calls, "/teensy/release std_srvs/srv/SetBool {data: true}"), idx(calls, "stty -F"),
             idx(calls, "teensy_loader_cli"), idx(calls, "/teensy/release std_srvs/srv/SetBool {data: false}")]
    assert order == sorted(order), calls
    tlc = calls[idx(calls, "teensy_loader_cli")]
    assert "--mcu=TEENSY41" in tlc and " -w" in tlc and " -v" in tlc and tlc.endswith("good.hex")
    assert " 134" in calls[idx(calls, "stty")]
    assert "link up, firmware 1.0" in p.stdout
    assert sum("{data: false}" in c for c in calls) == 1        # reacquired once, not again by the trap


def test_build_then_flash(fake):
    d, run = fake
    fw = d / "fw"
    fw.mkdir()
    (fw / "platformio.ini").write_text("[env:teensy41]\n")
    p, calls = run("--build", "--fw-dir", str(fw))
    assert p.returncode == 0, p.stdout + p.stderr
    assert idx(calls, "pio run") < idx(calls, "teensy_loader_cli")
    assert calls[idx(calls, "teensy_loader_cli")].endswith(".pio/build/teensy41/firmware.hex")


def test_flash_failure_gives_port_back(fake):
    d, run = fake
    (d / "tlc_fail").touch()
    p, calls = run("--hex", str(d / "good.hex"))
    assert p.returncode != 0 and "::fail teensy_loader_cli failed" in p.stdout
    assert calls[-1].endswith("{data: false}"), "bridge must get the port back after a failed flash"


def test_bad_hex_rejected_before_touching_the_robot(fake):
    d, run = fake
    bad = d / "bad.hex"
    bad.write_text(":10000000000102030405060708090A0B0C0D0E0F78\n")     # no end record
    p, calls = run("--hex", str(bad))
    assert p.returncode != 0 and "no Intel HEX end record" in p.stdout
    assert not any("service call" in c for c in calls)
    assert not any("teensy_loader_cli" in c for c in calls)


def test_busy_port_aborts(fake):
    d, run = fake
    (d / "busy").touch()
    p, calls = run("--hex", str(d / "good.hex"))
    assert p.returncode != 0 and "serial port busy" in p.stdout
    assert not any("teensy_loader_cli" in c for c in calls)
    assert calls[-1].endswith("{data: false}")


def test_without_bridge(fake):
    d, run = fake
    (d / "no_bridge").touch()
    p, calls = run("--hex", str(d / "good.hex"))
    assert p.returncode == 0, p.stdout + p.stderr
    assert "flashing without it" in p.stdout
    assert not any("service call" in c for c in calls)
    assert any("teensy_loader_cli" in c for c in calls)


def test_second_flash_is_locked_out(fake):
    d, run = fake
    import fcntl
    lock = open(d / "larc_flash.lock", "w")
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)      # a flash in progress (same flock(2) as the script)
    try:
        p, _ = run("--hex", str(d / "good.hex"))
        assert p.returncode != 0 and "another flash is running" in p.stdout
    finally:
        lock.close()
