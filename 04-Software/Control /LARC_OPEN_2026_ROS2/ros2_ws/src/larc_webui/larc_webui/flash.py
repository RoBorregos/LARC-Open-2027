"""Teensy firmware flashing from the WebUI.

Runs larc_bringup's scripts/flash_teensy.sh (the same script as the command line, docs/FLASHING.md)
as a background job and keeps its log. The script e-stops the robot, releases teensy_bridge's serial
port, soft-reboots the Teensy into its bootloader, flashes with teensy_loader_cli and hands the port
back. Progress comes from its "::step i/n", "::done" and "::fail" lines.

Environment:
  LARC_FLASH_SCRIPT   path of flash_teensy.sh (default: share/larc_bringup/scripts, else the source tree)
  LARC_FLASH_CMD      full command prefix instead of "bash <script>" (tests, dry runs); enables flashing
                      on any backend
"""
from __future__ import annotations

import collections
import hashlib
import os
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile
import threading
import time

MAX_HEX_BYTES = 16 * 1024 * 1024
# Teensy 4.x program flash (FlexSPI): 0x60000000, 8 MB on the 4.1
FLASH_BASE, FLASH_SIZE = 0x60000000, 8 * 1024 * 1024
MAX_LOG = 4000


class HexError(ValueError):
    pass


def check_hex(data: bytes) -> dict:
    """Validate an Intel HEX image for a Teensy 4.1: syntax, checksums, end record, flash address range."""
    if len(data) > MAX_HEX_BYTES:
        raise HexError(f"file too large ({len(data)} bytes)")
    try:
        text = data.decode("ascii")
    except UnicodeDecodeError as e:
        raise HexError("not an Intel HEX file (binary data)") from e
    base, nbytes, lo, hi, eof = 0, 0, None, None, False
    for n, line in enumerate(text.splitlines(), 1):
        line = line.strip()
        if not line:
            continue
        if eof:
            raise HexError(f"line {n}: data after the end record")
        if line[0] != ":" or len(line) < 11 or len(line) % 2 == 0:
            raise HexError(f"line {n}: not an Intel HEX record")
        try:
            rec = bytes.fromhex(line[1:])
        except ValueError as e:
            raise HexError(f"line {n}: bad hex digits") from e
        count, addr, rtype = rec[0], (rec[1] << 8) | rec[2], rec[3]
        if len(rec) != count + 5:
            raise HexError(f"line {n}: length mismatch")
        if sum(rec) & 0xFF:
            raise HexError(f"line {n}: checksum error")
        payload = rec[4:-1]
        if rtype == 0x00:
            a = base + addr
            if not (FLASH_BASE <= a and a + count <= FLASH_BASE + FLASH_SIZE):
                raise HexError(f"line {n}: address 0x{a:08X} outside Teensy 4.1 flash (wrong board?)")
            lo = a if lo is None else min(lo, a)
            hi = a + count if hi is None else max(hi, a + count)
            nbytes += count
        elif rtype == 0x01:
            eof = True
        elif rtype == 0x02:
            base = int.from_bytes(payload, "big") << 4
        elif rtype == 0x04:
            base = int.from_bytes(payload, "big") << 16
        elif rtype in (0x03, 0x05):
            pass                                   # start address records
        else:
            raise HexError(f"line {n}: unknown record type {rtype}")
    if not eof:
        raise HexError("no end record (truncated file?)")
    if not nbytes:
        raise HexError("no data records")
    return {"bytes": nbytes, "start": f"0x{lo:08X}", "end": f"0x{hi:08X}"}


def find_script() -> Path | None:
    env = os.environ.get("LARC_FLASH_SCRIPT")
    if env:
        return Path(env)
    try:
        from ament_index_python.packages import get_package_share_directory
        p = Path(get_package_share_directory("larc_bringup")) / "scripts" / "flash_teensy.sh"
        if p.exists():
            return p
    except Exception:  # noqa: BLE001  (no ROS, or larc_bringup not installed)
        pass
    p = Path(__file__).resolve().parents[2] / "larc_bringup" / "scripts" / "flash_teensy.sh"
    return p if p.exists() else None


class FlashJob:
    def __init__(self, backend_mode: str, workdir: Path | None = None):
        self.mode = backend_mode
        self.script = find_script()
        cmd = os.environ.get("LARC_FLASH_CMD")
        self.prefix = shlex.split(cmd) if cmd else (["bash", str(self.script)] if self.script else None)
        self.override = bool(cmd)
        self.dir = workdir or Path(tempfile.gettempdir()) / "larc_firmware"
        self.lock = threading.Lock()
        self.log = collections.deque(maxlen=MAX_LOG)
        self.n = 0                                   # index of the next log line
        self.running = False
        self.step = self.steps = 0
        self.phase, self.result, self.message, self.rc = "", None, "", None
        self.source, self.t_start, self.t_end = None, None, None
        self.hex = None
        self.proc = None

    # ---------------------------------------------------------------- availability
    def available(self) -> tuple[bool, str]:
        if self.override:
            return True, "LARC_FLASH_CMD"
        if self.mode != "robot":
            return False, f"{self.mode} backend: no Teensy here (use the WebUI of robot.launch.py on the Jetson)"
        if not sys.platform.startswith("linux"):
            return False, "flashing runs on the Jetson (Linux)"
        if self.prefix is None:
            return False, "flash_teensy.sh not found (rebuild larc_bringup or set LARC_FLASH_SCRIPT)"
        return True, str(self.script)

    # ---------------------------------------------------------------- .hex upload
    def save_hex(self, name: str, data: bytes) -> dict:
        info = check_hex(data)
        self.dir.mkdir(parents=True, exist_ok=True)
        path = self.dir / "upload.hex"
        tmp = path.with_suffix(".tmp")
        tmp.write_bytes(data)
        tmp.replace(path)
        safe = "".join(c for c in Path(name or "firmware.hex").name if c.isalnum() or c in "._-")[:80]
        with self.lock:
            self.hex = {"name": safe or "firmware.hex", "path": str(path), "size": len(data),
                        "sha256": hashlib.sha256(data).hexdigest()[:16], "t": time.time(), **info}
            return dict(self.hex)

    # ---------------------------------------------------------------- run
    def start(self, source: str) -> tuple[bool, str]:
        ok, why = self.available()
        if not ok:
            return False, why
        with self.lock:
            if self.running:
                return False, "a flash is already running"
            if source == "hex":
                if not self.hex or not Path(self.hex["path"]).exists():
                    return False, "upload a .hex first"
                args = ["--yes", "--hex", self.hex["path"]]
            elif source == "build":
                args = ["--yes", "--build"]
            else:
                return False, f"source must be hex or build, got {source!r}"
            self.log.clear()
            self.running, self.step, self.steps = True, 0, 0
            self.phase, self.result, self.message, self.rc = "starting", None, "", None
            self.source, self.t_start, self.t_end = source, time.time(), None
            self._add(f"$ {' '.join(shlex.quote(a) for a in self.prefix + args)}")
        try:
            self.proc = subprocess.Popen(self.prefix + args, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                         stderr=subprocess.STDOUT, text=True, bufsize=1, errors="replace",
                                         env=dict(os.environ, PYTHONUNBUFFERED="1"))
        except OSError as e:
            with self.lock:
                self._finish(None, f"cannot start the flash script: {e}")
            return False, self.message
        threading.Thread(target=self._pump, args=(self.proc,), daemon=True).start()
        return True, "flashing started"

    def _add(self, line):
        self.log.append((self.n, line))
        self.n += 1

    def _finish(self, rc, msg=None):
        self.rc = rc
        if self.result is None:
            self.result = "ok" if rc == 0 else "fail"
            self.message = msg or ("done" if rc == 0 else f"flash script exited with {rc}")
        self.running, self.t_end = False, time.time()
        self.phase = "done" if self.result == "ok" else "failed"

    def _pump(self, proc):
        for raw in proc.stdout:
            line = raw.rstrip("\n")
            with self.lock:
                self._add(line)
                if line.startswith("::step "):
                    try:
                        frac, _, text = line[7:].partition(" ")
                        i, n = frac.split("/")
                        self.step, self.steps, self.phase = int(i), int(n), text
                    except ValueError:
                        pass
                elif line.startswith("::done"):
                    self.result, self.message = "ok", line[6:].strip()
                elif line.startswith("::fail"):
                    self.result, self.message = "fail", line[6:].strip()
        rc = proc.wait()
        with self.lock:
            if rc != 0 and self.result == "ok":
                self.result = None                     # never report success on a non-zero exit
            self._finish(rc)

    def wait(self, timeout=None):
        t0 = time.monotonic()
        while self.running and (timeout is None or time.monotonic() - t0 < timeout):
            time.sleep(0.05)
        return not self.running

    def snapshot(self, since: int = 0) -> dict:
        ok, why = self.available()
        with self.lock:
            lines = [t for i, t in self.log if i >= since]
            hexinfo = {k: v for k, v in self.hex.items() if k != "path"} if self.hex else None
            return {"available": ok, "reason": why, "running": self.running, "step": self.step,
                    "steps": self.steps, "phase": self.phase, "result": self.result, "message": self.message,
                    "rc": self.rc, "source": self.source, "t_start": self.t_start, "t_end": self.t_end,
                    "hex": hexinfo, "log": lines, "next": self.n}
