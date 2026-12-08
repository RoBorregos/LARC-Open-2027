"""larc_webui.flash: Intel HEX validation and the background flash job (fake flash command, no hardware)."""
import sys
import textwrap

import pytest

from larc_webui.flash import FlashJob, HexError, check_hex


def rec(rtype, addr, data=b""):
    body = bytes([len(data), (addr >> 8) & 0xFF, addr & 0xFF, rtype]) + data
    return ":" + (body + bytes([(-sum(body)) & 0xFF])).hex().upper()


def teensy41_hex(n=64, base=0x6000):
    """A small but valid Teensy 4.1 image: extended linear address 0x6000xxxx, data, start, EOF."""
    lines = [rec(0x04, 0, base.to_bytes(2, "big"))]
    lines += [rec(0x00, off, bytes(range(off & 0xFF, (off & 0xFF) + 16))) for off in range(0, n, 16)]
    lines += [rec(0x05, 0, (0x60001000).to_bytes(4, "big")), rec(0x01, 0)]
    return ("\n".join(lines) + "\n").encode()


FAKE = textwrap.dedent('''
    import os, sys, time
    print("args", " ".join(sys.argv[1:]), flush=True)
    for i, s in enumerate(["preflight", "image", "safe", "bootloader", "flash", "enumerate", "reconnect"], 1):
        print(f"::step {i}/7 {s}", flush=True)
        if os.environ.get("FAKE_FAIL") == s:
            print(f"::fail {s} broke", flush=True)
            sys.exit(3)
        time.sleep(0.01)
    print("::done flashed. The e-stop is still ON", flush=True)
''')


@pytest.fixture
def job(tmp_path, monkeypatch):
    fake = tmp_path / "fake_flash.py"
    fake.write_text(FAKE)
    monkeypatch.setenv("LARC_FLASH_CMD", f'"{sys.executable}" "{fake}"')
    return FlashJob("mock", workdir=tmp_path / "fw")


def test_check_hex_accepts_teensy41_image():
    info = check_hex(teensy41_hex(64))
    assert info == {"bytes": 64, "start": "0x60000000", "end": "0x60000040"}


@pytest.mark.parametrize("data, why", [
    (b"\x89PNG\r\n\x1a\n", "binary"),
    (b"hello\n", "not an Intel HEX record"),
    (teensy41_hex().replace(b":00000001FF\n", b""), "no end record"),
    (teensy41_hex().replace(b":10000000", b":10000001", 1), "checksum"),
    ((rec(0x00, 0x1000, b"\x00" * 16) + "\n" + rec(0x01, 0) + "\n").encode(), "outside Teensy 4.1 flash"),
    ((rec(0x01, 0) + "\n").encode(), "no data records"),
    (teensy41_hex() + (rec(0x00, 0, b"\x00") + "\n").encode(), "after the end record"),
])
def test_check_hex_rejects(data, why):
    with pytest.raises(HexError, match=why):
        check_hex(data)


def test_unavailable_without_robot_backend(monkeypatch):
    monkeypatch.delenv("LARC_FLASH_CMD", raising=False)
    j = FlashJob("mock")
    ok, why = j.available()
    assert not ok and "mock" in why
    assert j.start("build") == (False, why)


def test_flash_hex_job(job):
    assert job.start("hex") == (False, "upload a .hex first")
    info = job.save_hex("../../evil name.hex", teensy41_hex())
    assert info["name"] == "evilname.hex" and (job.dir / "upload.hex").exists()
    ok, _ = job.start("hex")
    assert ok
    assert job.start("build")[0] is False                 # one flash at a time
    assert job.wait(20)
    s = job.snapshot()
    assert s["result"] == "ok" and s["rc"] == 0 and s["step"] == 7 and s["steps"] == 7
    assert "e-stop is still ON" in s["message"]
    assert any(line.startswith("args --yes --hex") and line.endswith("upload.hex") for line in s["log"])
    tail = job.snapshot(since=s["next"] - 1)
    assert tail["log"] == [s["log"][-1]] and "path" not in (s["hex"] or {})


def test_flash_failure_reported(job, monkeypatch):
    monkeypatch.setenv("FAKE_FAIL", "flash")
    assert job.start("build")[0]
    assert job.wait(20)
    s = job.snapshot()
    assert s["result"] == "fail" and s["rc"] == 3 and s["message"] == "flash broke" and s["phase"] == "failed"
    assert any("--build" in line for line in s["log"])
