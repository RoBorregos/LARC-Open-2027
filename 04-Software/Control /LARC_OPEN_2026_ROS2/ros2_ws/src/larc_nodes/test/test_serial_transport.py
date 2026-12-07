"""SerialTransport.read: spurious empty reads (cdc_acm zero-length packets) are not disconnects."""
import pytest

pytest.importorskip("rclpy")
pytest.importorskip("larc_interfaces")

from larc_nodes.teensy_bridge import SerialTransport  # noqa: E402

EMPTY = "device reports readiness to read but returned no data (device disconnected or multiple access on port?)"


class FakeSerial:
    """Plays a script: bytes are returned, exceptions are raised."""

    def __init__(self, port, baud, **_):
        self.script = []

    @property
    def in_waiting(self):
        return 0

    def read(self, n):
        item = self.script.pop(0)
        if isinstance(item, Exception):
            raise item
        return item


def make(tmp_path, script):
    port = tmp_path / "teensy"
    port.write_text("")                        # the device node exists
    tr = SerialTransport(str(port), 921600, serial_cls=FakeSerial)
    tr.s.script = list(script)
    return tr, port


def test_isolated_empty_reads_are_ignored(tmp_path):
    tr, _ = make(tmp_path, [b"\x01", OSError(EMPTY), OSError(EMPTY), b"\x02"])
    assert [tr.read() for _ in range(4)] == [b"\x01", b"", b"", b"\x02"]
    assert tr.empty == 0                       # data resets the run


def test_unbroken_run_is_a_disconnect(tmp_path):
    tr, _ = make(tmp_path, [OSError(EMPTY)] * (SerialTransport.EMPTY_LIMIT + 1))
    for _ in range(SerialTransport.EMPTY_LIMIT):
        assert tr.read() == b""
    with pytest.raises(OSError):
        tr.read()


def test_vanished_device_is_a_disconnect(tmp_path):
    tr, port = make(tmp_path, [OSError(EMPTY)])
    port.unlink()
    with pytest.raises(OSError):
        tr.read()


def test_other_errors_still_raise(tmp_path):
    tr, _ = make(tmp_path, [OSError("read failed: [Errno 5] Input/output error")])
    with pytest.raises(OSError):
        tr.read()
