"""Jetson <-> Teensy 4.1 bridge (USB CDC, protocol v3 from larc_core.protocol; v2 still accepted by the
firmware for the old Orin vision node).

Downlink   /cmd_vel -> CMD_DRIVE at cmd_rate (the firmware does the X-drive kinematics + wheel PID);
           /actuators/cmd -> CMD_ACT (on change + 5 Hz refresh); /estop -> ESTOP; HEARTBEAT 10 Hz.
           A /cmd_vel older than cmd_timeout_s is sent as zero. The firmware itself safe-stops when
           frames stop for 500 ms (USB unplugged, Jetson crash).
Uplink     TELEM_FAST 100 Hz -> /wheel/odom (encoder ticks through larc_core.kinematics) + /imu/bno085;
           TELEM_SENSORS 50 Hz -> /tof/ranges, /ir/state; HEALTH 5 Hz -> /robot/health
Service    /teensy/test (TeensyTest): motor / servo / elevator / ToF / BNO / encoder / gains tests,
           waits for the firmware ACK.
           /teensy/release (std_srvs/SetBool): true = stop driving, close the serial port and keep it
           closed (firmware flashing, tools/flash_teensy.sh); false = reopen it.
On (re)open the latched e-stop is re-sent, so a Teensy that rebooted (reflash, brownout) cannot
come back un-stopped while the operator e-stop is on.

port: "/dev/teensy" (udev symlink by serial number, see docs/FLASHING.md), a /dev/ttyACM* path, or
"emu://" to run larc_core.teensy_emulator in-process (CI, WebUI dev). If the configured device does
not exist, a single /dev/serial/by-id/*Teensyduino* device is used instead (with a warning).
"""
from __future__ import annotations

import glob
import json
import math
import os
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool
from std_srvs.srv import SetBool

from larc_core import kinematics as K
from larc_core import protocol as P
from larc_interfaces.msg import ActuatorCommand, IRState, RobotHealth, ToFRanges
from larc_interfaces.srv import TeensyTest

from .conv import tof_to_msg, yaw_to_quat

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class SerialTransport:
    # The Jetson's cdc_acm wakes select() for zero-length USB packets, and pyserial reports each wake as
    # "device reports readiness to read but returned no data" (seen ~5 times a second with the Teensy).
    # Taken as a disconnect, that dropped and reopened the port constantly and lost frames. A real
    # unplug gives an unbroken run of them (the tty hung up) or removes the device node.
    EMPTY_LIMIT = 50

    def __init__(self, port, baud, serial_cls=None):
        if serial_cls is None:
            import serial      # pyserial
            serial_cls = serial.Serial
        self.port = port
        self.s = serial_cls(port, baud, timeout=0.005, write_timeout=0.05)
        self.empty = 0

    def write(self, b):
        self.s.write(b)

    def read(self):
        try:
            n = self.s.in_waiting
            data = self.s.read(n if n else 1)
        except Exception as e:  # noqa: BLE001 - serial.SerialException, without importing pyserial here
            if "returned no data" not in str(e) or not os.path.exists(self.port):
                raise
            self.empty += 1
            if self.empty > self.EMPTY_LIMIT:
                raise
            time.sleep(0.001)
            return b""
        if data:
            self.empty = 0
        return data

    def close(self):
        self.s.close()


class EmuTransport:
    """Runs the firmware model in real time on its own thread."""

    def __init__(self):
        from larc_core.teensy_emulator import TeensyEmulator
        self.emu = TeensyEmulator()
        self.lock = threading.Lock()
        self.buf = bytearray()
        self.alive = True
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        last = time.monotonic()
        while self.alive:
            time.sleep(0.002)
            now = time.monotonic()
            with self.lock:
                self.emu.tick(now - last)
                self.buf += self.emu.read()
            last = now

    def write(self, b):
        with self.lock:
            self.emu.write(b)

    def read(self):
        time.sleep(0.002)
        with self.lock:
            b = bytes(self.buf)
            self.buf.clear()
        return b

    def close(self):
        self.alive = False


class TeensyBridge(Node):
    def __init__(self):
        super().__init__("teensy_bridge")
        p = self.declare_parameters("", [
            ("port", "/dev/teensy"), ("baud", 921600), ("cmd_rate", 50.0), ("cmd_timeout_s", 0.3),
            ("heartbeat_hz", 10.0), ("heading_hold", False), ("odom_frame", "odom"), ("base_frame", "base_link"),
            ("wheel_diameter", 0.109), ("rot_radius", 0.2121), ("ppr", [475.0, 482.0, 495.0, 475.0]),
            ("odom_scale", [1.0, 1.0, 1.0]), ("encoder_sign", [1, 1, 1, 1]), ("link_timeout_s", 0.5),
            ("reconnect_s", 1.0)])
        g = {x.name: x.value for x in p}
        self.g = g
        self.kcfg = K.OmniConfig(wheel_diameter=g["wheel_diameter"], rot_radius=g["rot_radius"],
                                 ppr=tuple(g["ppr"]), scale_x=g["odom_scale"][0], scale_y=g["odom_scale"][1],
                                 scale_w=g["odom_scale"][2], sign=tuple(int(s) for s in g["encoder_sign"]))
        self.odo = K.WheelOdometry(self.kcfg)
        self.pose = np.zeros(3)
        self.seq = P.Sequencer()
        self.parser = P.FrameParser()
        self.tx_lock = threading.Lock()
        self.tr = None
        self.released = False            # port handed over (firmware flashing)
        self.cmd, self.cmd_t = Twist(), -1e9
        self.act_payload, self.act_t = None, 0.0
        self.estop = False
        self.last_rx = -1e9
        self.last_fast_ms = None
        self.fast = None
        self.sensors = None
        self.health = None
        self.acks = {}
        self.ack_cv = threading.Condition()
        self.logs = []
        self.pub_odom = self.create_publisher(Odometry, "/wheel/odom", 20)
        self.pub_bno = self.create_publisher(Imu, "/imu/bno085", 20)
        self.pub_tof = self.create_publisher(ToFRanges, "/tof/ranges", 20)
        self.pub_ir = self.create_publisher(IRState, "/ir/state", 10)
        self.pub_health = self.create_publisher(RobotHealth, "/robot/health", 10)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.create_subscription(ActuatorCommand, "/actuators/cmd", self.on_act, 10)
        self.create_subscription(Bool, "/estop", self.on_estop, LATCHED)
        self.create_service(TeensyTest, "/teensy/test", self.on_test)
        self.create_service(SetBool, "/teensy/release", self.on_release)
        self.create_timer(1.0 / g["cmd_rate"], self.send_drive)
        self.create_timer(1.0 / g["heartbeat_hz"], self.send_heartbeat)
        self.create_timer(0.2, self.publish_health)
        self.alive = True
        self.rx_thread = threading.Thread(target=self.rx_loop, daemon=True)
        self.rx_thread.start()

    # ------------------------------------------------------------------ transport
    def _port(self):
        port = self.g["port"]
        if port.startswith("emu") or os.path.exists(port):
            return port
        found = sorted(glob.glob("/dev/serial/by-id/*Teensyduino*"))
        if len(found) == 1:
            self.get_logger().warn(f"{port} not found, using {found[0]} (install the udev rule, "
                                   "docs/FLASHING.md)", throttle_duration_sec=30.0)
            return found[0]
        return port

    def _open(self):
        port = self._port()
        try:
            self.tr = EmuTransport() if port.startswith("emu") else SerialTransport(port, self.g["baud"])
            self.get_logger().info(f"teensy link open on {port}")
        except Exception as e:          # noqa: BLE001
            self.tr = None
            self.get_logger().warn(f"cannot open {port}: {e}", throttle_duration_sec=5.0)
            return
        if self.estop:                  # the Teensy may have rebooted: re-latch the operator e-stop
            self.send(P.ESTOP, bytes([1]))

    def on_release(self, req, res):
        if req.data:
            if self.tr is not None:
                self.send(P.CMD_DRIVE, P.drive(0, 0, 0))
            self.released = True
            self._drop()
            res.success, res.message = True, "serial port released (send false to reopen)"
            self.get_logger().warn("serial port released for flashing")
        else:
            self.released = False
            res.success, res.message = True, "reopening serial port"
            self.get_logger().info("serial port reacquire requested")
        return res

    def send(self, mtype, payload=b""):
        if self.tr is None:
            return None
        seq = self.seq.next()
        try:
            with self.tx_lock:
                if self.tr is None:     # released / dropped meanwhile
                    return None
                self.tr.write(P.v3_frame(seq, mtype, payload))
        except Exception as e:          # noqa: BLE001
            self.get_logger().error(f"serial write failed: {e}")
            self._drop()
        return seq

    def _drop(self):
        with self.tx_lock:
            try:
                if self.tr:
                    self.tr.close()
            except Exception:           # noqa: BLE001
                pass
            self.tr = None

    def rx_loop(self):
        while self.alive and rclpy.ok():
            if self.released:
                if self.tr is not None:
                    self._drop()
                time.sleep(0.1)
                continue
            if self.tr is None:
                self._open()
                if self.tr is None:
                    time.sleep(self.g["reconnect_s"])
                    continue
            tr = self.tr
            if tr is None:
                continue
            try:
                data = tr.read()
            except Exception as e:      # noqa: BLE001
                if not self.released:
                    self.get_logger().error(f"serial read failed: {e}")
                self._drop()
                continue
            for f in self.parser.feed(data):
                self.last_rx = time.monotonic()
                try:
                    self.on_frame(f)
                except Exception as e:  # noqa: BLE001
                    self.get_logger().error(f"bad frame handling: {e}")

    # ------------------------------------------------------------------ uplink
    def on_frame(self, f):
        d = P.decode(f)
        if isinstance(d, P.TelemFast):
            self.on_fast(d)
        elif isinstance(d, P.TelemSensors):
            self.on_sensors(d)
        elif isinstance(d, P.Health):
            self.health = d
        elif f.mtype == P.ACK and d:
            with self.ack_cv:
                self.acks[d["ack_seq"]] = d["result"]
                self.ack_cv.notify_all()
        elif f.mtype == P.LOG and d:
            self.logs = (self.logs + [d["log"]])[-50:]
            self.get_logger().info(f"[teensy] {d['log']}")

    def on_fast(self, d: P.TelemFast):
        stamp = self.get_clock().now().to_msg()
        dt = 0.01 if self.last_fast_ms is None else max((d.ms - self.last_fast_ms) / 1000.0, 1e-3)
        self.last_fast_ms = d.ms
        self.fast = d
        dx, dy, dth = self.odo.update(d.ticks)
        c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
        self.pose += [c * dx - s * dy, s * dx + c * dy, dth]
        o = Odometry()
        o.header.stamp, o.header.frame_id = stamp, self.g["odom_frame"]
        o.child_frame_id = self.g["base_frame"]
        o.pose.pose.position.x, o.pose.pose.position.y = float(self.pose[0]), float(self.pose[1])
        o.pose.pose.orientation = yaw_to_quat(float(self.pose[2]))
        o.twist.twist.linear.x, o.twist.twist.linear.y = dx / dt, dy / dt
        o.twist.twist.angular.z = dth / dt
        self.pub_odom.publish(o)
        imu = Imu()
        imu.header.stamp, imu.header.frame_id = stamp, "bno085_link"
        imu.orientation = yaw_to_quat(math.radians(d.bno_yaw_deg))
        # floats only: Humble's generated setters reject ints in float64[9] (Jazzy accepts them)
        imu.orientation_covariance = [1e6, 0.0, 0.0, 0.0, 1e6, 0.0, 0.0, 0.0, math.radians(0.5) ** 2]
        imu.angular_velocity_covariance[0] = -1.0
        imu.linear_acceleration_covariance[0] = -1.0
        self.pub_bno.publish(imu)

    def on_sensors(self, s: P.TelemSensors):
        stamp = self.get_clock().now().to_msg()
        self.sensors = s
        t = tof_to_msg(ToFRanges(), s.tof_m, [s.tof_status[P.TOF_ORDER.index(n)] for n in
                                              ("front_left", "front_right", "rear_left", "rear_right")])
        t.header.stamp, t.header.frame_id = stamp, "base_link"
        self.pub_tof.publish(t)
        ir = IRState()
        ir.header.stamp = stamp
        ir.front_left, ir.front_right = s.ir["front_left"], s.ir["front_right"]
        ir.rear_left, ir.rear_right = s.ir["rear_left"], s.ir["rear_right"]
        self.pub_ir.publish(ir)

    def publish_health(self):
        m = RobotHealth()
        m.header.stamp = self.get_clock().now().to_msg()
        fresh = time.monotonic() - self.last_rx < self.g["link_timeout_s"]
        h = self.health
        m.link_up = bool(fresh and h is not None and h.link_up)
        m.estop = bool(h.estop) if h else self.estop
        if h:
            m.teensy_uptime_ms, m.reset_cause, m.bno_state = h.uptime_ms, h.reset_cause, h.bno_state
            m.bno_resets, m.brownouts, m.tof_ok_mask, m.pca_ok = h.bno_resets, h.brownouts, h.tof_ok_mask, h.pca_ok
            m.loop_us_max, m.rx_bad_crc, m.firmware = h.loop_us_max, h.rx_bad_crc, h.fw
        else:
            m.reset_cause, m.bno_state, m.firmware = "unknown", "absent", ""
        s = self.sensors
        if s:
            m.battery_v, m.elevator, m.limit_top, m.limit_bottom = s.battery_v, s.elevator, s.limit_top, s.limit_bottom
        else:
            m.elevator = "unknown"
        if self.fast:
            m.wheel_rpm = [float(v) for v in self.fast.rpm]
            m.wheel_ticks = [int(v) for v in self.fast.ticks]
            m.bno_yaw_deg = float(self.fast.bno_yaw_deg)
        self.pub_health.publish(m)

    # ------------------------------------------------------------------ downlink
    def on_cmd(self, m: Twist):
        self.cmd, self.cmd_t = m, time.monotonic()

    def send_drive(self):
        if time.monotonic() - self.cmd_t > self.g["cmd_timeout_s"]:
            vx = vy = wz = 0.0
        else:
            vx, vy, wz = self.cmd.linear.x, self.cmd.linear.y, self.cmd.angular.z
        self.send(P.CMD_DRIVE, P.drive(vx, vy, wz, heading_hold=self.g["heading_hold"]))
        if self.act_payload is not None and time.monotonic() - self.act_t > 0.2:
            self.send(P.CMD_ACT, self.act_payload)
            self.act_t = time.monotonic()

    def on_act(self, m: ActuatorCommand):
        payload = P.act(m.elevator or None, m.intake_upper, m.intake_lower, m.separator or "neutral",
                        m.door_benefit1, m.door_benefit2)
        if payload != self.act_payload:
            self.act_payload = payload
            self.send(P.CMD_ACT, payload)
            self.act_t = time.monotonic()

    def on_estop(self, m: Bool):
        self.estop = bool(m.data)
        self.send(P.ESTOP, bytes([1 if self.estop else 0]))

    def send_heartbeat(self):
        status = P.ST_ORIN_READY | (P.ST_BEANS_RUNNING if self.act_payload else 0)
        self.send(P.HEARTBEAT, P.heartbeat(status, int(time.monotonic() * 1000)))

    def on_test(self, req, res):
        try:
            mtype, payload = P.build_command(req.test, list(req.args))
        except ValueError as e:
            res.ok, res.message = False, str(e)
            return res
        if mtype == P.ESTOP:
            self.estop = bool(payload[0])
        seq = self.send(mtype, payload)
        if seq is None:
            res.ok, res.message = False, "teensy not connected"
            return res
        if mtype not in (P.TEST, P.ESTOP):
            res.ok, res.message = True, "sent"
            return res
        names = {P.ACK_OK: "ok", P.ACK_BAD_ARGS: "bad args", P.ACK_BUSY: "busy", P.ACK_ESTOP: "e-stop engaged",
                 P.ACK_UNKNOWN: "unknown command"}
        with self.ack_cv:
            self.ack_cv.wait_for(lambda: seq in self.acks, timeout=0.5)
            r = self.acks.pop(seq, None)
        if r is None:
            res.ok, res.message = False, "no ACK from teensy (0.5 s)"
        else:
            res.ok, res.message = r == P.ACK_OK, names.get(r, str(r))
        res.result_json = json.dumps({"seq": seq, "result": r})
        return res

    def destroy_node(self):
        self.alive = False
        self.send(P.CMD_DRIVE, P.drive(0, 0, 0))
        self._drop()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    n = TeensyBridge()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
