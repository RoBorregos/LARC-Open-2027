"""ROS 2 backend: subscribes to the whole graph, calls the mission / teensy / localization services
and sets parameters on the running nodes. rclpy spins on its own thread; FastAPI handlers call
the blocking helpers below (services are awaited with a timeout, never on the spin thread)."""
from __future__ import annotations

import json
import math
import threading
import time

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Imu
from std_msgs.msg import Bool, String

from larc_core.localization import chassis_tilt_from_imu, yaw_rate_from_imu
from larc_interfaces.msg import (BenefitsView, FieldDetection, IRState, LocalizationStatus, MissionState,
                                 RobotHealth, SeparatorReading, ToFRanges)
from larc_interfaces.srv import InitControl, MissionCommand, TeensyTest

from .backend_base import Backend, RateMeter

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
LATEST = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
TOF = ("front_left", "front_right", "rear_left", "rear_right")
RUNNING = {"INIT", "TO_TREES", "PICK", "RETURN", "DEPOSIT"}


def _stamp(s):
    return s.sec + s.nanosec * 1e-9


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def _pvalue(v) -> ParameterValue:
    p = ParameterValue()
    if isinstance(v, bool):
        p.type, p.bool_value = ParameterType.PARAMETER_BOOL, v
    elif isinstance(v, int):
        p.type, p.integer_value = ParameterType.PARAMETER_INTEGER, v
    elif isinstance(v, float):
        p.type, p.double_value = ParameterType.PARAMETER_DOUBLE, v
    elif isinstance(v, list) and all(isinstance(x, (int, float)) for x in v):
        if all(isinstance(x, int) and not isinstance(x, bool) for x in v):
            p.type, p.integer_array_value = ParameterType.PARAMETER_INTEGER_ARRAY, list(v)
        else:
            p.type, p.double_array_value = ParameterType.PARAMETER_DOUBLE_ARRAY, [float(x) for x in v]
    else:
        p.type, p.string_value = ParameterType.PARAMETER_STRING, str(v)
    return p


class RosBackend(Backend):
    mode = "robot"

    def __init__(self, node: Node | None = None, mode="robot", cam_pitch_deg=0.0, cam_yaw_deg=180.0):
        self.mode = mode
        super().__init__()
        self.own_node = node is None
        if self.own_node and not rclpy.ok():
            rclpy.init()
        self.node = node or Node("webui")
        self.cam_pitch, self.cam_yaw = cam_pitch_deg, cam_yaw_deg     # ZED mount (rear: pitch 0, yaw 180)
        self.det_rate = RateMeter()
        self.last_health = None
        n = self.node
        n.create_subscription(PoseWithCovarianceStamped, "/localization/pose", self.on_pose, 10)
        n.create_subscription(LocalizationStatus, "/localization/status", self.on_loc, 10)
        n.create_subscription(MissionState, "/mission/state", self.on_mission, 10)
        n.create_subscription(String, "/mission/bean_map", self.on_bean_map, LATCHED)
        n.create_subscription(String, "/mission/round", self.on_round, LATCHED)
        n.create_subscription(PoseStamped, "/sim/ground_truth", self.on_truth, 10)
        n.create_subscription(String, "/sim/status", self.on_sim, 10)
        n.create_subscription(RobotHealth, "/robot/health", self.on_health, 10)
        n.create_subscription(ToFRanges, "/tof/ranges", self.on_tof, qos_profile_sensor_data)
        n.create_subscription(IRState, "/ir/state", self.on_ir, 10)
        n.create_subscription(Imu, "/imu/zed", self.on_imu, qos_profile_sensor_data)
        n.create_subscription(FieldDetection, "/vision/detections", self.on_det, 10)
        n.create_subscription(CompressedImage, "/vision/overlay/compressed", self.on_overlay, LATEST)
        n.create_subscription(SeparatorReading, "/vision/separator", self.on_sep, 10)
        n.create_subscription(BenefitsView, "/vision/benefits", self.on_ben, 10)
        n.create_subscription(Bool, "/estop", self.on_estop, LATCHED)
        self.pub_cmd = n.create_publisher(Twist, "/cmd_vel", 10)
        self.pub_teleop = n.create_publisher(Twist, "/teleop/cmd_vel", 10)
        self.pub_estop = n.create_publisher(Bool, "/estop", LATCHED)
        self.pub_round = n.create_publisher(String, "/mission/round", LATCHED)
        self.cli_mission = n.create_client(MissionCommand, "/mission/command")
        self.cli_test = n.create_client(TeensyTest, "/teensy/test")
        self.cli_init = n.create_client(InitControl, "/localization/init_control")
        self.cli_params = {}
        self.imu_samples = []
        self.exec = None
        self.th = None
        self.n_imu = 0

    # ------------------------------------------------------------------ lifecycle
    def start(self):
        self.exec = MultiThreadedExecutor(num_threads=2)
        self.exec.add_node(self.node)
        self.th = threading.Thread(target=self.exec.spin, daemon=True, name="webui-rclpy")
        self.th.start()
        return self

    def shutdown(self):
        try:
            self.pub_cmd.publish(Twist())
            if self.exec is not None:
                self.exec.shutdown(timeout_sec=1.0)
            if self.own_node:
                self.node.destroy_node()
                if rclpy.ok():
                    rclpy.shutdown()
        except Exception:  # noqa: BLE001
            pass

    def _now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------------ subscriptions
    def on_pose(self, m):
        p, c = m.pose.pose, m.pose.covariance
        loc = self._state["loc"]
        kind = "ekf" if loc.get("initialized") else ("estimate" if loc.get("estimate") else "init")
        self.push_pose(p.position.x, p.position.y, _yaw(p.orientation),
                       [math.sqrt(max(c[0], 0)), math.sqrt(max(c[7], 0)), math.sqrt(max(c[35], 0))], kind=kind)
        self.update("t", round(_stamp(m.header.stamp), 2))

    def on_loc(self, m):
        try:
            detail = json.loads(m.detail_json) if m.detail_json else {}
        except ValueError:
            detail = {}
        if m.state != "tracking" and not detail.get("estimate"):
            self.update("pose", None)      # reset / lost: no stale pose on the map
        self.update("loc", {"estimate": detail.get("estimate"), "state": m.state, "initialized": m.initialized, "ambiguous": m.ambiguous,
                            "fixes": m.fixes, "rejected": m.rejected, "tof_fixes": m.tof_fixes,
                            "edge_fixes": m.edge_fixes, "tilt_pitch_deg": round(m.tilt_pitch_deg, 3),
                            "tilt_roll_deg": round(m.tilt_roll_deg, 3), "gains": list(m.odom_gains),
                            "shots": m.shots})

    def on_mission(self, m):
        try:
            st = json.loads(m.status_json) if m.status_json else {}
        except ValueError:
            st = {}
        plan = st.pop("plan", None)
        control = st.pop("control", None)
        if control is not None:
            self.update("control", control)
        st.update({"state": m.state, "detail": m.detail, "elapsed": round(m.elapsed, 2),
                   "abort_reason": m.abort_reason or None, "score_estimate": m.score_estimate})
        self.update("mission", st)
        if plan is not None:
            self.update("plan", plan)

    def on_bean_map(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        if d.get("round"):
            self.update("round", d["round"])
        self.update("picks", d.get("picks", []))
        self.update("sorting_chain", d.get("sorting"))

    def on_round(self, m):
        try:
            self.update("round", json.loads(m.data))
        except ValueError:
            pass

    def on_truth(self, m):
        p = m.pose
        self.push_truth(p.position.x, p.position.y, _yaw(p.orientation))

    def on_sim(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        sc = d.get("score", {})
        self.update("sim", {"score": sc.get("points"), "tally": sc.get("tally"), "violations": d.get("violations"),
                            "picks_ok": sum(1 for p in d.get("picks", []) if p.get("outcome") == "ok"),
                            "start_sector": d.get("start_sector")})

    def on_health(self, m):
        self.last_health = time.monotonic()
        self.merge("link", {"up": m.link_up, "estop": m.estop, "firmware": m.firmware, "rx_bad_crc": m.rx_bad_crc,
                            "age_s": 0.0})
        self.update("health", {"uptime_ms": m.teensy_uptime_ms, "reset_cause": m.reset_cause,
                               "bno_state": m.bno_state, "bno_resets": m.bno_resets, "brownouts": m.brownouts,
                               "tof_ok_mask": m.tof_ok_mask, "pca_ok": m.pca_ok, "loop_us_max": m.loop_us_max,
                               "firmware": m.firmware})
        self.merge("sensors", {"battery_v": round(m.battery_v, 2), "elevator": m.elevator,
                               "limits": {"top": m.limit_top, "bottom": m.limit_bottom},
                               "bno_yaw_deg": round(m.bno_yaw_deg, 2)})
        self.update("wheels", {"rpm": [round(float(r), 1) for r in m.wheel_rpm], "ticks": [int(t) for t in m.wheel_ticks]})

    def on_tof(self, m):
        out = {}
        for n in TOF:
            v = float(getattr(m, n))
            out[n] = None if math.isnan(v) or v <= 0 else round(v, 4)
        self.update("sensors.tof", out)

    def on_ir(self, m):
        self.update("sensors.ir", {n: bool(getattr(m, n)) for n in TOF})

    def on_imu(self, m):
        q = (m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w)
        if not any(q):
            return
        pitch, roll = chassis_tilt_from_imu(q, self.cam_pitch, self.cam_yaw)
        if len(self.imu_samples) < 400:
            self.imu_samples.append((pitch, roll))
        self.n_imu += 1
        if self.n_imu % 10 == 0:          # 100 Hz in, 10 Hz to the dashboard
            av = m.angular_velocity
            wz = yaw_rate_from_imu((av.x, av.y, av.z), self.cam_pitch, self.cam_yaw)
            self.update("sensors.imu", {"pitch_deg": round(math.degrees(pitch), 3),
                                        "roll_deg": round(math.degrees(roll), 3),
                                        "rate_dps": round(math.degrees(wz), 3)})

    def on_det(self, m):
        self.det_rate.tick()
        lat = (self._now() - _stamp(m.header.stamp)) * 1000
        self.merge("vision", {"fps": round(self.det_rate.rate(), 1), "infer_ms": round(m.infer_ms, 1),
                              "total_ms": round(m.total_ms, 1), "latency_ms": round(lat, 1), "backend": m.backend})

    def on_overlay(self, m):
        self.set_jpeg(bytes(m.data))

    def on_sep(self, m):
        self.update("vision.separator", m.color or None)

    def on_ben(self, m):
        self.update("vision.benefits", {"visible": m.box_visible, "color": m.box_color, "offset": round(m.offset, 3)})

    def on_estop(self, m):
        self.update("link.estop", bool(m.data))

    def state(self, trails=True):
        s = super().state(trails)
        if self.last_health is not None:
            s["link"]["age_s"] = round(time.monotonic() - self.last_health, 2)
            if s["link"]["age_s"] > 1.0:
                s["link"]["up"] = False
        return s

    # ------------------------------------------------------------------ services
    def _call(self, cli, req, timeout=2.0):
        if not cli.wait_for_service(timeout_sec=min(timeout, 1.0)):
            return None
        fut = cli.call_async(req)
        ev = threading.Event()
        fut.add_done_callback(lambda _f: ev.set())
        if not ev.wait(timeout):
            return None
        return fut.result()

    def mission(self, command, round_json=""):
        if command == "estop":
            return self.estop(True)
        if command == "release":
            return self.estop(False)
        r = self._call(self.cli_mission, MissionCommand.Request(command=command, round_json=round_json or ""))
        if r is None:
            return False, "/mission/command not available"
        if command == "reset":
            self.clear_trails()
        return bool(r.ok), r.message

    def routine(self, name, params):
        r = self._call(self.cli_mission, MissionCommand.Request(command="routine", round_json="",
                                                                args_json=json.dumps({"name": name, **params})))
        if r is None:
            return False, "/mission/command not available"
        if r.ok:
            self.clear_trails()
        return bool(r.ok), r.message

    def set_estimate(self, x, y, yaw, sd=None):
        args = [float(x), float(y), float(yaw)]
        if sd is not None:
            args += [float(sd[0]), float(sd[1]), float(math.degrees(sd[2]))]
        r = self._call(self.cli_init, InitControl.Request(action="set_estimate", args=args))
        if r is None:
            return False, "/localization/init_control not available"
        return bool(r.ok), r.message or "estimate set"

    def clear_estimate(self):
        r = self._call(self.cli_init, InitControl.Request(action="clear_estimate"))
        if r is None:
            return False, "/localization/init_control not available"
        return bool(r.ok), r.message or "estimate cleared"

    def estop(self, on):
        self.pub_estop.publish(Bool(data=bool(on)))
        if on:
            self.pub_cmd.publish(Twist())
        r = self._call(self.cli_test, TeensyTest.Request(test="estop", args=[1.0 if on else 0.0]), timeout=1.0)
        self.update("link.estop", bool(on))
        msg = "e-stop engaged" if on else "e-stop released"
        return True, msg + ("" if r is not None else " (published on /estop; /teensy/test not reachable)")

    def drive(self, vx, vy, wz):
        tw = Twist()
        tw.linear.x, tw.linear.y, tw.angular.z = float(vx), float(vy), float(wz)
        if self._state["mission"].get("state") in RUNNING and any((vx, vy, wz)):
            return                      # a running mission owns /cmd_vel
        self.pub_cmd.publish(tw)

    def set_control(self, mode):
        r = self._call(self.cli_mission, MissionCommand.Request(command=mode, round_json=""))
        if r is None:
            return False, "/mission/command not available"
        if r.ok:
            self.update("control.mode", mode)     # mission_node confirms it in /mission/state
        return bool(r.ok), r.message

    def teleop(self, vx, vy, wz):
        tw = Twist()
        tw.linear.x, tw.linear.y, tw.angular.z = float(vx), float(vy), float(wz)
        self.pub_teleop.publish(tw)

    def test(self, name, args):
        r = self._call(self.cli_test, TeensyTest.Request(test=name, args=[float(a) for a in args]))
        if r is None:
            return {"ok": False, "message": "/teensy/test not available"}
        out = {"ok": bool(r.ok), "message": r.message}
        if r.result_json:
            try:
                out.update(json.loads(r.result_json))
            except ValueError:
                pass
        return out

    def set_param(self, node, name, value):
        cli = self.cli_params.get(node)
        if cli is None:
            cli = self.cli_params[node] = self.node.create_client(SetParameters, f"/{node}/set_parameters")
        req = SetParameters.Request(parameters=[Parameter(name=name, value=_pvalue(value))])
        r = self._call(cli, req)
        if r is None:
            return False, f"/{node} not reachable"
        res = r.results[0]
        return bool(res.successful), res.reason or ("applied" if res.successful else "rejected")

    def set_round(self, round_dict):
        self.pub_round.publish(String(data=json.dumps(round_dict)))
        self.update("round", round_dict)
        return True, "published on /mission/round"

    def zero(self, what):
        if what == "enc":
            return self.test("enc_zero", [])
        if what == "bno":
            return self.test("bno_reset", [])
        if what == "tilt":
            self.imu_samples = []
            t0 = time.monotonic()
            while len(self.imu_samples) < 50 and time.monotonic() - t0 < 2.0:
                time.sleep(0.02)
            if not self.imu_samples:
                return {"ok": False, "message": "no /imu/zed data"}
            n = len(self.imu_samples)
            pitch = math.degrees(sum(p for p, _ in self.imu_samples) / n)
            roll = math.degrees(sum(r for _, r in self.imu_samples) / n)
            return {"ok": True, "message": f"tilt zero from {n} samples", "pitch_deg": pitch, "roll_deg": roll}
        if what == "localization":
            r = self._call(self.cli_init, InitControl.Request(action="reset"))
            return {"ok": r is not None and r.ok, "message": "localization reset" if r else "no service"}
        return {"ok": False, "message": f"unknown zero target {what!r}"}
