#!/usr/bin/env python3
"""Integration scenarios I1 to I6 (+ extras) of SAFETY.md, with a stand-in robot. No simulator needed.

It starts the real gate (`ros2 launch evr_safety safety_gate.launch.py`, so the Python launch file
and the C++ node together), publishes a fake point cloud, odometry, /tf and command, cuts them one
at a time, and checks what the gate publishes on /safety/status and cmd_vel.

Needs a sourced ROS 2 Jazzy workspace with evr_safety built:
    source ~/ws/install/setup.bash
    python3 test/integration_scenarios.py          # about 1 minute, exit code 0 if all pass

What it is NOT: a test on a physical robot, nor with the simulator. The streams are synthetic.
"""

import csv
import math
import os
import signal
import subprocess
import sys
import tempfile
import threading
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticStatus
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

CONFIG_TEMPLATE = """safety_gate:
  ros__parameters:
    cmd_in_topic: cmd_vel_raw
    cmd_out_topic: cmd_vel
    lidar_topic: /point_cloud
    odom_topic: /odom
    tf_parent: odom
    tf_child: base_link
    rate_hz: 20.0
    lidar_timeout_s: 1.0
    odom_timeout_s: 0.5
    tf_timeout_s: 0.5
    cmd_timeout_s: 0.5
    max_linear: 0.5
    max_angular: 1.0
    log_dir: {log_dir}
    auto_ack_after_s: {auto_ack}
"""


class FakeRobot(Node):
    """Publishes the gate's inputs (each stream can be cut) and records what the gate outputs."""

    def __init__(self):
        super().__init__("fake_robot")
        self.on = {"lidar": False, "odom": False, "tf": False, "cmd": False}
        self.cmd = (0.0, 0.0, 0.0)
        self.lock = threading.Lock()
        self.status = None  # (receive time, level, message, dict of values)
        self.out_log = []   # (receive time, vx, vy, wz) published by the gate
        self.pub_lidar = self.create_publisher(PointCloud2, "/point_cloud", qos_profile_sensor_data)
        self.pub_odom = self.create_publisher(Odometry, "/odom", qos_profile_sensor_data)
        self.pub_tf = self.create_publisher(TFMessage, "/tf", QoSProfile(depth=100))
        self.pub_cmd = self.create_publisher(Twist, "cmd_vel_raw", 10)
        self.create_subscription(DiagnosticStatus, "/safety/status", self._on_status, 10)
        self.create_subscription(Twist, "cmd_vel", self._on_out, 10)
        self.ack_client = self.create_client(Trigger, "/safety/acknowledge")
        self.create_timer(0.1, self._tick_10hz)
        self.create_timer(0.05, self._tick_20hz)

    def _stamp(self):
        return self.get_clock().now().to_msg()

    def _tick_10hz(self):
        with self.lock:
            lidar, cmd, c = self.on["lidar"], self.on["cmd"], self.cmd
        if lidar:
            m = PointCloud2()
            m.header.stamp = self._stamp()
            m.header.frame_id = "lidar"
            self.pub_lidar.publish(m)
        if cmd:
            t = Twist()
            t.linear.x, t.linear.y, t.angular.z = c
            self.pub_cmd.publish(t)

    def _tick_20hz(self):
        with self.lock:
            odom, tf = self.on["odom"], self.on["tf"]
        if odom:
            m = Odometry()
            m.header.stamp = self._stamp()
            m.header.frame_id = "odom"
            m.child_frame_id = "base_link"
            self.pub_odom.publish(m)
        if tf:
            t = TransformStamped()
            t.header.stamp = self._stamp()
            t.header.frame_id = "odom"
            t.child_frame_id = "base_link"
            t.transform.rotation.w = 1.0
            self.pub_tf.publish(TFMessage(transforms=[t]))

    def _on_status(self, msg):
        values = {kv.key: kv.value for kv in msg.values}
        with self.lock:
            self.status = (time.monotonic(), msg.level, msg.message, values)

    def _on_out(self, msg):
        with self.lock:
            self.out_log.append((time.monotonic(), msg.linear.x, msg.linear.y, msg.angular.z))

    # --- helpers for the scenarios ---
    def set(self, **kw):
        with self.lock:
            for k, v in kw.items():
                if k == "cmd" and not isinstance(v, bool):
                    self.cmd = v      # the command value (vx, vy, wz)
                else:
                    self.on[k] = v    # a stream switched on or off (cmd=True/False: send or stop)

    def get_status(self):
        with self.lock:
            return self.status

    def last_out(self):
        with self.lock:
            return self.out_log[-1][1:] if self.out_log else None

    def outputs_since(self, t0):
        with self.lock:
            return [o[1:] for o in self.out_log if o[0] >= t0]

    def acknowledge(self, timeout=3.0):
        if not self.ack_client.wait_for_service(timeout_sec=5.0):
            return None, "service not available"
        fut = self.ack_client.call_async(Trigger.Request())
        end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.01)
        if not fut.done():
            return None, "no answer"
        return fut.result().success, fut.result().message


def wait_for(cond, timeout=6.0, step=0.05):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(step)
    return False


def state_is(robot, level, reason=None, latched=None):
    def _f():
        s = robot.get_status()
        if s is None or s[1] != level:
            return False
        if reason is not None and reason not in s[2].split(","):
            return False
        if latched is not None and s[3].get("latched") != ("True" if latched else "False"):
            return False
        return True
    return _f


class Gate:
    """Runs `ros2 launch evr_safety safety_gate.launch.py` with a throw-away config."""

    def __init__(self, log_dir, auto_ack=0.0):
        self.log_dir = log_dir
        self.cfg = os.path.join(log_dir, "gate.yaml")
        with open(self.cfg, "w") as f:
            f.write(CONFIG_TEMPLATE.format(log_dir=log_dir, auto_ack=auto_ack))
        self.out = open(os.path.join(log_dir, "gate_stdout.txt"), "w")
        self.proc = subprocess.Popen(
            ["ros2", "launch", "evr_safety", "safety_gate.launch.py", f"config:={self.cfg}"],
            stdout=self.out, stderr=subprocess.STDOUT, start_new_session=True)

    def stop(self):
        if self.proc.poll() is None:
            os.killpg(self.proc.pid, signal.SIGINT)
            try:
                self.proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(self.proc.pid, signal.SIGKILL)
        self.out.close()

    def csv_rows(self):
        names = [n for n in os.listdir(self.log_dir) if n.startswith("safety_events_")]
        if not names:
            return []
        with open(os.path.join(self.log_dir, sorted(names)[-1])) as f:
            return list(csv.DictReader(f))


RESULTS = []


def check(name, ok, detail=""):
    RESULTS.append((name, bool(ok), detail))
    print(f"  [{'PASS' if ok else 'FAIL'}] {name}" + (f"  ({detail})" if detail and not ok else ""), flush=True)
    return ok


def all_zero(outs):
    return bool(outs) and all(o == (0.0, 0.0, 0.0) for o in outs)


def scenario_manual(robot, gate):
    print("I6  start the gate alone", flush=True)
    s_ok = wait_for(lambda: robot.get_status() is not None, 10)
    check("I6 status is published", s_ok)
    s = robot.get_status()
    reasons = s[2].split(",") if s else []
    check("I6 ERROR with the missing inputs",
          s and s[1] == DiagnosticStatus.ERROR and all(r in reasons for r in
          ("LIDAR_MISSING", "ODOM_MISSING", "TF_MISSING", "TF_INVALID")), s[2] if s else "")
    check("I6 latched: True", s and s[3].get("latched") == "True")
    check("I6 auto_ack_after_s is off", s and s[3].get("auto_ack_after_s") == "off")
    t0 = time.monotonic()
    time.sleep(0.6)
    check("I6 cmd_vel is zero", all_zero(robot.outputs_since(t0)))
    ok, msg = robot.acknowledge()
    check("I6 acknowledge refused while an input is missing", ok is False and msg == "rejected:UNHEALTHY", msg)

    robot.set(lidar=True, odom=True, tf=True)
    robot.set(cmd=True)
    robot.set(cmd=(0.3, 0.0, 0.0))
    check("I6 AWAITING_ACK as soon as the inputs are healthy",
          wait_for(state_is(robot, DiagnosticStatus.ERROR, "AWAITING_ACK", latched=True), 8))
    t0 = time.monotonic()
    time.sleep(0.5)
    check("I6 output still zero while awaiting the acknowledgement", all_zero(robot.outputs_since(t0)))
    ok, msg = robot.acknowledge()
    check("I6 acknowledge refused with a non-zero command", ok is False and msg == "rejected:COMMAND_NOT_ZERO", msg)
    robot.cmd = (0.0, 0.0, 0.0)
    time.sleep(0.4)
    ok, msg = robot.acknowledge()
    check("I6 acknowledge accepted with a zero command", ok is True and msg == "accepted", msg)
    check("I6 released: OK, latched False", wait_for(state_is(robot, DiagnosticStatus.OK, latched=False), 3))
    robot.cmd = (0.3, 0.0, 0.0)
    check("I6 the command now passes through unchanged",
          wait_for(lambda: robot.last_out() == (0.3, 0.0, 0.0), 3), str(robot.last_out()))

    for tag, stream, reason in (("I1", "lidar", "LIDAR_STALE"), ("I2", "odom", "ODOM_STALE"),
                                ("I3", "tf", "TF_STALE")):
        print(f"{tag}  cut the {stream}", flush=True)
        robot.set(**{stream: False})
        check(f"{tag} ERROR / {reason}", wait_for(state_is(robot, DiagnosticStatus.ERROR, reason, latched=True), 6))
        t0 = time.monotonic()
        time.sleep(0.5)
        check(f"{tag} output is zero", all_zero(robot.outputs_since(t0)))
        robot.set(**{stream: True})
        check(f"{tag} stream back: still latched (AWAITING_ACK)",
              wait_for(state_is(robot, DiagnosticStatus.ERROR, "AWAITING_ACK", latched=True), 6))
        time.sleep(0.3)
        check(f"{tag} output still zero until a human acknowledges", all_zero(robot.outputs_since(time.monotonic() - 0.25)))
        robot.cmd = (0.0, 0.0, 0.0)
        time.sleep(0.4)
        ok, msg = robot.acknowledge()
        check(f"{tag} acknowledge accepted", ok is True, msg)
        robot.cmd = (0.3, 0.0, 0.0)
        check(f"{tag} resumes after the acknowledgement",
              wait_for(lambda: robot.last_out() == (0.3, 0.0, 0.0), 3), str(robot.last_out()))

    print("I4  stop the command source", flush=True)
    robot.set(cmd=False)
    check("I4 WARN / CMD_STALE, not latched",
          wait_for(state_is(robot, DiagnosticStatus.WARN, "CMD_STALE", latched=False), 4))
    check("I4 output is zero", wait_for(lambda: robot.last_out() == (0.0, 0.0, 0.0), 2))
    robot.set(cmd=True)
    check("I4 resumes without an acknowledgement",
          wait_for(lambda: state_is(robot, DiagnosticStatus.OK, latched=False)() and
                   robot.last_out() == (0.3, 0.0, 0.0), 4))

    print("I5  speed ceiling and invalid command", flush=True)
    robot.cmd = (3.0, 0.0, 5.0)
    check("I5 WARN / SPEED_CLAMPED", wait_for(state_is(robot, DiagnosticStatus.WARN, "SPEED_CLAMPED"), 3))
    check("I5 output at 0.5 m/s and 1.0 rad/s",
          wait_for(lambda: robot.last_out() == (0.5, 0.0, 1.0), 3), str(robot.last_out()))
    robot.cmd = (float("nan"), 0.0, 0.0)
    check("I5 non-finite command: ERROR / CMD_NONFINITE, latched",
          wait_for(state_is(robot, DiagnosticStatus.ERROR, "CMD_NONFINITE", latched=True), 3))
    check("I5 output is zero (no NaN published)",
          wait_for(lambda: robot.last_out() == (0.0, 0.0, 0.0), 3), str(robot.last_out()))
    robot.cmd = (0.0, 0.0, 0.0)

    print("Event log (CSV)", flush=True)
    rows = gate.csv_rows()
    kinds = {r["kind"] for r in rows}
    check("CSV has the expected columns",
          rows and list(rows[0].keys()) == ["t_epoch", "time_iso", "kind", "level", "reasons", "detail"],
          str(list(rows[0].keys())) if rows else "no rows")
    check("CSV records state changes and acknowledgements", {"state", "ack"} <= kinds, str(kinds))
    details = {r["detail"] for r in rows if r["kind"] == "ack"}
    check("CSV records accepted and refused acknowledgements",
          {"accepted", "rejected:UNHEALTHY", "rejected:COMMAND_NOT_ZERO"} <= details, str(details))


def scenario_shutdown(robot, gate):
    print("Shutdown", flush=True)
    robot.set(lidar=True, odom=True, tf=True)
    robot.on["cmd"] = True
    robot.cmd = (0.0, 0.0, 0.0)
    assert wait_for(state_is(robot, DiagnosticStatus.ERROR, "AWAITING_ACK"), 8)
    ok, _ = robot.acknowledge()
    assert ok
    robot.cmd = (0.3, 0.0, 0.0)
    assert wait_for(lambda: robot.last_out() == (0.3, 0.0, 0.0), 3)
    t0 = time.monotonic()
    gate.stop()
    time.sleep(0.5)
    after = robot.outputs_since(t0)
    check("shutdown: the last command published is zero", after and after[-1] == (0.0, 0.0, 0.0),
          str(after[-3:]))


def scenario_auto(robot, gate):
    print("Automatic acknowledgement (simulation only), auto_ack_after_s = 2", flush=True)
    robot.set(lidar=True, odom=True, tf=True)
    robot.on["cmd"] = True
    robot.cmd = (0.3, 0.0, 0.0)  # a command is flowing: the automatic acknowledgement must be refused
    check("auto: AWAITING_ACK first", wait_for(state_is(robot, DiagnosticStatus.ERROR, "AWAITING_ACK"), 8))
    s = robot.get_status()
    check("auto: status shows the delay", s and s[3].get("auto_ack_after_s") == "2", str(s and s[3]))
    time.sleep(3.0)
    check("auto: refused while a command flows (still latched, output zero)",
          state_is(robot, DiagnosticStatus.ERROR, latched=True)() and all_zero(robot.outputs_since(time.monotonic() - 0.5)))
    rows = gate.csv_rows()
    check("auto: the refusal is logged",
          any(r["kind"] == "auto_ack" and r["detail"] == "rejected:COMMAND_NOT_ZERO" for r in rows),
          str([(r["kind"], r["detail"]) for r in rows if r["kind"] == "auto_ack"]))
    robot.cmd = (0.0, 0.0, 0.0)
    check("auto: with a zero command, it releases by itself",
          wait_for(state_is(robot, DiagnosticStatus.OK, latched=False), 6))
    robot.set(lidar=False)
    check("auto: a fault still latches", wait_for(state_is(robot, DiagnosticStatus.ERROR, "LIDAR_STALE", latched=True), 6))
    robot.set(lidar=True)
    t0 = time.monotonic()
    check("auto: released again after the delay",
          wait_for(state_is(robot, DiagnosticStatus.OK, latched=False), 8))
    check("auto: not released before the delay", time.monotonic() - t0 >= 1.5, f"{time.monotonic() - t0:.2f} s")
    rows = gate.csv_rows()
    check("auto: an accepted automatic acknowledgement is logged",
          any(r["kind"] == "auto_ack" and r["detail"] == "accepted" for r in rows))


def main():
    rclpy.init()
    robot = FakeRobot()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(robot)
    threading.Thread(target=executor.spin, daemon=True).start()
    work = tempfile.mkdtemp(prefix="evr_safety_it_")
    gate = None
    try:
        for name, auto, fn in (("manual", 0.0, scenario_manual), ("shutdown", 0.0, scenario_shutdown),
                               ("auto", 2.0, scenario_auto)):
            robot.set(lidar=False, odom=False, tf=False, cmd=False)
            robot.status = None
            robot.out_log.clear()
            time.sleep(0.3)
            log_dir = os.path.join(work, name)
            os.makedirs(log_dir)
            gate = Gate(log_dir, auto)
            try:
                fn(robot, gate)
            except AssertionError as e:
                check(f"{name}: setup", False, str(e))
            finally:
                gate.stop()
            time.sleep(1.0)
    finally:
        executor.shutdown()
        rclpy.shutdown()
    failed = [r for r in RESULTS if not r[1]]
    print(f"\n{len(RESULTS) - len(failed)} / {len(RESULTS)} checks passed (logs in {work})")
    for name, _, detail in failed:
        print(f"FAILED: {name} {detail}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
