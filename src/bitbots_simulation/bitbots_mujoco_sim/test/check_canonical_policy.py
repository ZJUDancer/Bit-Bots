"""Run the real native policy/HCM against an isolated canonical Small server."""

import argparse
import collections
import json
import math
import os
import signal
import socket
import subprocess
import time
from pathlib import Path

import rclpy
from bitbots_mujoco_sim.rcssservermj_protocol import parse_sexpressions
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import String

from bitbots_msgs.msg import JointCommand, RobotControlState

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("server", type=Path)
parser.add_argument("server_python", type=Path)
parser.add_argument("logs", type=Path)
options = parser.parse_args()
server = options.server.absolute()
server_python = options.server_python.absolute()
folder = options.logs.absolute() / time.strftime("policy-%Y%m%d-%H%M%S")
folder.mkdir(parents=True)
with socket.socket() as reservation:
    reservation.bind(("127.0.0.1", 0))
    port = reservation.getsockname()[1]
files, processes = [], []
counts = collections.Counter()
latest = {}
trace = []
states = collections.Counter()


def start(command, label, **kw):
    output = (folder / (label + ".log")).open("w")
    files.append(output)
    process = subprocess.Popen(command, stdout=output, stderr=subprocess.STDOUT, start_new_session=True, **kw)
    processes.append(process)
    return process


def record(name):
    def cb(msg):
        counts[name] += 1
        latest[name] = msg
        if name == "state":
            states[str(msg.state)] += 1
        if name == "raw":
            for node in parse_sexpressions(msg.data):
                if node[0] == "pos" and ["n", "torso_pos"] in node:
                    latest["xyz"] = next(list(map(float, x[1:])) for x in node[1:] if x[0] == "p")

    return cb


rclpy.init(args=[])
node = Node("canonical_native_policy_observer")
node.create_subscription(JointState, "joint_states", record("joints"), 10)
node.create_subscription(Imu, "imu/data", record("imu"), 10)
node.create_subscription(Clock, "/clock", record("clock"), qos_profile_sensor_data)
node.create_subscription(JointCommand, "joint_command", record("hcm_commands"), 10)
node.create_subscription(JointCommand, "walking_motor_goals", record("walk_goals"), 10)
node.create_subscription(RobotControlState, "robot_state", record("state"), 10)
node.create_subscription(String, "rcss/perception_raw", record("raw"), 10)
velocity = node.create_publisher(Twist, "cmd_vel", 10)
passed = False
try:
    start(
        [
            str(server_python),
            "-u",
            "-m",
            "rcsssmj",
            "--aport",
            str(port),
            "--mport",
            "0",
            "--rules",
            "sf_26",
            "--sequential",
            "--sync",
            "--no-render",
        ],
        "server",
        cwd=folder,
        env={**os.environ, "PYTHONPATH": str(server / "src")},
    )
    deadline = time.monotonic() + 30
    while time.monotonic() < deadline:
        try:
            with socket.create_connection(("127.0.0.1", port), timeout=0.2):
                break
        except OSError:
            time.sleep(0.1)
    else:
        raise RuntimeError("server did not listen")
    start(
        [
            "ros2",
            "launch",
            "bitbots_mujoco_sim",
            "rcssservermj_policy.launch.py",
            f"port:={port}",
            "team:=PolicyProbe",
            "initial_beam:=[-2.0,0.0,0.0]",
            "enable_symbolic_vision:=true",
            "startup_hold_timeout:=60.0",
            "startup_socket_timeout:=60.0",
            "socket_timeout:=15.0",
            "kick:=true",
        ],
        "policy",
    )
    begin = time.monotonic()
    first = None
    last_sample = None
    while time.monotonic() - begin < 100:
        rclpy.spin_once(node, timeout_sec=0.01)
        if any(p.poll() is not None for p in processes):
            break
        if "clock" not in latest or "imu" not in latest:
            continue
        stamp = latest["clock"].clock
        simtime = stamp.sec + stamp.nanosec / 1e9
        if first is None:
            first = simtime
        elapsed = simtime - first
        phase = "stand" if elapsed < 12 else "walk" if elapsed < 22 else "stop"
        if phase != "stop":
            command = Twist()
            command.linear.x = 0.08 if phase == "walk" else 0.0
            velocity.publish(command)
        if simtime != last_sample:
            q = latest["imu"].orientation
            up = 1 - 2 * (q.x * q.x + q.y * q.y)
            trace.append(
                dict(
                    simtime=elapsed,
                    phase=phase,
                    tilt=math.degrees(math.acos(max(-1.0, min(1.0, up)))),
                    state=latest["state"].state if "state" in latest else None,
                    xyz=latest.get("xyz"),
                )
            )
            last_sample = simtime
        if elapsed >= 30:
            break
    settled = [p for p in trace if 8 <= p["simtime"] < 12 or p["simtime"] >= 26]
    walking = [p for p in trace if p["phase"] == "walk" and p["xyz"] is not None]
    distance = math.dist(walking[0]["xyz"][:2], walking[-1]["xyz"][:2]) if len(walking) > 1 else None
    passed = (
        len(settled) > 50
        and max(p["tilt"] for p in settled) < 25
        and counts["hcm_commands"] > 100
        and counts["walk_goals"] > 100
        and distance is not None
        and distance > 0.05
        and trace[-1]["simtime"] >= 30
        and all(p.poll() is None for p in processes)
    )
    report = dict(
        passed=passed,
        counts=dict(counts),
        states=dict(states),
        walk_distance=distance,
        settled_max_tilt=max((p["tilt"] for p in settled), default=None),
        max_tilt=max((p["tilt"] for p in trace), default=None),
        simulated_seconds=trace[-1]["simtime"] if trace else None,
        child_exits=[p.poll() for p in processes],
        scope="Native HCM + ONNX stand/walk/stop in Small canonical physics; not a full match",
    )
    (folder / "trace.json").write_text(json.dumps(trace))
    (folder / "result.json").write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2), flush=True)
    print("EVIDENCE", folder, flush=True)
finally:
    for p in reversed(processes):
        if p.poll() is None:
            p.send_signal(signal.SIGINT)
        try:
            p.wait(timeout=12)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGTERM)
            p.wait(timeout=5)
    for f in files:
        f.close()
    node.destroy_node()
    rclpy.try_shutdown()
    for label in ["policy", "server"]:
        path = folder / (label + ".log")
        if path.exists():
            print(label, path.read_text(errors="replace")[-7000:], flush=True)
raise SystemExit(0 if passed else 1)
