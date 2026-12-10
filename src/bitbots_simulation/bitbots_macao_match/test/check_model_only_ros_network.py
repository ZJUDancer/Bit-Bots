"""Isolated real TCP/DDS smoke check; no walking or balance acceptance."""

# ruff: noqa: E402
import collections
import json
import math
import signal
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

if len(sys.argv) != 3:
    raise SystemExit("Usage: check_model_only_ros_network.py WORKSPACE ISOLATED_LOCAL_AGENT_PORT")
root = Path(sys.argv[1]).resolve()
port = int(sys.argv[2])
evidence = root / "log" / ("native-network-" + time.strftime("%Y%m%d-%H%M%S"))
evidence.mkdir(parents=True, exist_ok=False)
paths = [
    root / "src/bitbots_simulation" / name
    for name in ("bitbots_mujoco_sim", "bitbots_macao_match", "bitbots_macao_vision")
]
sys.path[:0] = [str(p) for p in paths]
import rclpy
from bitbots_msgs.msg import JointCommand
from bitbots_mujoco_sim.rcssservermj_protocol import (
    init_message,
    initial_beam_message,
    receive_packet,
    send_packet,
)
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import String

counts = collections.Counter()
samples = []
native = []
errors = []
latest = []
stopping = threading.Event()
dummy_socket = None


def rival():
    global dummy_socket
    try:
        with socket.create_connection(("127.0.0.1", port), timeout=30) as connection:
            dummy_socket = connection
            send_packet(connection, init_message("LiveRival", 1))
            first = receive_packet(connection)
            send_packet(connection, initial_beam_message(first, [-3.0, -1.0, 0.0], team="LiveRival") + "(syn)")
            while not stopping.is_set():
                receive_packet(connection)
                send_packet(connection, "(syn)")
    except Exception as exc:
        if not stopping.is_set():
            errors.append(repr(exc))


def joints(message):
    counts["joints"] += 1
    latest[:] = [message]
    samples.append(message.position[message.name.index("head_yaw_joint")])
    if not all(math.isfinite(v) for v in message.position):
        errors.append("nonfinite joints")


def native_state(message):
    values = json.loads(message.data)
    if values.get("valid") is True:
        counts["native"] += 1
        native.append(values)


rclpy.init()
node = Node("native_real_network_observer")
node.create_subscription(JointState, "joint_states", joints, 10)
node.create_subscription(Imu, "imu/data", lambda m: counts.update(["imu"]), 10)
node.create_subscription(Clock, "/clock", lambda m: counts.update(["clock"]), qos_profile_sensor_data)
node.create_subscription(String, "rcss/native_game_state", native_state, 10)
publisher = node.create_publisher(JointCommand, "joint_command", 10)
children = []
logs = []


def child(module, args, label):
    code = f"import sys; sys.path[:0]={list(map(str, paths))!r}; from {module} import main; main()"
    log = (evidence / f"{label}.log").open("w")
    logs.append(log)
    proc = subprocess.Popen(
        [sys.executable, "-u", "-c", code, "--ros-args", *args], stdout=log, stderr=subprocess.STDOUT
    )
    children.append(proc)


try:
    threading.Thread(target=rival, daemon=True).start()
    child(
        "bitbots_macao_match.node",
        [
            "-p",
            "server_protocol:=model-only",
            "-p",
            "team:=LiveOurs",
            "-p",
            "opponent:=LiveRival",
            "-p",
            "team_id:=6",
            "-p",
            "opponent_id:=7",
            "-p",
            "player:=1",
            "-p",
            "players_per_team:=1",
            "-p",
            "competition_type:=0",
            "-p",
            "own_player_color:=0",
            "-p",
            "own_goalie_color:=0",
            "-p",
            "rival_player_color:=1",
            "-p",
            "rival_goalie_color:=1",
        ],
        "native-live-state",
    )
    child(
        "bitbots_mujoco_sim.rcssservermj_node",
        [
            "-p",
            "host:=127.0.0.1",
            "-p",
            f"port:={port}",
            "-p",
            "team:=LiveOurs",
            "-p",
            "initial_beam:=[-2.0,1.0,-90.0]",
            "-p",
            "enable_symbolic_vision:=true",
            "-p",
            "startup_hold_timeout:=20.0",
            "-p",
            "startup_socket_timeout:=30.0",
        ],
        "native-live-motion",
    )
    start = time.monotonic()
    first = None
    sent = 0
    while time.monotonic() - start < 35:
        rclpy.spin_once(node, timeout_sec=0.03)
        if any(p.poll() is not None for p in children):
            break
        if latest:
            if first is None:
                first = time.monotonic()
            command = JointCommand()
            command.joint_names = list(latest[0].name)
            command.positions = list(latest[0].position)
            command.positions[command.joint_names.index("head_yaw_joint")] = 0.15
            publisher.publish(command)
            sent += 1
        if first is not None and time.monotonic() - first > 4 and counts["native"] > 20:
            break
    passed = (
        all(counts[k] > 20 for k in ("joints", "imu", "clock", "native"))
        and sent > 20
        and samples
        and max(samples) > samples[0] + 0.02
        and not errors
        and all(p.poll() is None for p in children)
        and all(s["play_mode"] == "Initial" and s["stopped"] for s in native)
        and all("message_budget" not in s and "game_phase" not in s for s in native)
    )
    report = dict(
        passed=bool(passed),
        counts=dict(counts),
        commands_sent=sent,
        initial_head=samples[0] if samples else None,
        max_head=max(samples) if samples else None,
        errors=errors,
        child_exits=[p.poll() for p in children],
        scope="Real TCP motor feedback and DDS native GS/Pen delivery; no walking or match acceptance",
    )
    print(json.dumps(report, indent=2), flush=True)
    (evidence / "native-live-result.json").write_text(json.dumps(report, indent=2))
finally:
    stopping.set()
    if dummy_socket is not None:
        try:
            dummy_socket.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
    for proc in children:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
    for proc in children:
        try:
            proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            proc.terminate()
            proc.wait(timeout=5)
    for log in logs:
        log.close()
    node.destroy_node()
    rclpy.try_shutdown()
for name in ("native-live-state.log", "native-live-motion.log"):
    print(name, (evidence / name).read_text(errors="replace")[-4000:], flush=True)
raise SystemExit(0 if passed else 1)
