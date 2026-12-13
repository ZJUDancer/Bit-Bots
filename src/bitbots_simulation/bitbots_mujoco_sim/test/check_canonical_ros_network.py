"""Real RGB-D/TCP/DDS smoke check; no standing or learned-motion acceptance.

Run in Pixi: python THIS_FILE CLIENT_CHECKOUT SERVER_CHECKOUT SERVER_PYTHON [--resolution WIDTHxHEIGHT]
The helper starts its own isolated server and two test robots, then cleans up.
"""
# ruff: noqa: E402

import argparse
import collections
import json
import math
import os
import signal
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("client", type=Path)
parser.add_argument("server", type=Path)
parser.add_argument("server_python", type=Path)
parser.add_argument("--resolution", help="Override the server camera resolution; omit to test native calibration")
options = parser.parse_args()
client, server = options.client.resolve(), options.server.resolve()
# Preserve a venv executable's symlink: resolving it selects the base interpreter
# and silently loses that server runtime's packages.
server_python = options.server_python.absolute()
paths = [
    client / "src/bitbots_simulation" / p for p in ("bitbots_mujoco_sim", "bitbots_macao_match", "bitbots_macao_vision")
]
sys.path[:0] = [str(p) for p in paths]
import numpy as np
import rclpy
from bitbots_mujoco_sim.rcssservermj_protocol import init_message, initial_beam_message, receive_packet, send_packet
from game_controller_hsl_interfaces.msg import GameState
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState

from bitbots_msgs.msg import JointCommand

evidence = client / "log" / ("canonical-network-" + time.strftime("%Y%m%d-%H%M%S"))
evidence.mkdir(parents=True)
with socket.socket() as reservation:
    reservation.bind(("127.0.0.1", 0))
    port = reservation.getsockname()[1]
server_log = (evidence / "server.log").open("w")
server_process = subprocess.Popen(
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
        "--rgbd",
        *(["--rgbd-resolution", options.resolution] if options.resolution else []),
        "--no-rgbd-noise",
        "--rgbd-workers",
        "0",
    ],
    cwd=evidence,
    env={**os.environ, "PYTHONPATH": str(server / "src")},
    stdout=server_log,
    stderr=subprocess.STDOUT,
)
processes = [server_process]
logs = [server_log]
stopping = threading.Event()
dummy_socket = None
errors = []
counts = collections.Counter()
latest = {}
angles = []
depth_samples = []
best_depth = None
best_rgb = None


def rival():
    global dummy_socket
    try:
        with socket.create_connection(("127.0.0.1", port), timeout=60) as connection:
            dummy_socket = connection
            send_packet(connection, init_message("CameraRival", 1))
            text = receive_packet(connection)
            send_packet(connection, initial_beam_message(text, [-3.0, -1.0, 0.0], team="CameraRival") + "(syn)")
            while not stopping.is_set():
                receive_packet(connection)
                send_packet(connection, "(syn)")
    except Exception as exc:
        if not stopping.is_set():
            errors.append(repr(exc))


def joints(message):
    counts["joints"] += 1
    latest["joints"] = message
    angles.append(message.position[message.name.index("head_yaw_joint")])


def record(name):
    def callback(message):
        global best_depth, best_rgb
        counts[name] += 1
        latest[name] = message
        if name == "depth":
            values = np.frombuffer(message.data, dtype="<f4")
            valid = np.isfinite(values) & (values > 0)
            positive = int(np.count_nonzero(valid))
            depth_samples.append(
                dict(
                    frame=counts[name],
                    positive_pixels=positive,
                    minimum=float(values[valid].min()) if positive else None,
                    maximum=float(values[valid].max()) if positive else None,
                )
            )
            if "imu" in latest:
                q = latest["imu"].orientation
                depth_samples[-1]["imu_orientation_xyzw"] = [q.x, q.y, q.z, q.w]
            if best_depth is None or positive > best_depth["positive_pixels"]:
                best_depth = depth_samples[-1]
                best_rgb = latest.get("rgb")

    return callback


def start_node(module, parameters, label):
    code = f"import sys; sys.path[:0]={list(map(str, paths))!r}; from {module} import main; main()"
    output = (evidence / f"{label}.log").open("w")
    logs.append(output)
    process = subprocess.Popen(
        [sys.executable, "-u", "-c", code, "--ros-args", *parameters], stdout=output, stderr=subprocess.STDOUT
    )
    processes.append(process)


rclpy.init()
node = Node("canonical_real_network_observer")
node.create_subscription(JointState, "joint_states", joints, 10)
node.create_subscription(Imu, "imu/data", record("imu"), 10)
node.create_subscription(Clock, "/clock", record("clock"), qos_profile_sensor_data)
node.create_subscription(GameState, "gamestate", record("game_state"), 10)
node.create_subscription(Image, "zed/zed_node/rgb/image_rect_color", record("rgb"), 10)
node.create_subscription(Image, "zed/zed_node/depth/depth_registered", record("depth"), 10)
node.create_subscription(CameraInfo, "zed/zed_node/rgb/camera_info", record("camera_info"), 10)
publisher = node.create_publisher(JointCommand, "joint_command", 10)
passed = False
try:
    deadline = time.monotonic() + 30
    while time.monotonic() < deadline:
        if server_process.poll() is not None:
            raise RuntimeError("Server exited before connection")
        try:
            with socket.create_connection(("127.0.0.1", port), timeout=0.3):
                break
        except OSError:
            time.sleep(0.1)
    else:
        raise RuntimeError("Server did not listen")
    threading.Thread(target=rival, daemon=True).start()
    start_node(
        "bitbots_macao_match.node",
        [
            "-p",
            "team:=CameraOurs",
            "-p",
            "opponent:=CameraRival",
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
        "state",
    )
    start_node(
        "bitbots_mujoco_sim.rcssservermj_node",
        [
            "-p",
            f"port:={port}",
            "-p",
            "team:=CameraOurs",
            "-p",
            "enable_rgbd:=true",
            "-p",
            "initial_beam:=[-2.0,1.0,-90.0]",
            "-p",
            "startup_hold_timeout:=30.0",
            "-p",
            "startup_socket_timeout:=60.0",
            "-p",
            "socket_timeout:=60.0",
        ],
        "motion",
    )
    start = time.monotonic()
    first = None
    sent = 0
    while time.monotonic() - start < 65:
        rclpy.spin_once(node, timeout_sec=0.02)
        if any(p.poll() is not None for p in processes):
            break
        if "joints" not in latest:
            continue
        if first is None:
            first = time.monotonic()
        command = JointCommand()
        command.header = latest["joints"].header
        command.joint_names = list(latest["joints"].name)
        command.positions = list(latest["joints"].position)
        command.positions[command.joint_names.index("head_yaw_joint")] = 0.15
        publisher.publish(command)
        sent += 1
        if time.monotonic() - first > 4 and all(counts[k] > 3 for k in ("rgb", "depth", "game_state")):
            break
    depth = np.array([])
    if "depth" in latest:
        depth = np.frombuffer(latest["depth"].data, dtype="<f4")
    passed = (
        all(counts[k] > 3 for k in ("rgb", "depth", "camera_info", "game_state"))
        and all(counts[k] > 20 for k in ("joints", "imu", "clock"))
        and sent > 20
        and angles
        and max(angles) > angles[0] + 0.02
        and not errors
        and all(p.poll() is None for p in processes)
        and depth.size > 0
        and sum(sample["positive_pixels"] >= depth.size // 10 for sample in depth_samples) >= 3
    )
    if "game_state" in latest:
        state = latest["game_state"]
        passed = passed and state.main_state == 0 and state.message_budget > 0
    if "rgb" in latest:
        image, info = latest["rgb"], latest["camera_info"]
        passed = passed and image.encoding == "rgb8" and latest["depth"].encoding == "32FC1"
        passed = passed and (info.width, info.height) == (image.width, image.height)
        passed = passed and all(math.isfinite(v) for v in info.k) and info.k[0] > 0 and info.k[4] > 0
        (evidence / "rgb.ppm").write_bytes(f"P6\n{image.width} {image.height}\n255\n".encode() + bytes(image.data))
        if best_rgb is not None:
            (evidence / "rgb-best.ppm").write_bytes(
                f"P6\n{best_rgb.width} {best_rgb.height}\n255\n".encode() + bytes(best_rgb.data)
            )
    report = dict(
        passed=bool(passed),
        counts=dict(counts),
        commands_sent=sent,
        errors=errors,
        head_initial=angles[0] if angles else None,
        head_max=max(angles) if angles else None,
        positive_depth_pixels=int(np.count_nonzero(np.isfinite(depth) & (depth > 0))),
        best_depth=best_depth,
        depth_samples=depth_samples,
        scope="Real rendered RGB-D, full HSL GS, TCP/DDS and head feedback; no balance or full match acceptance",
    )
    print(json.dumps(report, indent=2), flush=True)
    (evidence / "result.json").write_text(json.dumps(report, indent=2))
    print("EVIDENCE", evidence, flush=True)
finally:
    stopping.set()
    if dummy_socket is not None:
        try:
            dummy_socket.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
    for process in processes[1:]:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
    for process in processes:
        if process.poll() is None:
            process.terminate()
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=5)
    for output in logs:
        output.close()
    node.destroy_node()
    rclpy.try_shutdown()
    for label in ("server", "motion", "state"):
        path = evidence / f"{label}.log"
        if path.exists():
            print(label, path.read_text(errors="replace")[-3000:], flush=True)
raise SystemExit(0 if passed else 1)
