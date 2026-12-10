"""Exercise the unmodified native match composition with the Small 4v4 roster."""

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
from bitbots_mujoco_sim.rcssservermj_protocol import send_packet
from game_controller_hsl_interfaces.msg import GameState
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Image, Imu, JointState, PointCloud2
from soccer_vision_2d_msgs.msg import BallArray

from bitbots_msgs.msg import JointCommand, RobotControlState

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("client", type=Path)
parser.add_argument("server", type=Path)
parser.add_argument("server_python", type=Path)
options = parser.parse_args()
client = options.client.absolute()
server = options.server.absolute()
python = options.server_python.absolute()
folder = client / "log" / time.strftime("match4-%Y%m%d-%H%M%S")
folder.mkdir(parents=True)
roster = client / "src/bitbots_simulation/bitbots_macao_match/config/macao_4v4.yaml"
ports = []
for _ in range(2):
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        ports.append(sock.getsockname()[1])
counts = {domain: collections.Counter() for domain in [71, 72, 73, 74, 81, 82, 83, 84]}
seen_states = {domain: set() for domain in counts}
tilts = {domain: [] for domain in counts}
observers, processes, files = [], [], []
latest = {}


def start(command, label, **kw):
    output = (folder / (label + ".log")).open("w")
    files.append(output)
    p = subprocess.Popen(command, stdout=output, stderr=subprocess.STDOUT, start_new_session=True, **kw)
    processes.append(p)
    return p


def callback(domain, name):
    def receive(msg):
        counts[domain][name] += 1
        latest[domain, name] = msg
        if name == "game":
            seen_states[domain].add(msg.main_state)
        if name == "balls" and msg.balls:
            counts[domain]["nonempty_balls"] += 1
        if name == "rgb" and counts[domain][name] == 80:
            (folder / f"camera-{domain}.ppm").write_bytes(
                f"P6\n{msg.width} {msg.height}\n255\n".encode() + bytes(msg.data)
            )
        if name == "imu":
            q = msg.orientation
            tilts[domain].append(math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (q.x * q.x + q.y * q.y))))))

    return receive


passed = False
try:
    start(
        [
            str(python),
            "-u",
            "-m",
            "rcsssmj",
            "--aport",
            str(ports[0]),
            "--mport",
            str(ports[1]),
            "--rules",
            "sf_26",
            "--sequential",
            "--sync",
            "--no-render",
            "--rgbd",
            "--rgbd-resolution",
            "336x188",
            "--no-rgbd-noise",
            "--rgbd-workers",
            "0",
        ],
        "server",
        cwd=folder,
        env={**os.environ, "PYTHONPATH": str(server / "src")},
    )
    time.sleep(2)
    for domain in counts:
        context = Context()
        rclpy.init(args=[], context=context, domain_id=domain)
        node = Node("canonical_match_observer_" + str(domain), context=context)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        for cls, topic, name in [
            (JointState, "joint_states", "joints"),
            (Imu, "imu/data", "imu"),
            (GameState, "gamestate", "game"),
            (JointCommand, "joint_command", "commands"),
            (RobotControlState, "robot_state", "robot_state"),
            (JointCommand, "kick_motor_goals", "kick_goals"),
            (BallArray, "balls_in_image", "balls"),
            (PoseWithCovarianceStamped, "pose_with_covariance", "pose"),
            (PoseWithCovarianceStamped, "ball_position_relative_filtered", "filtered_ball"),
            (PointCloud2, "line_mask_relative_pc", "line_cloud"),
            (Image, "zed/zed_node/rgb/image_rect_color", "rgb"),
        ]:
            node.create_subscription(cls, topic, callback(domain, name), 10)
        observers.append((context, node, executor))
    start(
        [
            "ros2",
            "run",
            "bitbots_macao_match",
            "run_team",
            str(roster),
            "--host",
            "127.0.0.1",
            "--port",
            str(ports[0]),
            "--logs",
            str(folder / "clients"),
            "--teamcom",
            "--vision-mode",
            "rgbd",
        ],
        "team",
    )
    begin = time.monotonic()
    connected = None
    kicked = False
    last_report = begin
    while time.monotonic() - begin < 210:
        for _, _node, executor in observers:
            executor.spin_once(timeout_sec=0.001)
        if any(p.poll() is not None for p in processes):
            break
        complete = all(
            c["joints"] > 20 and c["commands"] > 20 and c["rgb"] > 2 and c["game"] > 20 for c in counts.values()
        )
        if complete and connected is None:
            connected = time.monotonic()
        if connected is not None and not kicked and time.monotonic() - connected > 8:
            with socket.create_connection(("127.0.0.1", ports[1]), timeout=5) as monitor:
                send_packet(monitor, "(kickOff left)")
                time.sleep(0.2)
            kicked = True
            print("Sent existing monitor kickOff command", flush=True)
        if kicked and all(3 in s for s in seen_states.values()) and time.monotonic() - connected > 100:
            break
        if time.monotonic() - last_report > 15:
            print(
                "PROGRESS",
                round(time.monotonic() - begin),
                json.dumps({k: dict(v) for k, v in counts.items()}),
                flush=True,
            )
            last_report = time.monotonic()
    passed = (
        all(c["joints"] > 100 and c["commands"] > 100 and c["rgb"] > 3 for c in counts.values())
        and all(c["nonempty_balls"] > 0 and c["line_cloud"] > 20 and c["pose"] > 20 for c in counts.values())
        and sum(c["kick_goals"] for c in counts.values()) > 20
        and all(3 in s for s in seen_states.values())
        and all(p.poll() is None for p in processes)
    )
    result = dict(
        passed=passed,
        counts={k: dict(v) for k, v in counts.items()},
        states={k: sorted(v) for k, v in seen_states.items()},
        max_tilt={k: max(v, default=None) for k, v in tilts.items()},
        final_tilt={k: v[-1] if v else None for k, v in tilts.items()},
        child_exits=[p.poll() for p in processes],
        kickoff_requested=kicked,
        scope="Small 4v4 full ROS clients, actual image detections/line clouds/localization, native kick motor goals and referee kickoff; short run, no full-match or kick-hit-rate acceptance",
    )
    (folder / "result.json").write_text(json.dumps(result, indent=2))
    print(json.dumps(result, indent=2), flush=True)
    print("EVIDENCE", folder, flush=True)
finally:
    for p in reversed(processes):
        if p.poll() is None:
            p.send_signal(signal.SIGINT)
        try:
            p.wait(timeout=40)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGTERM)
            try:
                p.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
                p.wait()
    for context, node, executor in observers:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown(context=context)
    for f in files:
        f.close()
    for p in [folder / "team.log", folder / "server.log"]:
        print(p.name, p.read_text(errors="replace")[-2500:], flush=True)
raise SystemExit(0 if passed else 1)
