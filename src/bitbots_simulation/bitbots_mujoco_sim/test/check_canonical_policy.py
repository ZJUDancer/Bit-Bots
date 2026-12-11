"""Check standing, closed-loop 3 m navigation and stopping in canonical Small."""

import argparse
import collections
import json
import math
import os
import signal
import socket
import subprocess
import time
from bisect import bisect_left
from pathlib import Path

import rclpy
from bitbots_mujoco_sim.rcssservermj_protocol import parse_sexpressions, send_packet
from bitbots_path_planning import NodeWithConfig
from bitbots_path_planning.controller import Controller
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from nav_msgs.msg import Path as RosPath
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import String
from tf2_ros import Buffer

from bitbots_msgs.msg import JointCommand, RobotControlState

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("server", type=Path)
parser.add_argument("server_python", type=Path)
parser.add_argument("logs", type=Path)
options = parser.parse_args()
server = options.server.absolute()
server_python = options.server_python.absolute()
folder = options.logs.absolute() / time.strftime("policy-navigation-%Y%m%d-%H%M%S")
folder.mkdir(parents=True)
with socket.socket() as reservation:
    reservation.bind(("127.0.0.1", 0))
    port = reservation.getsockname()[1]
with socket.socket() as reservation:
    reservation.bind(("127.0.0.1", 0))
    mport = reservation.getsockname()[1]
files, processes = [], []
counts = collections.Counter()
latest = {}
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
            fields = {
                item[0]: item
                for item in parse_sexpressions(msg.data)
                if item[0] == "time" or ["n", "torso_pos"] in item or ["n", "torso_quat"] in item
            }
            if {"time", "pos", "quat"} <= fields.keys():
                t = float(fields["time"][1][1])
                xyz = next(list(map(float, x[1:])) for x in fields["pos"][1:] if x[0] == "p")
                q = next(list(map(float, x[1:])) for x in fields["quat"][1:] if x[0] == "q")
                tilt = math.acos(max(-1.0, min(1.0, 1 - 2 * (q[1] ** 2 + q[2] ** 2))))
                truth.append([t, *xyz, yaw(*q), math.degrees(tilt)])

    return cb


rclpy.init(args=[])
node = NodeWithConfig("closed_loop_observer")
node.set_parameters([Parameter("use_sim_time", value=True)])
node.param_listener.refresh_dynamic_parameters()
node.config = node.param_listener.get_params()
node.create_subscription(JointState, "joint_states", record("joints"), 10)
node.create_subscription(Imu, "imu/data", record("imu"), 10)
node.create_subscription(Clock, "/clock", record("clock"), qos_profile_sensor_data)
node.create_subscription(JointCommand, "joint_command", record("hcm_commands"), 10)
node.create_subscription(JointCommand, "walking_motor_goals", record("walk_goals"), 10)
node.create_subscription(RobotControlState, "robot_state", record("state"), 10)
node.create_subscription(String, "rcss/perception_raw", record("raw"), 10)
velocity = node.create_publisher(Twist, "cmd_vel", 10)
estimates = []
odometry = []
truth = []
commands = []


def seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def yaw(w, x, y, z):
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def observe_odometry(msg):
    pose = msg.pose.pose
    q = pose.orientation
    odometry.append([seconds(msg.header.stamp), pose.position.x, pose.position.y, yaw(q.w, q.x, q.y, q.z)])


node.create_subscription(Odometry, "motion_odometry", observe_odometry, qos_profile_sensor_data)


def estimate(m):
    latest["pose_msg"] = m
    p = m.pose.pose.position
    q = m.pose.pose.orientation
    estimates.append(
        [
            m.header.stamp.sec + m.header.stamp.nanosec / 1e9,
            p.x,
            p.y,
            math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
        ]
    )


node.create_subscription(PoseWithCovarianceStamped, "pose_with_covariance", estimate, 10)
prior_pub = node.create_publisher(PoseWithCovarianceStamped, "initialpose", 10)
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
            str(mport),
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
            str(Path(__file__).with_name("canonical_navigation.launch.py")),
            f"port:={port}",
            "team:=LocalizationProbe",
            "initial_beam:=[-2.0,0.0,0.0]",
        ],
        "policy",
    )
    with socket.create_connection(("127.0.0.1", mport), timeout=5) as monitor:
        send_packet(monitor, "(ball (pos 3 -2 0.1) (vel 0 0 0))")
        time.sleep(0.3)

    class LocalizationPoseBuffer(Buffer):
        def transform(self, request, frame):
            assert request.header.frame_id == "base_footprint" and frame == "map"
            estimate = PoseStamped()
            estimate.header = latest["pose_msg"].header
            estimate.pose = latest["pose_msg"].pose.pose
            return estimate

    controller = Controller(node, LocalizationPoseBuffer())
    goal = PoseStamped()
    goal.header.frame_id = "map"
    goal.pose.position.x = 1.0
    goal.pose.orientation.w = 1.0
    route = RosPath(header=goal.header, poses=[goal])
    start_clock = reset_time = after_goal = None
    estimate_seen = None
    end = time.monotonic() + 130
    while time.monotonic() < end and all(p.poll() is None for p in processes):
        rclpy.spin_once(node, timeout_sec=0.015)
        if "clock" not in latest:
            continue
        stamp = latest["clock"].clock
        now = stamp.sec + stamp.nanosec / 1e9
        if start_clock is None:
            start_clock = now
        elapsed = now - start_clock
        if elapsed >= 7 and reset_time is None and prior_pub.get_subscription_count() > 0:
            prior = PoseWithCovarianceStamped()
            prior.header.frame_id = "map"
            prior.header.stamp = stamp
            prior.pose.pose.position.x = -2.0
            prior.pose.pose.orientation.w = 1.0
            prior_pub.publish(prior)
            reset_time = now
        command = Twist()
        command.angular.x = 1.0
        if (
            elapsed >= 12
            and estimates
            and reset_time is not None
            and now - estimates[-1][0] < 0.4
            and after_goal is None
        ):
            t, x, y, heading = estimates[-1]
            if math.hypot(x - 1, y) <= 0.12:
                after_goal = now
            else:
                if estimate_seen != t:
                    estimate_seen = t
                    command, _ = controller.step(route)
                    commands.append(
                        [now, x, y, math.degrees(heading), command.linear.x, command.linear.y, command.angular.z]
                    )
                else:
                    command = controller.last_cmd_vel
        velocity.publish(command)
        if (after_goal is not None and now - after_goal >= 3) or elapsed >= 50:
            break
    (folder / "commands.json").write_text(json.dumps(commands))
    (folder / "truth.json").write_text(json.dumps(truth))
    (folder / "odometry.json").write_text(json.dumps(odometry))
    (folder / "localization.json").write_text(json.dumps(estimates))

    # Match odometry and localization to the simulator clock. Align odometry once
    # at the walk start so odom's arbitrary origin does not become a scale error.
    walk_start = start_clock + 12 if start_clock is not None else math.inf
    walk_truth = [row for row in truth if row[0] >= walk_start]
    stand_truth = [row for row in truth if walk_start - 4 <= row[0] < walk_start]
    times = [row[0] for row in truth]

    def match(rows):
        paired = []
        for row in rows:
            if row[0] < walk_start or not times:
                continue
            index = bisect_left(times, row[0])
            candidates = truth[max(0, index - 1) : index + 1]
            actual = min(candidates, key=lambda sample: abs(sample[0] - row[0]))
            if abs(actual[0] - row[0]) <= 0.035:
                paired.append((row, actual))
        return paired

    odom_pairs = match(odometry)
    localization_pairs = match(estimates)
    alignment = []
    if odom_pairs:
        origin, actual_origin = odom_pairs[0]
        rotation = actual_origin[4] - origin[3]
        cos_yaw, sin_yaw = math.cos(rotation), math.sin(rotation)
        for estimate, actual in odom_pairs:
            dx, dy = estimate[1] - origin[1], estimate[2] - origin[2]
            x = actual_origin[1] + cos_yaw * dx - sin_yaw * dy
            y = actual_origin[2] + sin_yaw * dx + cos_yaw * dy
            alignment.append([estimate[0], x, y, actual[1], actual[2], x - actual[1], y - actual[2]])
    (folder / "odometry_aligned.json").write_text(json.dumps(alignment))

    final = walk_truth[-1] if walk_truth else None
    stop_truth = [row for row in walk_truth if after_goal is not None and row[0] >= after_goal]
    goal_error = math.hypot(final[1] - 1.0, final[2]) if final else None
    stop_displacement = math.dist(stop_truth[0][1:3], stop_truth[-1][1:3]) if stop_truth else None
    last_localization = localization_pairs[-1] if localization_pairs else None
    report = dict(
        goal=[1.0, 0.0],
        estimated_arrival=after_goal is not None,
        goal_error=goal_error,
        nearest_goal_error=min((math.hypot(row[1] - 1.0, row[2]) for row in walk_truth), default=None),
        max_cross_track=max((abs(row[2]) for row in walk_truth), default=None),
        walk_seconds=(after_goal or final[0]) - walk_start if final else None,
        stand_max_tilt=max((row[5] for row in stand_truth), default=None),
        walk_max_tilt=max((row[5] for row in walk_truth), default=None),
        stop_displacement=stop_displacement,
        final_truth=final,
        final_localization=last_localization,
        odometry_pairs=len(alignment),
        final_odometry_aligned=alignment[-1] if alignment else None,
        counts=dict(counts),
        states=dict(states),
        controller_updates=len(commands),
        controller_max_forward=node.config.controller.max_vel_x,
        child_exits=[p.poll() for p in processes],
    )
    passed = bool(
        len(stand_truth) > 50
        and report["stand_max_tilt"] < 25
        and counts["hcm_commands"] > 100
        and counts["walk_goals"] > 100
        and goal_error is not None
        and goal_error <= 0.25
        and report["walk_max_tilt"] < 25
        and len(stop_truth) >= 100
        and stop_displacement <= 0.15
        and all(p.poll() is None for p in processes)
    )
    report["passed"] = passed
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
