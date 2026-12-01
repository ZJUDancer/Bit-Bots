"""ROS 2 motion interface for a PiPlus agent on RCSSServerMJ."""

import copy
import math
import socket
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from threading import Event, Lock

import mujoco
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.logging import get_logger
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import String

from bitbots_msgs.msg import JointCommand
from bitbots_mujoco_sim.rcssservermj_piplus import JOINTS, SHOULDER_PITCH_TURNS, MotorCommands, joint_feedback
from bitbots_mujoco_sim.rcssservermj_protocol import (
    MotionPerception,
    ProtocolError,
    ServerRejectedError,
    init_message,
    parse_motion_perception,
    receive_packet,
    send_packet,
)


def _native_gains() -> dict[str, tuple[float, float]]:
    model_path = Path(get_package_share_directory("bitbots_mujoco_sim")) / "xml" / "pi_plus.xml"
    model = mujoco.MjModel.from_xml_path(str(model_path))
    gains = {}
    for joint in JOINTS:
        actuator = model.actuator(joint.name.removesuffix("_joint"))
        gains[joint.name] = (float(actuator.gainprm[0]), -float(actuator.biasprm[2]))
    return gains


class RcssServerMotion(Node):
    def __init__(self) -> None:
        super().__init__("rcssservermj_motion")
        self.host = self.declare_parameter("host", "127.0.0.1").get_parameter_value().string_value
        self.port = self.declare_parameter("port", 60000).get_parameter_value().integer_value
        team = self.declare_parameter("team", "BitBots").get_parameter_value().string_value
        player = self.declare_parameter("player_number", 1).get_parameter_value().integer_value
        self.socket_timeout = self.declare_parameter("socket_timeout", 5.0).get_parameter_value().double_value
        command_timeout = self.declare_parameter("command_timeout", 0.25).get_parameter_value().double_value
        self.startup_hold_timeout = (
            self.declare_parameter("startup_hold_timeout", 0.0).get_parameter_value().double_value
        )
        # Server torso sensors are attached to the free-root site, corresponding to base_link.
        self.imu_frame = self.declare_parameter("imu_frame", "base_link").get_parameter_value().string_value
        publish_clock = self.declare_parameter("publish_clock", True).get_parameter_value().bool_value
        waist_kp = self.declare_parameter("waist_kp", 30.0).get_parameter_value().double_value
        waist_kd = self.declare_parameter("waist_kd", 0.6).get_parameter_value().double_value
        if not self.host or not 1 <= self.port <= 65535:
            raise ValueError("host and port must specify a valid server endpoint")
        if not math.isfinite(self.socket_timeout) or self.socket_timeout <= 0:
            raise ValueError("socket_timeout must be a finite positive duration")
        if not math.isfinite(self.startup_hold_timeout) or self.startup_hold_timeout < 0:
            raise ValueError("startup_hold_timeout must be a finite non-negative duration")
        if not self.imu_frame:
            raise ValueError("imu_frame must name the robot's IMU frame")
        self._init = init_message(team, player)
        self._commands = MotorCommands(_native_gains(), command_timeout, (waist_kp, waist_kd))
        self._command_lock = Lock()

        clock_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._clock_publisher = self.create_publisher(Clock, "/clock", clock_qos) if publish_clock else None
        self._joints = self.create_publisher(JointState, "joint_states", 1)
        animation_feedback = self.declare_parameter("publish_animation_feedback", False).value
        self._animation_joints = (
            self.create_publisher(JointState, "rcss/animation_joint_states", 1) if animation_feedback else None
        )
        self._imu = self.create_publisher(Imu, "imu/data", 1)
        symbolic_vision = self.declare_parameter("enable_symbolic_vision", False).value
        self._raw_perceptions = self.create_publisher(String, "rcss/perception_raw", 5) if symbolic_vision else None
        self.create_subscription(JointCommand, "joint_command", self._on_command, 10)

    def _on_command(self, command: JointCommand) -> None:
        try:
            with self._command_lock:
                self._commands.update(command.joint_names, command.positions, command.kp, command.kd, time.monotonic())
        except ValueError as exc:
            self.get_logger().warning(f"Dropped joint_command: {exc}", throttle_duration_sec=2.0)

    def _send_reply(self, connection: socket.socket, *, valid_feedback: bool) -> None:
        now = time.monotonic()
        with self._command_lock:
            reply = self._commands.reply(now, valid_feedback=valid_feedback)
            startup_hold_expired = self._commands.startup_hold_expired(now)
        send_packet(connection, reply)
        if startup_hold_expired:
            raise ProtocolError("no joint_command received during startup pose hold. Check the HCM and animation logs.")

    def _publish(
        self, sample: MotionPerception, positions: list[float], velocities: list[float], efforts: list[float]
    ) -> None:
        stamp = Time(nanoseconds=sample.time_ns).to_msg()
        joints = JointState()
        joints.header.stamp = stamp
        joints.name = [joint.name for joint in JOINTS]
        joints.position = positions
        joints.velocity = velocities
        joints.effort = efforts
        # Native policies ignore the additional joint by name; TF must use its
        # actual feedback even while the controller requests a neutral waist.
        waist_position, waist_velocity = sample.joints["q_tj1"]
        joints.name.append("waist_yaw_joint")
        joints.position.append(math.radians(waist_position))
        joints.velocity.append(math.radians(waist_velocity))
        if efforts and "q_tj1" in sample.joint_efforts:
            joints.effort.append(sample.joint_efforts["q_tj1"])
        else:
            joints.effort = []
        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = self.imu_frame
        orientation = np.array(sample.orientation_wxyz)
        mujoco.mju_normalize4(orientation)
        imu.orientation.w, imu.orientation.x, imu.orientation.y, imu.orientation.z = map(float, orientation)
        imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = map(math.radians, sample.gyro)
        imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = sample.acceleration
        if self._clock_publisher is not None:
            self._clock_publisher.publish(Clock(clock=stamp))
        self._joints.publish(joints)
        if self._animation_joints is not None:
            animation = copy.deepcopy(joints)
            animation.position = [
                value + SHOULDER_PITCH_TURNS.get(name, 0.0)
                for name, value in zip(joints.name, joints.position, strict=True)
            ]
            self._animation_joints.publish(animation)
        self._imu.publish(imu)

    def run(self, stopping: Event) -> None:
        """Exchange one action packet per server frame on the network thread."""
        self.get_logger().info(f"Connecting to RCSSServerMJ at {self.host}:{self.port} with {self._init}")
        last_sample_ns = None
        invalid_since = None
        with socket.create_connection((self.host, self.port), timeout=self.socket_timeout) as connection:
            connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            send_packet(connection, self._init)
            while not stopping.is_set() and rclpy.ok():
                packet = receive_packet(connection)
                if stopping.is_set() or not rclpy.ok():
                    break
                try:
                    sample = parse_motion_perception(packet)
                    positions, velocities, efforts = joint_feedback(sample)
                except ServerRejectedError:
                    raise
                except ProtocolError as exc:
                    now = time.monotonic()
                    if invalid_since is None:
                        invalid_since = now
                    if last_sample_ns is None:
                        self.get_logger().info(
                            f"Waiting for complete PiPlus feedback: {exc}", throttle_duration_sec=2.0
                        )
                    else:
                        self.get_logger().warning(f"Dropped PiPlus feedback: {exc}", throttle_duration_sec=2.0)
                    self._send_reply(connection, valid_feedback=False)
                    if now - invalid_since >= self.socket_timeout:
                        raise ProtocolError(f"server did not provide complete PiPlus feedback: {exc}") from exc
                    continue

                invalid_since = None
                time_reversed = last_sample_ns is not None and sample.time_ns < last_sample_ns
                if last_sample_ns is None:
                    self.get_logger().info("Received PiPlus joint and IMU feedback")
                    if self.startup_hold_timeout > 0:
                        with self._command_lock:
                            holding = self._commands.hold_initial_pose(
                                positions, time.monotonic(), self.startup_hold_timeout
                            )
                        if holding:
                            self.get_logger().info("Holding first PiPlus pose until the HCM sends joint_command")
                elif time_reversed:
                    self.get_logger().warning("Server clock went backwards. Releasing previous motor targets.")
                last_sample_ns = sample.time_ns
                self._publish(sample, positions, velocities, efforts)
                if self._raw_perceptions is not None:
                    # Forward the same complete packet and timestamp; vision owns no second TCP connection.
                    self._raw_perceptions.publish(String(data=packet))
                self._send_reply(connection, valid_feedback=not time_reversed)


def main(args=None) -> int:
    rclpy.init(args=args)
    executor = SingleThreadedExecutor()
    node = None
    try:
        node = RcssServerMotion()
        executor.add_node(node)
        stopping = Event()
        with ThreadPoolExecutor(max_workers=1) as worker:
            network = worker.submit(node.run, stopping)
            try:
                while rclpy.ok() and not network.done():
                    executor.spin_once(timeout_sec=0.1)
            finally:
                stopping.set()
            network.result()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (OSError, ValueError) as exc:
        if rclpy.ok():
            get_logger("rcssservermj_motion").error(f"RCSSServerMJ motion adapter stopped: {exc}")
            return 1
    finally:
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    return 0
