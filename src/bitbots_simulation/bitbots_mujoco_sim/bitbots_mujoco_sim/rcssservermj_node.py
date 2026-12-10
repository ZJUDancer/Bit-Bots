"""ROS 2 motion interface for a PiPlus agent on RCSSServerMJ."""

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
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.logging import get_logger
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState
from std_msgs.msg import String

from bitbots_msgs.msg import JointCommand
from bitbots_mujoco_sim.rcssservermj_piplus import (
    JOINTS,
    PIPLUS_LEFT_EYE_FRAME,
    PIPLUS_RGBD_SENSOR,
    MotorCommands,
    joint_feedback,
    model_joints,
)
from bitbots_mujoco_sim.rcssservermj_protocol import (
    MAX_RGBD_FRAME_BYTES,
    MAX_TEXT_FRAME_BYTES,
    RGBD_MAGIC,
    MotionPerception,
    ProtocolError,
    RgbdFrame,
    ServerRejectedError,
    decode_perception,
    init_message,
    initial_beam_message,
    model_only_team_side,
    parse_motion_perception,
    parse_rgbd,
    receive_payload,
    rgbd_announcements,
    send_packet,
)


def _native_gains() -> dict[str, tuple[float, float]]:
    model_path = Path(get_package_share_directory("bitbots_mujoco_sim")) / "xml" / "pi_plus.xml"
    # The parsed actuator spec already contains the inherited position gains.
    # Building a physics model here would load every mesh separately in every client.
    spec = mujoco.MjSpec.from_file(str(model_path))
    gains = {}
    for joint in JOINTS:
        actuator = spec.actuator(joint.name.removesuffix("_joint"))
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
        self.startup_socket_timeout = (
            self.declare_parameter("startup_socket_timeout", 30.0).get_parameter_value().double_value
        )
        command_timeout = self.declare_parameter("command_timeout", 0.25).get_parameter_value().double_value
        self.startup_hold_timeout = (
            self.declare_parameter("startup_hold_timeout", 0.0).get_parameter_value().double_value
        )
        # Server torso sensors are attached to the free-root site, corresponding to base_link.
        self.imu_frame = self.declare_parameter("imu_frame", "base_link").get_parameter_value().string_value
        publish_clock = self.declare_parameter("publish_clock", True).get_parameter_value().bool_value
        if not self.host or not 1 <= self.port <= 65535:
            raise ValueError("host and port must specify a valid server endpoint")
        if not math.isfinite(self.socket_timeout) or self.socket_timeout <= 0:
            raise ValueError("socket_timeout must be a finite positive duration")
        if not math.isfinite(self.startup_socket_timeout) or self.startup_socket_timeout <= 0:
            raise ValueError("startup_socket_timeout must be a finite positive duration")
        if not math.isfinite(self.startup_hold_timeout) or self.startup_hold_timeout < 0:
            raise ValueError("startup_hold_timeout must be a finite non-negative duration")
        if not self.imu_frame:
            raise ValueError("imu_frame must name the robot's IMU frame")
        self.server_model = self.declare_parameter("server_model", "BitBotsPiPlus").value
        self._enable_rgbd = self.declare_parameter("enable_rgbd", False).get_parameter_value().bool_value
        self._model_joints = model_joints(self.server_model, enable_rgbd=self._enable_rgbd)
        self._init = init_message(team, player, self.server_model)
        self.team = team
        self.initial_beam = self.declare_parameter("initial_beam", [], ParameterDescriptor(dynamic_typing=True)).value
        if self.initial_beam and (
            len(self.initial_beam) != 3 or not all(math.isfinite(value) for value in self.initial_beam)
        ):
            raise ValueError("initial_beam must be empty or contain finite x, y and yaw in degrees")
        if self.server_model == "BitBotsPiPlus" and self.startup_hold_timeout > 0 and not self.initial_beam:
            raise ValueError(
                "BitBotsPiPlus startup pose hold requires an explicit initial_beam; spawn refs are not a reset pose"
            )
        self._commands = MotorCommands(_native_gains(), command_timeout, self._model_joints)
        self._command_lock = Lock()
        self._connection_lock = Lock()
        self._connection = None

        clock_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._clock_publisher = self.create_publisher(Clock, "/clock", clock_qos) if publish_clock else None
        self._placement = self.create_publisher(
            PoseStamped, "rcss/initial_placement_request", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        ) if self.initial_beam and self.server_model == "BitBotsPiPlus" else None
        self._joints = self.create_publisher(JointState, "joint_states", 1)
        self._imu = self.create_publisher(Imu, "imu/data", 1)
        symbolic_vision = self.declare_parameter("enable_symbolic_vision", False).value
        # The game-state adapter also reads this topic in RGB-D mode.
        self._raw_perceptions = (
            self.create_publisher(String, "rcss/perception_raw", 5) if symbolic_vision or self._enable_rgbd else None
        )
        if self._enable_rgbd:
            self._rgb_image = self.create_publisher(Image, "zed/zed_node/rgb/image_rect_color", 1)
            self._depth_image = self.create_publisher(Image, "zed/zed_node/depth/depth_registered", 1)
            self._camera_info = self.create_publisher(CameraInfo, "zed/zed_node/rgb/camera_info", 1)
        self.create_subscription(JointCommand, "joint_command", self._on_command, 10)

    def _on_command(self, command: JointCommand) -> None:
        try:
            with self._command_lock:
                self._commands.update(command.joint_names, command.positions, command.kp, command.kd, time.monotonic())
        except ValueError as exc:
            self.get_logger().warning(f"Dropped joint_command: {exc}", throttle_duration_sec=2.0)

    def _send_reply(self, connection: socket.socket, *, valid_feedback: bool, subscription: str = "") -> None:
        now = time.monotonic()
        with self._command_lock:
            reply = self._commands.reply(now, valid_feedback=valid_feedback)
            startup_hold_expired = self._commands.startup_hold_expired(now)
        send_packet(connection, subscription + reply)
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
        self._imu.publish(imu)

    def _publish_rgbd(self, frame: RgbdFrame) -> None:
        rgb = Image(height=frame.height, width=frame.width, encoding="rgb8", step=3 * frame.width, data=frame.rgb)
        rgb.header.stamp = Time(nanoseconds=frame.time_ns).to_msg()
        rgb.header.frame_id = PIPLUS_LEFT_EYE_FRAME
        depth_metres = np.frombuffer(frame.depth, dtype="<u2").astype("<f4")
        depth_metres[depth_metres == 0] = np.nan
        depth_metres *= frame.depth_scale
        depth = Image(
            header=rgb.header,
            height=frame.height,
            width=frame.width,
            encoding="32FC1",
            step=4 * frame.width,
            data=depth_metres.tobytes(),
        )
        fx, fy, cx, cy = frame.intrinsics
        info = CameraInfo(
            header=rgb.header,
            height=frame.height,
            width=frame.width,
            distortion_model="plumb_bob",
            d=[0.0] * 5,
            k=[fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0],
            r=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            p=[fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0],
        )
        self._camera_info.publish(info)
        self._rgb_image.publish(rgb)
        self._depth_image.publish(depth)

    def run(self, stopping: Event) -> None:
        """Exchange one action packet per server frame on the network thread."""
        self.get_logger().info(f"Connecting to RCSSServerMJ at {self.host}:{self.port} with {self._init}")
        last_sample_ns = None
        invalid_since = None
        placement_sent = False
        placement_side = None
        pending_rgbd: set[tuple[str, int]] = set()
        last_image_at = None
        next_subscription = "(rgbd 1 rgb 1)" if self._enable_rgbd else ""
        max_frame_bytes = MAX_RGBD_FRAME_BYTES if self._enable_rgbd else MAX_TEXT_FRAME_BYTES
        with socket.create_connection((self.host, self.port), timeout=self.socket_timeout) as connection:
            with self._connection_lock:
                self._connection = connection
            connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            # Initial model attachment and RGB-D scene preparation can span many normal cycles.
            connection.settimeout(self.startup_socket_timeout)
            send_packet(connection, self._init)
            while not stopping.is_set() and rclpy.ok():
                payload = receive_payload(connection, max_frame_bytes)
                if stopping.is_set() or not rclpy.ok():
                    break
                if self._enable_rgbd and payload.startswith(RGBD_MAGIC):
                    try:
                        frame = parse_rgbd(payload)
                        key = (frame.name, frame.frame_id)
                        if frame.name != PIPLUS_RGBD_SENSOR:
                            raise ProtocolError(
                                f"expected PiPlus left-eye camera {PIPLUS_RGBD_SENSOR!r}, got {frame.name!r}"
                            )
                        if key not in pending_rgbd:
                            raise ProtocolError(f"unannounced RGB-D frame {key}")
                        pending_rgbd.remove(key)
                        self._publish_rgbd(frame)
                        last_image_at = time.monotonic()
                    except ProtocolError as exc:
                        self.get_logger().warning(f"Dropped RGB-D frame: {exc}", throttle_duration_sec=2.0)
                    continue
                pending_rgbd.clear()
                subscription, next_subscription = next_subscription, ""
                if subscription:
                    last_image_at = time.monotonic()
                try:
                    packet = decode_perception(payload)
                    sample = parse_motion_perception(packet)
                    positions, velocities, efforts = joint_feedback(sample, self._model_joints)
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
                        feedback_timeout = self.startup_socket_timeout
                    else:
                        self.get_logger().warning(f"Dropped PiPlus feedback: {exc}", throttle_duration_sec=2.0)
                        feedback_timeout = self.socket_timeout
                    self._send_reply(connection, valid_feedback=False, subscription=subscription)
                    if now - invalid_since >= feedback_timeout:
                        raise ProtocolError(f"server did not provide complete PiPlus feedback: {exc}") from exc
                    continue

                invalid_since = None
                time_reversed = last_sample_ns is not None and sample.time_ns < last_sample_ns
                if last_sample_ns is None:
                    connection.settimeout(self.socket_timeout)
                    if self.initial_beam and not placement_sent:
                        placement = initial_beam_message(
                            packet, self.initial_beam, team=self.team, server_model=self.server_model
                        )
                        # Placement resets joints. This sample describes the pre-placement
                        # pose: never publish or hold it, and send only one reply this cycle.
                        send_packet(connection, subscription + placement + "(syn)")
                        placement_sent = True
                        if self._placement is not None:
                            placement_side = model_only_team_side(packet, self.team)
                        self.get_logger().info(
                            "Sent Initial placement; waiting for post-placement joint and IMU feedback"
                        )
                        continue
                    self.get_logger().info("Received PiPlus joint and IMU feedback")
                    if self._placement is not None and placement_side is not None:
                        x, y, yaw_deg = self.initial_beam
                        sign = 1 if placement_side == 0 else -1
                        half_heading = (math.radians(yaw_deg) + placement_side * math.pi) / 2
                        pose = PoseStamped()
                        pose.header.frame_id = "map"
                        pose.header.stamp = Time(nanoseconds=sample.time_ns).to_msg()
                        pose.pose.position.x, pose.pose.position.y = sign * x, sign * y
                        pose.pose.orientation.z = math.sin(half_heading)
                        pose.pose.orientation.w = math.cos(half_heading)
                        self._placement.publish(pose)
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
                if self._enable_rgbd and not time_reversed:
                    try:
                        pending_rgbd = rgbd_announcements(packet)
                    except ProtocolError as exc:
                        self.get_logger().warning(f"Dropped RGB-D announcement: {exc}", throttle_duration_sec=2.0)
                    if last_image_at is not None and time.monotonic() - last_image_at >= self.socket_timeout:
                        self.get_logger().warning(
                            "Waiting for RGB-D frames. Confirm the server started with --rgbd and has a PiPlus camera.",
                            throttle_duration_sec=2.0,
                        )
                self._publish(sample, positions, velocities, efforts)
                if self._raw_perceptions is not None:
                    # Forward the same complete packet and timestamp; vision owns no second TCP connection.
                    self._raw_perceptions.publish(String(data=packet))
                self._send_reply(connection, valid_feedback=not time_reversed, subscription=subscription)

    def interrupt_connection(self):
        """Unblock a pending TCP receive before joining the network worker."""
        with self._connection_lock:
            if self._connection is not None:
                try:
                    self._connection.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass  # Already closed by the peer or by the run context.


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
                node.interrupt_connection()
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
