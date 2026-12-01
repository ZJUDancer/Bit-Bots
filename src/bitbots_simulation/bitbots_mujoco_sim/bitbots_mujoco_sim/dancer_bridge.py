"""Bridge single-PiPlus Dancer perceptions and joint control to Bit-Bots ROS."""

import re
import socket
from threading import Lock, Thread

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException, ShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState
from std_msgs.msg import String

from bitbots_msgs.msg import JointCommand
from bitbots_mujoco_sim.camera import CAMERA_HEIGHT, CAMERA_WIDTH
from bitbots_mujoco_sim.dancer_protocol import (
    JOINT_NAMES,
    SHOULDER_PITCH_TURNS,
    Perception,
    RGBDFrame,
    joint_action_parts,
    parse_perception,
    parse_rgbd,
    receive_frame,
    send_frame,
)

COMMAND_QUEUE_DEPTH = 8


class DancerBridge(Node):
    def __init__(self):
        super().__init__("dancer_bridge")
        self.host = self.declare_parameter("host", "127.0.0.1").value
        self.port = self.declare_parameter("port", 60000).value
        self.team = self.declare_parameter("team", "BitBots").value
        self.player = self.declare_parameter("player", 1).value
        self.imu_frame = self.declare_parameter("imu_frame", "imu_frame").value
        self.clock_publisher = self.create_publisher(Clock, "/clock", 1)
        self.joint_publisher = self.create_publisher(JointState, "joint_states", 1)
        self.imu_publisher = self.create_publisher(Imu, "imu/data", 1)

        self.enable_symbolic_vision = self.declare_parameter("enable_symbolic_vision", False).value
        self.raw_perception_publisher = (
            self.create_publisher(String, "rcss/perception_raw", 1) if self.enable_symbolic_vision else None
        )
        self.enable_rgbd = self.declare_parameter("enable_rgbd", False).value
        self.camera_frame = self.declare_parameter("camera_optical_frame", "dancer_camera_optical_frame").value
        if self.enable_rgbd:
            self.rgb_publisher = self.create_publisher(Image, "zed/zed_node/rgb/image_rect_color", 1)
            self.depth_publisher = self.create_publisher(Image, "zed/zed_node/depth/depth_registered", 1)
            self.camera_info_publisher = self.create_publisher(CameraInfo, "zed/zed_node/rgb/camera_info", 1)

        self.pending_actions: dict[str, bytes] = {}
        self.command_lock = Lock()
        self.enable_head_yaw_control = self.declare_parameter("enable_head_yaw_control", False).value
        self.enable_leg_control = self.declare_parameter("enable_leg_control", False).value
        self.enable_upper_body_control = self.declare_parameter("enable_upper_body_control", False).value
        self.animation_joint_publisher = (
            self.create_publisher(JointState, "dancer/animation_joint_states", 1)
            if self.enable_upper_body_control
            else None
        )
        if self.enable_head_yaw_control or self.enable_leg_control or self.enable_upper_body_control:
            self.create_subscription(JointCommand, "joint_command", self.receive_joint_command, COMMAND_QUEUE_DEPTH)

    def receive_joint_command(self, command: JointCommand) -> None:
        try:
            actions = joint_action_parts(
                command.joint_names,
                command.positions,
                command.kp,
                command.kd,
                head_yaw=self.enable_head_yaw_control,
                legs=self.enable_leg_control,
                upper_body=self.enable_upper_body_control,
            )
        except ValueError as error:
            self.get_logger().warning(f"Dropped Dancer command: {error}", throttle_duration_sec=2.0)
            return
        with self.command_lock:
            self.pending_actions.update(actions)

    def publish_perception(self, perception: Perception) -> None:
        clock = Clock()
        clock.clock.sec = perception.sec
        clock.clock.nanosec = perception.nanosec
        stamp = clock.clock
        joints = JointState(name=JOINT_NAMES, position=perception.position, velocity=perception.velocity)
        joints.header.stamp = stamp
        joints.effort = perception.effort

        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = self.imu_frame
        imu.orientation.w, imu.orientation.x, imu.orientation.y, imu.orientation.z = perception.orientation
        imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = perception.angular_velocity
        imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = perception.linear_acceleration

        self.clock_publisher.publish(clock)
        self.joint_publisher.publish(joints)
        if self.animation_joint_publisher is not None:
            # Start the shoulder splines on the same continuous branch as PiPlus walkready.
            joints.position = [
                value + SHOULDER_PITCH_TURNS.get(name, 0.0)
                for name, value in zip(JOINT_NAMES, perception.position, strict=True)
            ]
            self.animation_joint_publisher.publish(joints)
        self.imu_publisher.publish(imu)

    def publish_rgbd(self, frame: RGBDFrame) -> None:
        if (frame.width, frame.height) != (CAMERA_WIDTH, CAMERA_HEIGHT):
            raise ValueError(
                f"Dancer RGB-D resolution {frame.width}x{frame.height} differs from "
                f"Bit-Bots camera resolution {CAMERA_WIDTH}x{CAMERA_HEIGHT}"
            )
        rgb = Image(height=frame.height, width=frame.width, encoding="rgb8", step=3 * frame.width, data=frame.rgb)
        rgb.header.frame_id = self.camera_frame
        rgb.header.stamp.sec = frame.sec
        rgb.header.stamp.nanosec = frame.nanosec
        depth_values = np.frombuffer(frame.depth, dtype="<u2").astype("<f4")
        depth_values[depth_values == 0] = np.nan
        depth_values *= frame.depth_scale
        depth = Image(
            header=rgb.header,
            height=frame.height,
            width=frame.width,
            encoding="32FC1",
            step=4 * frame.width,
            data=depth_values.tobytes(),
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
        self.camera_info_publisher.publish(info)
        self.rgb_publisher.publish(rgb)
        self.depth_publisher.publish(depth)

    def run(self) -> None:
        if not self.host or not 1 <= self.port <= 65535:
            raise ValueError("Dancer requires a nonempty host and a valid TCP port")
        if not re.fullmatch(r"[A-Za-z0-9_-]+", self.team) or self.player < 1:
            raise ValueError("Dancer requires a team token and a positive player number")

        self.get_logger().info(f"Connecting PiPlus {self.team}/{self.player} to {self.host}:{self.port}")
        with socket.create_connection((self.host, self.port), timeout=5.0) as connection:
            # Send small control frames without waiting for an acknowledgement of the previous frame.
            connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            send_frame(connection, f"(init PiPlus {self.team} {self.player})".encode("ascii"))
            request_rgbd = b"(rgbd 1 rgb 1)" if self.enable_rgbd else b""
            while rclpy.ok():
                payload = receive_frame(connection)
                if payload.startswith(b"RGBD"):
                    # A binary frame can remain after a rejected text perception.
                    self.get_logger().warning("Dropped unannounced Dancer RGB-D frame", throttle_duration_sec=2.0)
                    continue
                try:
                    perception = parse_perception(payload)
                except ValueError as error:
                    self.get_logger().warning(f"Dropped Dancer perception: {error}", throttle_duration_sec=2.0)
                else:
                    self.publish_perception(perception)
                    if self.raw_perception_publisher is not None:
                        self.raw_perception_publisher.publish(String(data=payload.decode("utf-8")))
                    for announcement in perception.rgbd:
                        image_payload = receive_frame(connection)
                        if not self.enable_rgbd:
                            continue
                        try:
                            frame = parse_rgbd(image_payload)
                            if (frame.name, frame.frame) != announcement:
                                raise ValueError("Dancer RGB-D payload does not match its announcement")
                            self.publish_rgbd(frame)
                        except ValueError as error:
                            self.get_logger().warning(f"Dropped Dancer RGB-D frame: {error}", throttle_duration_sec=2.0)
                # Take one batch of the newest per-motor targets without blocking ROS callbacks during socket I/O.
                with self.command_lock:
                    actions = b"".join(self.pending_actions.values())
                    self.pending_actions.clear()
                send_frame(connection, request_rgbd + actions + b"(syn)")
                request_rgbd = b""


def spin_commands(executor: SingleThreadedExecutor) -> None:
    try:
        executor.spin()
    except (ExternalShutdownException, ShutdownException):
        pass


def main(args=None):
    rclpy.init(args=args)
    bridge = DancerBridge()
    executor = SingleThreadedExecutor()
    executor.add_node(bridge)
    command_thread = Thread(target=spin_commands, args=(executor,), name="dancer_ros_commands")
    command_thread.start()
    try:
        bridge.run()
    except (OSError, ValueError) as error:
        if rclpy.ok():
            bridge.get_logger().error(str(error))
            return 1
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        command_thread.join()
        bridge.destroy_node()
        rclpy.try_shutdown()
    return 0
