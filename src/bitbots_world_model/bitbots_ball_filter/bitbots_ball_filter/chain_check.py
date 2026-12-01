"""Read-only diagnostic for the symbolic observations -> TF -> ball-filter chain."""

import json
import math
import time
from pathlib import Path

import rclpy
from bitbots_tf_buffer import Buffer
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo
from soccer_vision_3d_msgs.msg import BallArray
from tf2_geometry_msgs import PointStamped

from bitbots_ball_filter.visibility import validate_camera


class BallChainCheck(Node):
    def __init__(self):
        super().__init__("ball_chain_check")
        self.declare_parameter("ball_topic", "balls_relative")
        self.declare_parameter("filtered_topic", "ball_position_relative_filtered")
        self.declare_parameter("camera_info_topic", "/zed/zed_node/rgb/camera_info")
        self.declare_parameter("target_frame", "odom")
        self.declare_parameter("duration", 30.0)
        self.declare_parameter("report_path", "")
        self.buffer = Buffer(Duration(seconds=4), self)
        self.started = time.monotonic()
        self.done = False
        self.counts = {
            key: 0
            for key in (
                "visual_frames",
                "empty_frames",
                "observed_balls",
                "tf_success",
                "tf_failure",
                "filtered_messages",
            )
        }
        self.last_visual = None
        self.last_filter = None
        self.last_nonempty = None
        self.camera = "not_received"
        self.tf_error = None
        self.observation = None
        self.filtered = None
        self.create_subscription(
            BallArray, self.get_parameter("ball_topic").value, self.on_balls, qos_profile_sensor_data
        )
        self.create_subscription(
            PoseWithCovarianceStamped,
            self.get_parameter("filtered_topic").value,
            self.on_filtered,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            CameraInfo, self.get_parameter("camera_info_topic").value, self.on_camera, qos_profile_sensor_data
        )
        self.create_timer(2.0, self.report)

    @staticmethod
    def stamp(header):
        return header.stamp.sec + header.stamp.nanosec / 1e9

    def on_camera(self, message):
        try:
            validate_camera(message.width, message.height, message.k, message.header.frame_id)
            self.camera = "valid_calibration_received"
        except ValueError as error:
            self.camera = f"invalid_calibration: {error}"

    def on_balls(self, message):
        self.last_visual = time.monotonic()
        self.counts["visual_frames"] += 1
        self.counts["observed_balls"] += len(message.balls)
        if not message.balls:
            self.counts["empty_frames"] += 1
            return
        self.last_nonempty = self.last_visual
        point = PointStamped()
        point.header, point.point = message.header, message.balls[0].center
        target = self.get_parameter("target_frame").value
        try:
            # The separate C++ listener receives TF. Never block the diagnostic callback waiting for it.
            transformed = self.buffer.transform(point, target, timeout=Duration())
        except Exception as error:
            self.counts["tf_failure"] += 1
            self.tf_error = f"{type(error).__name__}: {error}"
            self.observation = None
            return
        self.counts["tf_success"] += 1
        self.tf_error = None
        self.observation = {
            "stamp": self.stamp(message.header),
            "frame": target,
            "point": [transformed.point.x, transformed.point.y, transformed.point.z],
        }

    def on_filtered(self, message):
        self.last_filter = time.monotonic()
        self.counts["filtered_messages"] += 1
        point = message.pose.pose.position
        self.filtered = {
            "stamp": self.stamp(message.header),
            "frame": message.header.frame_id,
            "point": [point.x, point.y, point.z],
            "xy_variance": [message.pose.covariance[0], message.pose.covariance[7]],
        }

    def snapshot(self):
        now = time.monotonic()

        def age(value):
            return None if value is None else now - value

        residual = None
        if self.observation is not None and self.filtered is not None:
            same_frame = self.observation["frame"] == self.filtered["frame"]
            time_gap = abs(self.observation["stamp"] - self.filtered["stamp"])
            if same_frame and time_gap <= 0.2 and age(self.last_nonempty) < 1 and age(self.last_filter) < 1:
                residual = math.hypot(*(self.observation["point"][i] - self.filtered["point"][i] for i in (0, 1)))
        return {
            "counts": self.counts,
            "visual_age_wall_s": age(self.last_visual),
            "nonempty_observation_age_wall_s": age(self.last_nonempty),
            "filter_age_wall_s": age(self.last_filter),
            "camera_info": self.camera,
            "last_tf_error": self.tf_error,
            "last_transformed_observation": self.observation,
            "last_filtered_output": self.filtered,
            "recent_xy_residual_m": residual,
            "interpretation": "Message receipt and small residual do not prove filter consumption or localization accuracy. Check scenarios in README.ball_chain.md.",
        }

    def report(self):
        result = self.snapshot()
        self.get_logger().info(json.dumps(result, allow_nan=False))
        path = self.get_parameter("report_path").value
        if path:
            Path(path).write_text(json.dumps(result, indent=2, allow_nan=False), encoding="utf8")
        duration = self.get_parameter("duration").value
        if duration > 0 and time.monotonic() - self.started >= duration:
            self.done = True


def main(args=None):
    rclpy.init(args=args)
    node = BallChainCheck()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node.report()
        node.destroy_node()
        rclpy.try_shutdown()
