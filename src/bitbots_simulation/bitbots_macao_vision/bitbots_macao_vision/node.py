"""Publish Macau See observations from the shared client's raw-perception topic."""

import json
import struct
import time

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from soccer_vision_3d_msgs.msg import Ball, BallArray, MarkingArray, MarkingIntersection
from std_msgs.msg import Header, String

from .mapping import convert


class VisionAdapter(Node):
    def __init__(self):
        super().__init__("macao_vision_adapter")
        self.declare_parameter("input_topic", "rcss/perception_raw")
        self.declare_parameter("frame_id", "rcss_camera_optical")
        self.declare_parameter("publish_sparse_line_cloud", False)
        topics = {
            "balls": (BallArray, "balls_relative"),
            "markings": (MarkingArray, "markings_relative"),
            "line_points": (PointCloud2, "line_mask_relative_pc"),
            "goals": (PointCloud2, "rcss/goalpost_points"),
            "players": (PointCloud2, "rcss/player_marker_points"),
            "penalty": (PointCloud2, "rcss/penalty_points"),
            "observations": (String, "rcss/visual_observations"),
            "status": (String, "rcss/vision_status"),
        }
        self.publishers_by_kind = {key: self.create_publisher(kind, topic, 5) for key, (kind, topic) in topics.items()}
        self.cycles = 0
        self.visual_frames = 0
        self.last_error = None
        self.last_frame_stamp = None
        self.input_age_clock = None
        self.create_subscription(String, self.get_parameter("input_topic").value, self.receive_perception, 10)
        self.create_timer(2.0, self.report)
        self.get_logger().info(
            "Waiting for the shared client. No TCP connection, clock, TF or motor commands are owned here."
        )

    def receive_perception(self, message):
        try:
            frame = convert(message.data)
            if frame["sim_time"] is None or frame["sim_time"] < 0:
                raise ValueError("Missing or negative simulation timestamp")
            name = self.get_parameter("frame_id").value
            if not name or name.startswith("/"):
                raise ValueError("frame_id must be a nonempty ROS frame without a leading slash")
            frame["frame_id"] = name
            ns = round(frame["sim_time"] * 1_000_000_000)
            if ns // 1_000_000_000 > 2**31 - 1:
                raise ValueError("Simulation timestamp exceeds ROS Time range")
            header = Header()
            header.stamp.sec, header.stamp.nanosec = divmod(ns, 1_000_000_000)
            header.frame_id = name
            self.cycles += 1
            self.last_frame_stamp = frame["sim_time"]
            self.input_age_clock = time.monotonic()
            self.last_error = None
            if frame["issues"]:
                self.get_logger().warning("Dropped malformed fields: " + "; ".join(frame["issues"]))
            if not frame["has_see"]:
                return
            self.publish_visual(frame, header)
        except (ValueError, TypeError, IndexError, OverflowError) as error:
            self.last_error = str(error)
            self.get_logger().error(f"Dropping invalid visual update: {error}")

    @staticmethod
    def cloud(points, header):
        message = PointCloud2()
        message.header = header
        message.height, message.width = 1, len(points)
        message.fields = [
            PointField(name=name, offset=index * 4, datatype=PointField.FLOAT32, count=1)
            for index, name in enumerate(("x", "y", "z"))
        ]
        message.point_step = 12
        message.row_step = message.width * message.point_step
        message.is_bigendian = False
        message.is_dense = True
        message.data = b"".join(struct.pack("<fff", *(point[key] for key in ("x", "y", "z"))) for point in points)
        return message

    def publish_visual(self, frame, header):
        balls = BallArray()
        balls.header = header
        for item in frame["balls"]:
            ball = Ball()
            ball.center.x, ball.center.y, ball.center.z = (item["center"][key] for key in ("x", "y", "z"))
            ball.confidence.confidence = -1.0
            balls.balls.append(ball)
        markings = MarkingArray()
        markings.header = header
        for item in frame["intersections"]:
            intersection = MarkingIntersection()
            intersection.center.x, intersection.center.y, intersection.center.z = (
                item["center"][key] for key in ("x", "y", "z")
            )
            intersection.num_rays = item["num_rays"]
            intersection.rays = []
            intersection.confidence.confidence = -1.0
            markings.intersections.append(intersection)
        # Construct every payload before publishing, so invalid data cannot produce a partial frame.
        point_sets = {
            "goals": [item["center"] for item in frame["goalpost_points"]],
            "players": [part["point"] for player in frame["players"] for part in player["parts"]],
            "penalty": [item["center"] for item in frame["penalty_points"]],
        }
        if self.get_parameter("publish_sparse_line_cloud").value:
            point_sets["line_points"] = [item["center"] for item in frame["intersections"]]
        clouds = {key: self.cloud(points, header) for key, points in point_sets.items()}
        observed = String()
        observed.data = json.dumps(
            {
                key: frame[key]
                for key in (
                    "sim_time",
                    "frame_id",
                    "balls",
                    "intersections",
                    "goalpost_points",
                    "players",
                    "penalty_points",
                    "unsupported",
                    "availability",
                    "issues",
                )
            },
            allow_nan=False,
        )
        self.publishers_by_kind["balls"].publish(balls)
        self.publishers_by_kind["markings"].publish(markings)
        for key, cloud in clouds.items():
            self.publishers_by_kind[key].publish(cloud)
        self.publishers_by_kind["observations"].publish(observed)
        self.visual_frames += 1

    def report(self):
        age = None if self.input_age_clock is None else time.monotonic() - self.input_age_clock
        status = String()
        status.data = json.dumps(
            {
                "input_topic": self.get_parameter("input_topic").value,
                "input_age_wall_seconds": age,
                "cycles": self.cycles,
                "visual_frames": self.visual_frames,
                "last_sim_time": self.last_frame_stamp,
                "last_error": self.last_error,
                "sparse_line_cloud_enabled": self.get_parameter("publish_sparse_line_cloud").value,
                "tf_to_robot_base": "required_from_shared_robot_model",
            }
        )
        self.publishers_by_kind["status"].publish(status)
        if age is None or age > 5:
            self.get_logger().warning("Waiting for fresh raw perceptions from the shared client")


def main(args=None):
    rclpy.init(args=args)
    node = VisionAdapter()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while rclpy.ok():
            executor.spin_once(timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
