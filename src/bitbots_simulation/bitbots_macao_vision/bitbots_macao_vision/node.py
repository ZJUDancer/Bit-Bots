"""Publish Macau See observations from the shared client's raw-perception topic."""

import json
import struct
import time
from collections import deque

import rclpy
from bitbots_mujoco_sim.rcssservermj_piplus import PIPLUS_LEFT_EYE_FRAME
from geometry_msgs.msg import PointStamped
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from soccer_vision_3d_msgs.msg import Ball, BallArray, MarkingArray, MarkingIntersection, Robot, RobotArray
from std_msgs.msg import Header, String
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener

from .mapping import convert


class VisionAdapter(Node):
    def __init__(self):
        super().__init__("macao_vision_adapter")
        self.declare_parameter("input_topic", "rcss/perception_raw")
        self.declare_parameter("frame_id", PIPLUS_LEFT_EYE_FRAME)
        self.declare_parameter("publish_sparse_line_cloud", False)
        self.declare_parameter("own_team", "")
        self.declare_parameter("line_cloud_frame", "base_footprint")
        self.declare_parameter("line_cloud_odom_frame", "")
        self.declare_parameter("ball_tracking_frame", "")
        self.pending_balls = deque(maxlen=15)
        self.create_timer(0.02, self.publish_tracked_balls)
        self.line_tf = Buffer(cache_time=Duration(seconds=3.0), node=self)
        self.line_listener = TransformListener(self.line_tf, self)
        self.pending_lines = deque(maxlen=10)
        self.create_timer(0.02, self.publish_line_cloud)
        topics = {
            "balls": (BallArray, "balls_relative"),
            "markings": (MarkingArray, "markings_relative"),
            "robots": (RobotArray, "robots_relative"),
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
        robots = RobotArray()
        robots.header = header
        for player in frame["players"]:
            points = [part["point"] for part in player["parts"]]
            if not points:
                continue
            robot = Robot()
            # The message permits a box around only the observed part. Do not
            # infer a full body size, ground contact, facing or posture.
            for axis in ("x", "y", "z"):
                low = min(point[axis] for point in points)
                high = max(point[axis] for point in points)
                setattr(robot.bb.center.position, axis, (low + high) / 2)
                setattr(robot.bb.size, axis, high - low)
            robot.bb.center.orientation.w = 1.0  # Axis-aligned observed bounds.
            robot.confidence.confidence = -1.0
            own_team = self.get_parameter("own_team").value
            if own_team and len(player["team"]) == 1:
                robot.attributes.team = 1 if player["team"][0] == own_team else 2
            if len(player["id"]) == 1 and player["id"][0].isdigit() and 1 <= int(player["id"][0]) <= 255:
                robot.attributes.player_number = int(player["id"][0])
            robots.robots.append(robot)
        # Construct every payload before publishing, so invalid data cannot produce a partial frame.
        point_sets = {
            "goals": [item["center"] for item in frame["goalpost_points"]],
            "players": [part["point"] for player in frame["players"] for part in player["parts"]],
            "penalty": [item["center"] for item in frame["penalty_points"]],
        }
        if self.get_parameter("publish_sparse_line_cloud").value:
            if len(self.pending_lines) == self.pending_lines.maxlen:
                self.get_logger().warning("Sparse line TF queue full; dropping oldest acquisition", throttle_duration_sec=2.0)
            self.pending_lines.append((time.monotonic(), header, [item["center"] for item in frame["intersections"]]))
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
        if self.get_parameter("ball_tracking_frame").value:
            self.pending_balls.append((time.monotonic(), balls))
        else:
            self.publishers_by_kind["balls"].publish(balls)
        self.publishers_by_kind["markings"].publish(markings)
        self.publishers_by_kind["robots"].publish(robots)
        for key, cloud in clouds.items():
            self.publishers_by_kind[key].publish(cloud)
        self.publishers_by_kind["observations"].publish(observed)
        self.visual_frames += 1

    def publish_tracked_balls(self):
        # The joint and IMU messages that drive odometry travel through other
        # nodes. Let their TF catch up without changing the acquisition stamp.
        target = self.get_parameter("ball_tracking_frame").value
        while self.pending_balls:
            received, balls = self.pending_balls[0]
            if not balls.balls or not target or self.line_tf.can_transform(
                target, balls.header.frame_id, Time.from_msg(balls.header.stamp)
            ):
                self.pending_balls.popleft()
                self.publishers_by_kind["balls"].publish(balls)
            elif time.monotonic() - received >= 0.5:
                self.pending_balls.popleft()
                self.get_logger().warning("Dropped ball frame waiting for acquisition-time TF", throttle_duration_sec=2.0)
            else:
                break

    def publish_line_cloud(self):
        # Native localization consumes planar robot-relative coordinates and
        # does not transform a PointCloud2 using its frame_id. Preserve the
        # acquisition time and wait for TF instead of relabeling camera points.
        while self.pending_lines:
            received, header, points = self.pending_lines[0]
            target = self.get_parameter("line_cloud_frame").value
            if not target:
                raise ValueError("line_cloud_frame must name the localization observation frame")
            stamp = Time.from_msg(header.stamp)
            odom = self.get_parameter("line_cloud_odom_frame").value
            camera_ready = self.line_tf.can_transform(target, header.frame_id, stamp)
            odom_ready = not odom or self.line_tf.can_transform(odom, target, stamp)
            if not (camera_ready and odom_ready):
                if time.monotonic() - received < 0.5:
                    return
                self.pending_lines.popleft()
                self.get_logger().warning("Dropped sparse line frame waiting for acquisition-time TF", throttle_duration_sec=2.0)
                continue
            try:
                transform = self.line_tf.lookup_transform(target, header.frame_id, stamp)
            except TransformException as error:
                self.get_logger().warning(f"Sparse line TF changed while processing: {error}", throttle_duration_sec=2.0)
                self.pending_lines.popleft()
                continue
            converted = []
            for point in points:
                stamped = PointStamped(header=header)
                stamped.point.x, stamped.point.y, stamped.point.z = (point[key] for key in ("x", "y", "z"))
                result = do_transform_point(stamped, transform).point
                converted.append({"x": result.x, "y": result.y, "z": result.z})
            output_header = Header(stamp=header.stamp, frame_id=target)
            self.publishers_by_kind["line_points"].publish(self.cloud(converted, output_header))
            self.pending_lines.popleft()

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
