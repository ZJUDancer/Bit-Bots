"""Exercise the shared-client topic and generated ROS messages without a simulator."""

import importlib.util
import json
import struct
import time
import unittest

HAS_ROS = all(importlib.util.find_spec(name) is not None for name in ("rclpy", "soccer_vision_3d_msgs"))

if HAS_ROS:
    import rclpy
    from bitbots_macao_vision.node import VisionAdapter
    from geometry_msgs.msg import TransformStamped
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from sensor_msgs.msg import PointCloud2
    from soccer_vision_3d_msgs.msg import BallArray, MarkingArray, RobotArray
    from std_msgs.msg import String


@unittest.skipUnless(HAS_ROS, "Requires the project's Linux ROS 2 environment and built visual messages")
class SharedClientPipelineTest(unittest.TestCase):
    def setUp(self):
        rclpy.init(args=["--ros-args", "-r", "__ns:=/macao_visual_test"])
        self.adapter = VisionAdapter()
        self.peer = Node("shared_client_test_peer")
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.adapter)
        self.executor.add_node(self.peer)
        self.balls, self.markings, self.observations = [], [], []
        self.robots = []
        self.peer.create_subscription(BallArray, "balls_relative", self.balls.append, 5)
        self.peer.create_subscription(MarkingArray, "markings_relative", self.markings.append, 5)
        self.peer.create_subscription(String, "rcss/visual_observations", self.observations.append, 5)
        self.peer.create_subscription(RobotArray, "robots_relative", self.robots.append, 5)
        self.raw = self.peer.create_publisher(String, "rcss/perception_raw", 10)
        self.wait_until(lambda: self.raw.get_subscription_count() > 0)

    def wait_until(self, condition, timeout=5):
        deadline = time.monotonic() + timeout
        while not condition() and time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.02)
        self.assertTrue(condition(), "ROS messages were not received before the timeout")

    def send(self, text):
        message = String()
        message.data = text
        self.raw.publish(message)

    def tearDown(self):
        self.executor.shutdown()
        self.adapter.destroy_node()
        self.peer.destroy_node()
        rclpy.shutdown()

    def test_upstream_client_to_real_visual_messages(self):
        self.send("(time (now 1.25))(See (B (pol 2 0 0))(T (pol 3 0 0))(G (pol 5 0 0)))")
        self.wait_until(lambda: bool(self.balls and self.markings and self.observations))
        ball = self.balls[-1]
        self.assertEqual(ball.header.stamp.sec, 1)
        self.assertEqual(ball.header.stamp.nanosec, 250_000_000)
        self.assertEqual(ball.header.frame_id, "dancer_camera_optical_frame")
        self.assertAlmostEqual(ball.balls[0].center.z, 2)
        self.assertEqual(self.markings[-1].intersections[0].num_rays, 3)
        self.assertEqual(self.markings[-1].intersections[0].rays, [])
        self.assertFalse(self.markings[-1].segments)
        visual = json.loads(self.observations[-1].data)
        self.assertIsNone(visual["goalpost_points"][0]["bbox"])
        self.assertFalse(self.adapter.get_parameter("publish_sparse_line_cloud").value)
        self.assertNotIn(
            "/clock",
            [
                name
                for name, _ in self.adapter.get_publisher_names_and_types_by_node(
                    self.adapter.get_name(), self.adapter.get_namespace()
                )
            ],
        )

    def test_non_visual_cycle_does_not_erase_previous_detections(self):
        self.send("(time (now 1))(See (B (pol 2 0 0)))")
        self.wait_until(lambda: len(self.balls) == 1)
        self.send("(time (now 1.02))(HJ (n q_hj1)(ax 0)(vx 0))")
        self.wait_until(lambda: self.adapter.cycles == 2)
        self.assertEqual(self.adapter.visual_frames, 1)
        self.send("(time (now 1.04))(See)")
        self.wait_until(lambda: len(self.balls) == 2)
        self.assertEqual(self.balls[-1].balls, [])

    def test_unstamped_update_is_rejected(self):
        self.send("(See (B (pol 2 0 0)))")
        self.wait_until(lambda: self.adapter.last_error is not None)
        self.assertEqual(self.adapter.visual_frames, 0)
        self.assertEqual(self.balls, [])

    def test_robot_bounds_contain_only_observed_markers(self):
        self.send("(time (now 1))(See (P (team Rival)(id 3)(head (pol 2 0 0))(foot (pol 3 0 0))))")
        self.wait_until(lambda: bool(self.robots))
        robot = self.robots[-1].robots[0]
        self.assertAlmostEqual(robot.bb.center.position.z, 2.5)
        self.assertAlmostEqual(robot.bb.size.z, 1.0)
        self.assertEqual(robot.bb.size.x, 0.0)
        self.assertEqual(robot.attributes.player_number, 3)
        self.assertEqual(robot.attributes.team, 0)
        self.assertEqual(robot.attributes.state, 0)
        self.assertEqual(robot.confidence.confidence, -1.0)

    def test_ball_observation_waits_for_acquisition_time_tf(self):
        self.adapter.set_parameters([Parameter("ball_tracking_frame", value="odom")])
        self.send("(time (now 1.25))(See (B (pol 2 0 0)))")
        self.wait_until(lambda: len(self.adapter.pending_balls) == 1)
        self.assertEqual(self.balls, [])

        transform = TransformStamped()
        transform.header.stamp.sec = 1
        transform.header.stamp.nanosec = 250_000_000
        transform.header.frame_id = "odom"
        transform.child_frame_id = "dancer_camera_optical_frame"
        transform.transform.rotation.w = 1.0
        self.adapter.line_tf.set_transform(transform, "test_fixture")

        self.wait_until(lambda: len(self.balls) == 1)
        self.assertEqual(self.balls[0].header.stamp, transform.header.stamp)
        self.assertEqual(self.balls[0].header.frame_id, transform.child_frame_id)

    def test_sparse_cloud_waits_for_odometry_at_acquisition_time(self):
        self.adapter.set_parameters([
            Parameter("publish_sparse_line_cloud", value=True),
            Parameter("line_cloud_odom_frame", value="odom"),
        ])
        camera = TransformStamped()
        camera.header.frame_id = "base_footprint"
        camera.child_frame_id = "dancer_camera_optical_frame"
        camera.transform.rotation.w = 1.0
        self.adapter.line_tf.set_transform_static(camera, "test_fixture")

        clouds = []
        self.peer.create_subscription(PointCloud2, "line_mask_relative_pc", clouds.append, 5)
        self.send("(time (now 1.25))(See (T (pol 2 0 0)))")
        self.wait_until(lambda: bool(self.adapter.pending_lines))
        self.adapter.publish_line_cloud()
        self.assertEqual(len(self.adapter.pending_lines), 1)
        self.assertEqual(clouds, [])

        odom = TransformStamped()
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_footprint"
        odom.header.stamp.sec = 1
        odom.header.stamp.nanosec = 250_000_000
        odom.transform.rotation.w = 1.0
        self.adapter.line_tf.set_transform(odom, "test_fixture")

        self.wait_until(lambda: bool(clouds))
        self.assertEqual(clouds[0].header.frame_id, "base_footprint")
        self.assertEqual(clouds[0].header.stamp, odom.header.stamp)

    def test_expired_sparse_cloud_is_dropped_without_extrapolation(self):
        self.adapter.set_parameters([
            Parameter("publish_sparse_line_cloud", value=True),
            Parameter("line_cloud_odom_frame", value="odom"),
        ])
        self.send("(time (now 2.0))(See (T (pol 2 0 0)))")
        self.wait_until(lambda: bool(self.adapter.pending_lines))
        _, header, points = self.adapter.pending_lines[0]
        self.adapter.pending_lines[0] = (time.monotonic() - 0.51, header, points)
        self.adapter.publish_line_cloud()
        self.assertEqual(len(self.adapter.pending_lines), 0)

    def test_sparse_localization_cloud_is_transformed_not_relabelled(self):
        self.adapter.set_parameters([Parameter("publish_sparse_line_cloud", value=True)])
        transform = TransformStamped()
        transform.header.frame_id = "base_footprint"
        transform.child_frame_id = "dancer_camera_optical_frame"
        transform.transform.rotation.w = 1.0
        transform.transform.translation.x = 1.0
        transform.transform.translation.y = 2.0
        transform.transform.translation.z = 3.0
        self.adapter.line_tf.set_transform_static(transform, "test_fixture")
        clouds = []
        self.peer.create_subscription(PointCloud2, "line_mask_relative_pc", clouds.append, 5)
        self.send("(time (now 1.25))(See (T (pol 2 0 0)))")
        self.wait_until(lambda: bool(clouds))
        self.assertEqual(clouds[-1].header.frame_id, "base_footprint")
        self.assertEqual(clouds[-1].header.stamp.sec, 1)
        self.assertEqual(clouds[-1].header.stamp.nanosec, 250_000_000)
        self.assertEqual(struct.unpack("<fff", bytes(clouds[-1].data)), (1.0, 2.0, 5.0))
