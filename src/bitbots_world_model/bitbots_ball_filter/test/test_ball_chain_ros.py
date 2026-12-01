"""Run the actual ball filter against a controlled TF fixture, without robot motion."""

import importlib.util
import time
import unittest

HAS_ROS = importlib.util.find_spec("rclpy") is not None
if HAS_ROS:
    import rclpy
    from bitbots_ball_filter.ball_filter import BallFilter
    from geometry_msgs.msg import TransformStamped
    from rclpy.node import Node
    from sensor_msgs.msg import CameraInfo
    from soccer_vision_3d_msgs.msg import Ball, BallArray
    from tf2_ros import StaticTransformBroadcaster


@unittest.skipUnless(HAS_ROS, "Requires Linux Pixi environment and built ball-filter/TF packages")
class BallChainRosTest(unittest.TestCase):
    def setUp(self):
        rclpy.init(args=[])
        self.filter = BallFilter()
        self.peer = Node("ball_chain_test_tf")
        self.broadcaster = StaticTransformBroadcaster(self.peer)
        transform = TransformStamped()
        transform.header.stamp = self.peer.get_clock().now().to_msg()
        transform.header.frame_id = self.filter.config.filter.frame
        transform.child_frame_id = "ball_chain_fixture_optical"
        transform.transform.translation.x = 1.0
        transform.transform.translation.y = 2.0
        transform.transform.rotation.w = 1.0
        # This known fixture tests transform application, not the physical PiPlus camera calibration.
        self.broadcaster.sendTransform(transform)

    def tearDown(self):
        self.filter.destroy_node()
        self.peer.destroy_node()
        rclpy.shutdown()

    def measurement(self, frame="ball_chain_fixture_optical"):
        message = BallArray()
        message.header.frame_id = frame
        message.header.stamp = self.peer.get_clock().now().to_msg()
        ball = Ball()
        ball.center.z = 2.0
        message.balls.append(ball)
        return message

    def test_actual_filter_uses_tf_and_recovers_after_empty_frame(self):
        measurement = self.measurement()
        deadline = time.monotonic() + 5
        transformed = None
        while transformed is None and time.monotonic() < deadline:
            transformed = self.filter._get_transform(measurement.header, measurement.balls[0].center, timeout=0.05)
            time.sleep(0.02)
        self.assertIsNotNone(transformed, "The real TF buffer never received the fixture transform")
        self.filter.ball_callback(measurement)
        self.assertAlmostEqual(self.filter.ball_state_position[0], 1.0)
        self.assertAlmostEqual(self.filter.ball_state_position[1], 2.0)
        info = CameraInfo()
        info.header.frame_id = measurement.header.frame_id
        info.width, info.height = 640, 480
        info.k = [400.0, 0.0, 320.0, 0.0, 400.0, 240.0, 0.0, 0.0, 1.0]
        self.filter.camera_info_callback(info)
        self.assertTrue(self.filter.is_estimate_in_fov(measurement.header))
        before = self.filter.ball_state_covariance[0, 0]
        empty = BallArray()
        empty.header = measurement.header
        self.filter.ball_callback(empty)
        self.assertGreater(self.filter.ball_state_covariance[0, 0], before)
        self.filter.ball_callback(measurement)
        self.assertAlmostEqual(self.filter.ball_state_covariance[0, 0], before)
        self.assertAlmostEqual(self.filter.ball_state_position[1], 2.0)

    def test_missing_tf_never_replaces_estimate_with_camera_coordinates(self):
        self.filter.ball_callback(self.measurement("unknown_camera_frame"))
        self.assertEqual(list(self.filter.ball_state_position), [0.0, 0.0, 0.0])
        self.assertEqual(self.filter.ball_state_covariance[0, 0], 1000)

    def test_invalid_camera_info_disables_negative_observation(self):
        self.filter.camera_info_callback(CameraInfo())
        self.assertIsNone(self.filter.camera_info)
        self.assertFalse(self.filter.is_estimate_in_fov(self.measurement().header))
