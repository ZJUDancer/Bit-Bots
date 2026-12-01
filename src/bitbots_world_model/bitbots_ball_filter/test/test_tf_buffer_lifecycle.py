"""A real subprocess must survive buffer destruction and normal interpreter exit."""

import importlib.util
import subprocess
import sys
import textwrap

import pytest


@pytest.mark.skipif(importlib.util.find_spec("rclpy") is None, reason="Requires built Linux ROS and C++ TF buffer")
def test_destroying_one_buffer_keeps_the_other_alive_and_process_exits_cleanly():
    program = textwrap.dedent("""
        import gc
        import time
        import rclpy
        from bitbots_tf_buffer import Buffer
        from geometry_msgs.msg import TransformStamped
        from rclpy.duration import Duration
        from rclpy.node import Node
        from rclpy.time import Time
        from tf2_ros import StaticTransformBroadcaster

        rclpy.init()
        first_node = Node('lifecycle_first')
        second_node = Node('lifecycle_second')
        first = Buffer(Duration(seconds=4), first_node)
        second = Buffer(Duration(seconds=4), second_node)
        broadcaster = StaticTransformBroadcaster(second_node)
        message = TransformStamped()
        message.header.stamp = second_node.get_clock().now().to_msg()
        message.header.frame_id = 'lifecycle_parent'
        message.child_frame_id = 'lifecycle_child'
        message.transform.rotation.w = 1.0
        broadcaster.sendTransform(message)
        deadline = time.monotonic() + 8
        while not second.can_transform('lifecycle_parent', 'lifecycle_child', Time()):
            assert time.monotonic() < deadline, 'TF was never received'
            time.sleep(0.02)
        del first
        gc.collect()
        assert second.can_transform('lifecycle_parent', 'lifecycle_child', Time())
        first_node.destroy_node()
        second_node.destroy_node()
        rclpy.shutdown()
        del second
        gc.collect()
        print('TF_LIFECYCLE_CLEAN')
    """)
    result = subprocess.run([sys.executable, "-c", program], capture_output=True, text=True, timeout=25)
    assert result.returncode == 0, result.stdout + result.stderr
    assert "TF_LIFECYCLE_CLEAN" in result.stdout
