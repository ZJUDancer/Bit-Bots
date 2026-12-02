"""Keep the measured upright pose while game-controller motion is inhibited."""

import math

from bitbots_msgs.msg import JointCommand

from bitbots_hcm.hcm_dsd.actions import AbstractHCMActionElement


class HoldPosition(AbstractHCMActionElement):
    def __init__(self, blackboard, dsd, parameters):
        super().__init__(blackboard, dsd, parameters)
        self.command = None
        self.publisher = self.blackboard.node.create_publisher(JointCommand, "joint_command", 1)

    def perform(self, reevaluate=False):
        if self.command is None:
            joints = self.blackboard.current_joint_state
            if joints is None or not joints.name or len(joints.name) != len(joints.position):
                self.blackboard.node.get_logger().warning(
                    "Waiting for joint feedback before holding stopped pose", throttle_duration_sec=2.0
                )
                return
            if not all(math.isfinite(position) for position in joints.position):
                self.blackboard.node.get_logger().error("Cannot hold a non-finite stopped pose")
                return
            self.command = JointCommand(joint_names=list(joints.name), positions=list(joints.position))
        self.command.header.stamp = self.blackboard.node.get_clock().now().to_msg()
        self.publisher.publish(self.command)
