"""Cross-package checks for one complete PiPlus packet consumed by motion and vision."""

import importlib.util
import unittest

from bitbots_macao_vision.mapping import convert

HAS_MOTION = importlib.util.find_spec("bitbots_mujoco_sim") is not None
if HAS_MOTION:
    from bitbots_mujoco_sim.rcssservermj_piplus import JOINTS, joint_feedback
    from bitbots_mujoco_sim.rcssservermj_protocol import parse_motion_perception


@unittest.skipUnless(HAS_MOTION, "Requires the motion package from the joint integration workspace")
class PiPlusInteropTest(unittest.TestCase):
    def packet(self, see):
        joints = "".join(f"(HJ (n {joint.sensor})(ax 0)(vx 0)(tau 0.5))" for joint in JOINTS)
        return (
            "(time (now 12.34))(quat (n torso_quat)(q 1 0 0 0))"
            "(GYR (n torso_gyro)(rt 0 0 0))(ACC (n torso_acc)(a 0 0 9.81))"
            + joints
            + "(HJ (n q_tj1)(ax 0)(vx 0)(tau 0))"
            + see
        )

    def test_same_packet_same_timestamp_without_sensor_loss(self):
        packet = self.packet("(See (B (pol 2 0 0))(T (pol 3 20 -5))(G (pol 5 0 10)))")
        motion = parse_motion_perception(packet)
        visual = convert(packet)
        self.assertEqual(round(visual["sim_time"] * 1e9), motion.time_ns)
        self.assertEqual(len(joint_feedback(motion)[0]), len(JOINTS))
        self.assertEqual(len(visual["balls"]), 1)
        self.assertEqual(len(visual["intersections"]), 1)
        self.assertAlmostEqual(visual["balls"][0]["center"]["z"], 2)
        self.assertNotIn("joints", visual)

    def test_motion_only_packet_is_not_an_empty_visual_frame(self):
        packet = self.packet("")
        self.assertIsNotNone(parse_motion_perception(packet))
        self.assertFalse(convert(packet)["has_see"])

    def test_empty_see_keeps_motion_feedback(self):
        packet = self.packet("(See)")
        self.assertEqual(len(joint_feedback(parse_motion_perception(packet))[0]), len(JOINTS))
        visual = convert(packet)
        self.assertTrue(visual["has_see"])
        self.assertEqual(visual["balls"], [])

    def test_bad_visual_feature_does_not_corrupt_motion_or_other_features(self):
        packet = self.packet("(See (B (pol nan 0 0))(B (pol 2 0 0)))")
        self.assertIsNotNone(parse_motion_perception(packet))
        visual = convert(packet)
        self.assertEqual(len(visual["balls"]), 1)
        self.assertEqual(len(visual["issues"]), 1)
