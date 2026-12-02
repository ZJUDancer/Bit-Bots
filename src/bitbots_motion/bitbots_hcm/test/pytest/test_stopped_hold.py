"""A stopped pose must remain fixed and fresh without inventing joint feedback."""

from types import SimpleNamespace
from typing import cast
from unittest.mock import Mock

from builtin_interfaces.msg import Time

from bitbots_hcm.hcm_dsd.actions.hold_position import HoldPosition
from bitbots_hcm.hcm_dsd.hcm_blackboard import HcmBlackboard


def action(joints):
    hold = HoldPosition.__new__(HoldPosition)
    hold.command = None
    hold.publisher = Mock()
    node = Mock()
    node.get_clock.return_value.now.return_value.to_msg.return_value = Time(sec=1)
    hold.blackboard = cast(HcmBlackboard, SimpleNamespace(current_joint_state=joints, node=node))
    return hold


def test_waits_for_real_feedback():
    hold = action(None)
    hold.perform()
    hold.publisher.publish.assert_not_called()
    assert hold.command is None


def test_holds_entry_pose_instead_of_chasing_moving_measurements():
    hold = action(SimpleNamespace(name=["head_yaw_joint"], position=[0.2]))
    hold.perform()
    assert list(hold.command.positions) == [0.2]
    hold.blackboard.current_joint_state.position = [0.4]
    hold.perform()
    assert list(hold.command.positions) == [0.2]
    assert hold.publisher.publish.call_count == 2


def test_rejects_nonfinite_feedback():
    hold = action(SimpleNamespace(name=["head_yaw_joint"], position=[float("nan")]))
    hold.perform()
    hold.publisher.publish.assert_not_called()
