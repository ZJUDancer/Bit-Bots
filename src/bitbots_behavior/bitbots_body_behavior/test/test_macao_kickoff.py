"""Defenders must obey server release even if a noisy ball estimate moved."""

from unittest.mock import Mock
from typing import cast

import pytest
from bitbots_blackboard.body_blackboard import BodyBlackboard
from bitbots_body_behavior.behavior_dsd.decisions.kick_off_time_up import KickOffTimeUp


@pytest.mark.parametrize("has_kick,owner,expected", [(True, 6, "YES"), (False, 7, "NO_NORMAL"),
                                                    (False, 255, "YES")])
def test_authoritative_restart_release(has_kick, owner, expected):
    decision = KickOffTimeUp.__new__(KickOffTimeUp)
    blackboard = Mock()
    blackboard.config = {"authoritative_kickoff_release": True}
    blackboard.gamestate.has_kick.return_value = has_kick
    blackboard.gamestate.get_kicking_team.return_value = owner
    decision.blackboard = cast(BodyBlackboard, blackboard)
    decision.publish_debug_data = Mock()
    assert decision.perform() == expected
    blackboard.world_model.get_ball_position_xy.assert_not_called()
