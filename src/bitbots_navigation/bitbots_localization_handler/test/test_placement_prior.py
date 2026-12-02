"""Use rule-defined placement priors without returning a robot to its spawn pose."""

from typing import cast
from unittest.mock import Mock

import pytest
from bitbots_localization.srv import ResetFilter
from bitbots_localization_handler.localization_dsd.actions.initialize import InitSide
from bitbots_localization_handler.localization_dsd.localization_blackboard import LocalizationBlackboard


@pytest.mark.parametrize("state,mode,expected", [
    (0, ResetFilter.Request.POSE, [-2.0, 0.0, 0.0]),
    (1, ResetFilter.Request.POSE, [-2.0, 0.0, 0.0]),
    (3, ResetFilter.Request.POSE, [-6.0, 4.0, -1.5]),
])
def test_start_and_penalty_return_have_different_priors(state, mode, expected):
    element = InitSide.__new__(InitSide)
    blackboard = Mock()
    blackboard.initial_pose = [-2.0, 0.0, 0.0]
    blackboard.penalty_return_pose = [-6.0, 4.0, -1.5]
    blackboard.gamestate.get_main_state.return_value = state
    element.blackboard = cast(LocalizationBlackboard, blackboard)
    element.do_not_reevaluate = Mock()
    element.pop = Mock()
    element.perform()
    request = blackboard.reset_filter_proxy.call_async.call_args.args[0]
    assert request.init_mode == mode
    assert [request.x, request.y, request.angle] == expected
