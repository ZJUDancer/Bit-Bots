from typing import Optional

from bitbots_msgs.msg import RobotControlState
from bitbots_rl_motion.handlers import Handler

WALKABLE_STATES = (
    RobotControlState.CONTROLLABLE,
    RobotControlState.WALKING,
)

KICKABLE_STATES = (
    RobotControlState.CONTROLLABLE,
    RobotControlState.KICKING,
)

# States during which the getup (standup) policy should produce motor goals.
GETUP_STATES = (RobotControlState.GETTING_UP,)


class RobotStateHandler(Handler):
    def __init__(self, node):
        self._node = node
        self._robot_state: Optional[int] = None
        self.fall_count = 0
        self._node.create_subscription(RobotControlState, "robot_state", self._callback, 1)

    def _callback(self, msg: RobotControlState):
        if msg.state in (RobotControlState.FALLING, RobotControlState.FALLEN, RobotControlState.GETTING_UP):
            self.fall_count += 1
        self._robot_state = msg.state

    def has_data(self):
        return self._robot_state is not None

    def is_walkable(self):
        return self._robot_state in WALKABLE_STATES

    def is_kickable(self):
        return self._robot_state in KICKABLE_STATES

    def is_kicking(self):
        return self._robot_state == RobotControlState.KICKING

    def is_getup(self):
        return self._robot_state in GETUP_STATES
