import math
from time import monotonic

import numpy as np
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool

from bitbots_rl_motion.handlers import Handler


class CommandHandler(Handler):
    def __init__(self, node, *, timeout: float = 0.0, balance_on_game_stop: bool = False):
        if not math.isfinite(timeout) or timeout < 0:
            raise ValueError("cmd_vel_timeout must be finite and non-negative")
        self._node = node
        self._timeout = timeout
        self._received_at = 0.0
        self._cmd_vel: Twist | None = None
        self._balance_on_game_stop = balance_on_game_stop
        self._game_stopped = balance_on_game_stop
        self._cmd_vel_sub = self._node.create_subscription(Twist, "cmd_vel", self._cmd_vel_callback, 10)
        if balance_on_game_stop:
            self._node.create_subscription(Bool, "game_controller/stop_msg", self._game_stop_callback, 1)

    def get_command(self):
        if self._must_stop():
            return np.zeros(3, dtype=np.float32)
        assert self._cmd_vel is not None
        return np.array(
            [self._cmd_vel.linear.x, self._cmd_vel.linear.y, self._cmd_vel.angular.z],
            dtype=np.float32,
        )

    def get_command_with_stop(self):
        if self._must_stop():
            return np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float32)
        assert self._cmd_vel is not None
        return np.array(
            [
                self._cmd_vel.linear.x,
                self._cmd_vel.linear.y,
                self._cmd_vel.angular.z,
                float(self._cmd_vel.angular.x != 0.0),
            ],
            dtype=np.float32,
        )

    def get_stop_signal(self) -> bool:
        if self._must_stop():
            return True
        assert self._cmd_vel is not None
        return self._cmd_vel.angular.x != 0.0

    def has_data(self):
        return self._balance_on_game_stop or self._timeout > 0 or self._cmd_vel is not None

    def _must_stop(self) -> bool:
        # Use wall time so a paused simulation cannot keep a stale drive command before resuming.
        if self._game_stopped or (self._balance_on_game_stop and self._cmd_vel is None):
            return True
        return self._timeout > 0 and (self._cmd_vel is None or monotonic() - self._received_at >= self._timeout)

    def _game_stop_callback(self, msg: Bool):
        self._game_stopped = msg.data
        if msg.data:
            self._cmd_vel = None

    def _cmd_vel_callback(self, msg):
        if self._game_stopped:
            return
        if self._timeout > 0 and not all(
            math.isfinite(value) for value in (msg.linear.x, msg.linear.y, msg.angular.z, msg.angular.x)
        ):
            self._cmd_vel = None
            self._node.get_logger().warning("Ignoring non-finite cmd_vel and requesting stand", throttle_duration_sec=2.0)
            return
        self._cmd_vel = msg
        self._received_at = monotonic()
