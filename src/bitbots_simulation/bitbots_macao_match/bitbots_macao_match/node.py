"""GS subscriber; never creates a simulator connection or motor publisher."""

import copy
import json
import math
import time
from dataclasses import fields

import rclpy
from game_controller_hsl_interfaces.msg import GameState
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from std_msgs.msg import Bool, Int8, String

from bitbots_mujoco_sim.rcssservermj_protocol import ProtocolError, model_only_team_side

from bitbots_macao_match.game_state import Identity, convert_game_state


class GameStateAdapter(Node):
    def __init__(self):
        super().__init__("macao_game_state")
        identity = {}
        for item in fields(Identity):
            identity[item.name] = self.declare_parameter(item.name, "" if item.type is str else -1).value
        self.identity = Identity(**identity)
        self.goalkeeper = self.declare_parameter("goalkeeper", 0).value
        self.timeout = self.declare_parameter("state_timeout", 1.0).value
        if not math.isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError("state_timeout must be finite and positive")
        self.publisher = self.create_publisher(GameState, "gamestate", 1)
        self.stop_publisher = self.create_publisher(Bool, "game_controller/stop_msg", 1)
        self.field_side = self.create_publisher(Int8, "rcss/team_side", 1)
        self.status = self.create_publisher(String, "rcss/game_state_status", 1)
        self.create_subscription(String, "rcss/perception_raw", self.on_raw, 5)
        self.last_message = None
        self.last_motion_stop = True
        self.last_received = None
        self.failure = "Waiting for the first valid GS"
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.1, self.watchdog, clock=self.steady_clock)
        self.stop_publisher.publish(Bool(data=True))

    def on_raw(self, raw):
        try:
            converted = convert_game_state(raw.data, self.identity, self.goalkeeper)
            if converted is None:
                return
            stamp, values = converted
            message = GameState()
            stamp_ns = round(stamp * 1e9)
            message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
            for key, value in values.items():
                setattr(message, key, value)
        except (ValueError, TypeError, OverflowError) as exc:
            self.failure = str(exc)
            self.publish_stopped()
            self.get_logger().error(f"Rejected GS: {exc}", throttle_duration_sec=2.0)
            return
        self.failure = None
        self.last_message = message
        self.last_received = time.monotonic()
        self.publisher.publish(message)
        try:
            side = model_only_team_side(raw.data, self.identity.team)
        except ProtocolError:
            side = None  # legacy GS carries no tl/tr metadata
        self.last_motion_stop = self.motion_stopped(message) if side is not None else message.stopped
        self.stop_publisher.publish(Bool(data=self.last_motion_stop))
        if side is not None:
            self.field_side.publish(Int8(data=side))

    @staticmethod
    def motion_stopped(message):
        return message.stopped or message.penalized or message.main_state in (
            GameState.STATE_INITIAL, GameState.STATE_SET, GameState.STATE_FINISHED
        )

    def publish_stopped(self):
        self.stop_publisher.publish(Bool(data=True))
        if self.last_message is not None:
            message = copy.deepcopy(self.last_message)
            # Retain the last real timestamp; this is a conservative stale-state override.
            message.stopped = True
            self.publisher.publish(message)

    def watchdog(self):
        age = None if self.last_received is None else time.monotonic() - self.last_received
        stale = age is None or age > self.timeout
        if stale or self.failure:
            self.publish_stopped()
            self.get_logger().warning(
                f"Game state unavailable: {self.failure or 'GS timed out'}", throttle_duration_sec=2.0
            )
        else:
            self.stop_publisher.publish(Bool(data=self.last_motion_stop))
        self.status.publish(String(data=json.dumps({
            "valid": not stale and self.failure is None,
            "age_wall_s": age, "error": self.failure,
            "stale_stop_override": self.last_message is not None and (stale or self.failure is not None),
        })))


def main(args=None):
    rclpy.init(args=args)
    node = GameStateAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
