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
from std_msgs.msg import Bool, String

from bitbots_macao_match.game_state import Identity, convert_game_state
from bitbots_macao_match.model_only_state import decode_model_only_state


class GameStateAdapter(Node):
    def __init__(self):
        super().__init__("macao_game_state")
        identity = {}
        for item in fields(Identity):
            identity[item.name] = self.declare_parameter(item.name, "" if item.type is str else -1).value
        self.identity = Identity(**identity)
        self.protocol = self.declare_parameter("server_protocol", "legacy").value
        if self.protocol not in {"legacy", "model-only"}:
            raise ValueError("server_protocol must be legacy or model-only")
        self.goalkeeper = self.declare_parameter("goalkeeper", 0).value
        self.timeout = self.declare_parameter("state_timeout", 1.0).value
        if not math.isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError("state_timeout must be finite and positive")
        self.publisher = self.create_publisher(GameState, "gamestate", 1)
        self.native_publisher = self.create_publisher(String, "rcss/native_game_state", 1)
        self.stop_publisher = self.create_publisher(Bool, "game_controller/stop_msg", 1)
        self.status = self.create_publisher(String, "rcss/game_state_status", 1)
        self.create_subscription(String, "rcss/perception_raw", self.on_raw, 5)
        self.last_message = None
        self.last_received = None
        self.failure = "Waiting for the first valid GS"
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.1, self.watchdog, clock=self.steady_clock)
        self.stop_publisher.publish(Bool(data=True))

    def on_raw(self, raw):
        try:
            if self.protocol == "model-only":
                native = decode_model_only_state(raw.data)
                if native is None:
                    return
                message = native.behavior_fields(self.identity)
                self.failure = None
                self.last_message = message
                self.last_received = time.monotonic()
                self.native_publisher.publish(String(data=json.dumps({"valid": True, **message})))
                self.stop_publisher.publish(Bool(data=message["stopped"]))
                return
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
        self.stop_publisher.publish(Bool(data=message.stopped))

    def publish_stopped(self):
        self.stop_publisher.publish(Bool(data=True))
        if self.protocol == "model-only":
            self.native_publisher.publish(String(data=json.dumps({"valid": False, "error": self.failure})))
            return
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
            stopped = self.last_message["stopped"] if self.protocol == "model-only" else self.last_message.stopped
            self.stop_publisher.publish(Bool(data=stopped))
        self.status.publish(
            String(
                data=json.dumps(
                    {
                        "valid": not stale and self.failure is None,
                        "age_wall_s": age,
                        "error": self.failure,
                        "stale_stop_override": self.last_message is not None and (stale or self.failure is not None),
                    }
                )
            )
        )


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
