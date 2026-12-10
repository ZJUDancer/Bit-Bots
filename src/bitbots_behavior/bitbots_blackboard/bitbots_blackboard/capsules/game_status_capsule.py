import json
import math
import time
from types import SimpleNamespace

from bitbots_utils.utils import get_parameters_from_other_node
from builtin_interfaces.msg import Time as TimeMsg
from game_controller_hsl_interfaces.msg import GameState
from rclpy.clock import Clock, ClockType
from rclpy.time import Time
from std_msgs.msg import Bool, String

from bitbots_blackboard.capsules import AbstractBlackboardCapsule


class GameStatusCapsule(AbstractBlackboardCapsule):
    """Provides information about the current game state."""

    def __init__(self, node, blackboard=None):
        super().__init__(node, blackboard)
        self.team_id: int = get_parameters_from_other_node(self._node, "parameter_blackboard", ["team_id"])["team_id"]
        self.own_id: int = get_parameters_from_other_node(self._node, "parameter_blackboard", ["bot_id"])["bot_id"]
        self.gamestate = GameState()
        self.last_update: float = 0.0
        self.unpenalized_time: float = 0.0
        self.last_penalty_was_in_place: bool = False
        self.last_goal_from_us_time = -86400.0
        self.last_goal_time = -86400.0
        self.free_kick_kickoff_team: bool | None = None
        self.game_controller_stop: bool = False
        self.last_timestep_whistle_detected: Time | None = None
        # publish stopped msg for hcm
        self.stop_pub = node.create_publisher(Bool, "game_controller/stop_msg", 1)
        # last kicking team
        self.last_kicking_team: int | None = None
        if not node.has_parameter("macao_native_state"):
            node.declare_parameter("macao_native_state", False)
        self.native_state = node.get_parameter("macao_native_state").value
        self.native_mode = None
        self.native_valid = False
        self.native_received = None
        if self.native_state:
            self.game_controller_stop = True
            self.gamestate.stopped = True
            node.create_subscription(String, "rcss/native_game_state", self.native_state_callback, 1)
            self.native_watchdog_clock = Clock(clock_type=ClockType.STEADY_TIME)
            node.create_timer(0.1, self.native_watchdog, clock=self.native_watchdog_clock)

    def get_main_state(self) -> int:
        # Init, ready, set, playing, finished
        return self.gamestate.main_state

    def get_game_phase(self) -> int | None:
        # Timeout, Normal, Extratime, Penaltyshoot
        if self.native_state:
            return None  # The baseline wire does not expose the match phase.
        return self.gamestate.game_phase

    def get_native_play_mode(self):
        return self.native_mode if self.native_state and self.native_valid else None

    def get_set_play(self) -> int:
        # None, Direct Freekick, Indirect Freekick, Penalty, Throw in, Goalkick, Cornerkick,
        return self.gamestate.set_play

    def get_kicking_team(self) -> int:
        # Team ID, wer in set Play den Ball hat
        return self.gamestate.kicking_team

    def has_kick(self) -> bool:
        # vegelcih mit eigener Teamnummer
        return self.gamestate.kicking_team == self.team_id

    def was_last_kicking_team(self) -> bool:
        return self.last_kicking_team == self.team_id

    def is_stopped(self) -> bool:
        return self.gamestate.stopped

    def has_penalty_kick(self) -> bool:
        return (
            self.gamestate.set_play == GameState.SET_PLAY_PENALTY_KICK and self.gamestate.kicking_team == self.team_id
        )

    def get_own_score(self) -> int:
        return self.gamestate.own_score

    def get_rival_score(self) -> int:
        return self.gamestate.rival_score

    def get_seconds_since_own_goal(self) -> float:
        return self._node.get_clock().now().nanoseconds / 1e9 - self.last_goal_from_us_time

    def get_seconds_since_any_goal(self) -> float:
        return self._node.get_clock().now().nanoseconds / 1e9 - self.last_goal_time

    def get_seconds_remaining(self) -> float:
        if self.native_state:
            raise RuntimeError("Baseline GS does not expose seconds remaining")
        # Time from the message minus time passed since receiving it
        return max(
            self.gamestate.seconds_remaining - (self._node.get_clock().now().nanoseconds / 1e9 - self.last_update), 0.0
        )

    def get_secondary_seconds_remaining(self) -> float:
        """Seconds remaining for things like kickoff"""
        if self.native_state:
            raise RuntimeError("Baseline GS requires authoritative kickoff release, not an estimated timer")
        # Time from the message minus time passed since receiving it
        return max(
            self.gamestate.secondary_time - (self._node.get_clock().now().nanoseconds / 1e9 - self.last_update),
            0.0,
        )

    def get_seconds_since_unpenalized(self) -> float:
        return self._node.get_clock().now().nanoseconds / 1e9 - self.unpenalized_time

    def get_is_penalized(self) -> bool:
        return self.gamestate.penalized

    def get_is_penalized_in_place(self) -> bool:
        return self.gamestate.penalized_in_place

    def get_last_penalty_was_in_place(self) -> bool:
        return self.last_penalty_was_in_place

    def received_gamestate(self) -> bool:
        if self.native_state:
            return self.native_valid
        return self.last_update != 0.0

    def get_team_id(self) -> int:
        return self.team_id

    def get_own_id(self) -> int:
        return self.own_id

    def gamestate_callback(self, gamestate_msg: GameState) -> None:
        if self.native_state:
            return  # Never let a legacy publisher override the selected authority.
        self._update_state(gamestate_msg)

    def native_state_callback(self, msg: String) -> None:
        try:
            values = json.loads(msg.data)
            if values.get("valid") is not True:
                raise ValueError("Native state unavailable or timed out")
            required = (
                "stamp",
                "play_mode",
                "main_state",
                "set_play",
                "kicking_team",
                "own_score",
                "rival_score",
                "stopped",
                "penalized",
                "penalized_in_place",
            )
            if any(name not in values for name in required):
                raise ValueError("Incomplete native behavior state")
            for name in ("stopped", "penalized", "penalized_in_place"):
                if type(values[name]) is not bool:
                    raise ValueError(f"Invalid native {name}")
            for name, upper in (
                ("main_state", 4),
                ("set_play", 6),
                ("kicking_team", 255),
                ("own_score", 255),
                ("rival_score", 255),
            ):
                if type(values[name]) is not int or not 0 <= values[name] <= upper:
                    raise ValueError(f"Invalid native {name}")
            if not isinstance(values["play_mode"], str) or not values["play_mode"]:
                raise ValueError("Missing native play mode")
            if type(values["stamp"]) not in (int, float) or not math.isfinite(values["stamp"]) or values["stamp"] < 0:
                raise ValueError("Invalid native timestamp")
            self._update_state(SimpleNamespace(**values))
            self.native_mode = values["play_mode"]
            self.native_valid = True
            self.native_received = time.monotonic()
        except (ValueError, TypeError, AttributeError) as exc:
            self.native_valid = False
            self.game_controller_stop = True
            self.gamestate.stopped = True
            self.stop_pub.publish(Bool(data=True))
            self._node.get_logger().warning(str(exc), throttle_duration_sec=2.0)

    def native_watchdog(self):
        if self.native_received is None or time.monotonic() - self.native_received > 1.0:
            self.native_valid = False
            self.game_controller_stop = True
            self.gamestate.stopped = True
            self.stop_pub.publish(Bool(data=True))

    def _update_state(self, gamestate_msg) -> None:
        if self.gamestate.penalized and not gamestate_msg.penalized:
            self.unpenalized_time = self._node.get_clock().now().nanoseconds / 1e9
            self.last_penalty_was_in_place = self.gamestate.penalized_in_place

        if gamestate_msg.own_score > self.gamestate.own_score:
            self.last_goal_from_us_time = self._node.get_clock().now().nanoseconds / 1e9
            self.last_goal_time = self._node.get_clock().now().nanoseconds / 1e9

        if gamestate_msg.rival_score > self.gamestate.rival_score:
            self.last_goal_time = self._node.get_clock().now().nanoseconds / 1e9

        self.game_controller_stop = gamestate_msg.stopped

        self.stop_pub.publish(Bool(data=self.game_controller_stop))

        if gamestate_msg.kicking_team != 255:
            self.last_kicking_team = gamestate_msg.kicking_team

        """Anstoß im Falle von Overtime jetzt erstmal nicht genauer geregelt
        if (
            gamestate_msg.main_state == GameState.STATE_SET
            and self.gamestate.setPlay != 2
            and gamestate_msg.state == GameState.STATE_PLAYING
        ):
            # secondary action is now executed but we will not see this in the new messages.
            # it will look like a normal kick off, but we need to remember that this is some sort of free kick
            # we set the kickoff value accordingly, then we will not be allowed to move if it is a kick for the others
            self.free_kick_kickoff_team = gamestate_msg.kicking_team

        if gamestate_msg.set_play != 2 and gamestate_msg.secondary_time == 0:
            self.free_kick_kickoff_team = gamestate_msg.kicking_team

        if gamestate_msg.set_play != 2 and gamestate_msg.secondary_time == 0:
            self.free_kick_kickoff_team = None

        if self.free_kick_kickoff_team is not None:
            gamestate_msg.has_kick = self.free_kick_kickoff_team == self.team_id
        """
        self.last_update = self._node.get_clock().now().nanoseconds / 1e9
        self.gamestate = gamestate_msg

    def whistle_detection_callback(self, msg: TimeMsg) -> None:
        self.last_timestep_whistle_detected = Time.from_msg(msg)
