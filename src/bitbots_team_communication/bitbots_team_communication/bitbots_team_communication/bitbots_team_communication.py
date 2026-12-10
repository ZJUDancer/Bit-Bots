#!/usr/bin/env python3

import struct
import threading

import rclpy
import transforms3d
from ament_index_python.packages import get_package_share_directory
from bitbots_msgs.msg import Strategy, TeamData
from bitbots_tf_buffer import Buffer
from bitbots_utils.utils import get_parameter_dict, get_parameters_from_other_node
from builtin_interfaces.msg import Time as TimeMsg
from game_controller_hsl_interfaces.msg import GameState
from geometry_msgs.msg import PoseWithCovarianceStamped, Quaternion, Twist, TwistWithCovarianceStamped
from google.protobuf.message import DecodeError
from numpy import double
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.experimental.events_executor import EventsExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from soccer_vision_3d_msgs.msg import Robot, RobotArray
from std_msgs.msg import Float32, Header, String
from tf2_geometry_msgs import PointStamped, PoseStamped
from tf2_ros import TransformException

import bitbots_team_communication.robocup_extension_pb2 as Proto  # noqa: N812
from bitbots_team_communication.communication import SocketCommunication
from bitbots_team_communication.converter.robocup_protocol_converter import RobocupProtocolConverter, TeamColor
from bitbots_team_communication.native_state import NativeStateGate


class TeamCommunication:
    def __init__(self):
        self._package_path = get_package_share_directory("bitbots_team_communication")
        self.node = Node("team_comm", automatically_declare_parameters_from_overrides=True)
        self.logger = self.node.get_logger()

        self.logger.info("Initializing bitbots_team_communication...")
        params_blackboard = get_parameters_from_other_node(
            self.node, "parameter_blackboard", ["bot_id", "team_id", "team_color"]
        )
        self.player_id = params_blackboard["bot_id"]
        self.team_id = params_blackboard["team_id"]
        self.team_color_id = params_blackboard["team_color"]

        self.protocol_converter = RobocupProtocolConverter(TeamColor(self.team_color_id))

        self.logger.info(f"Starting for {self.player_id} in team {self.team_id}...")
        self.socket_communication = SocketCommunication(self.node, self.logger, self.team_id, self.player_id)

        self.rate: int = self.node.get_parameter("rate").value
        self.increase_rate_during_kick_factor: int = self.node.get_parameter("increase_rate_during_kick_factor").value
        self.always_publish_during_kick: bool = self.node.get_parameter("always_publish_during_kick").value
        self.lifetime: int = self.node.get_parameter("lifetime").value
        self.max_message_size: int = self.node.get_parameter("max_message_size").value
        if not self.node.has_parameter("game_state_source"):
            self.node.declare_parameter("game_state_source", "legacy")
        self.game_state_source = self.node.get_parameter("game_state_source").value
        if self.game_state_source not in {"legacy", "model-only"}:
            raise ValueError("game_state_source must be legacy or model-only")
        self.native_gate = NativeStateGate(float(self.lifetime))
        if self.game_state_source == "model-only":
            self.logger.info("Using native simulator penalty/freshness gate without a GameController message budget")
        self.avg_walking_speed: float = self.node.get_parameter("avg_walking_speed").value

        self.topics = get_parameter_dict(self.node, "topics")
        self.map_frame: str = self.node.get_parameter("map_frame").value

        self.create_publishers()
        self.create_subscribers()

        self.set_state_defaults()

        self.tf_buffer = Buffer(node=self.node)

        self.socket_communication.establish_connection()

        self.actual_rate = self.rate * self.increase_rate_during_kick_factor
        self.counter = 0
        self.last_action = None

        # See https://github.com/ros2/rclcpp/issues/2535
        # In sim, the builtin timers may not work correctly if there is a high load of callbacks
        # This can lead to breaks and bursts which is unacceptable for this usecase
        # Instead we manually implement a timer
        if self.node.get_parameter("use_sim_time").value:
            self.node.create_subscription(
                Clock,
                "/clock",
                self.clock_cb,
                callback_group=MutuallyExclusiveCallbackGroup(),
                qos_profile=QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
            )
            self.next_send_time = self.node.get_clock().now() + Duration(seconds=1 / self.actual_rate)
            self.last_clock = self.node.get_clock().now()
        else:
            self.node.create_timer(
                1 / self.actual_rate, self.high_rate_cb, callback_group=MutuallyExclusiveCallbackGroup()
            )

    def clock_cb(self, msg):
        now = Time.from_msg(msg.clock)
        if now < self.last_clock:
            self.next_send_time = now + Duration(seconds=1 / self.actual_rate)
        self.last_clock = now
        if now >= self.next_send_time:
            self.high_rate_cb()
            self.next_send_time = now + Duration(seconds=1 / self.actual_rate)

    def high_rate_cb(self):
        # Gets called at actual_rate
        self.counter += 1
        if self.counter >= self.increase_rate_during_kick_factor:
            # Gets called at rate
            self.send_message()
            self.counter = 0
        elif self.strategy:
            if self.always_publish_during_kick and self.strategy.action == Strategy.ACTION_KICKING:
                self.send_message()
            elif self.last_action != self.strategy.action and self.strategy.action == Strategy.ACTION_KICKING:
                self.send_message()
            self.last_action = self.strategy.action

    def run(self):
        executor = EventsExecutor()
        executor.add_node(self.node)
        stopping = threading.Event()
        receiver = threading.Thread(target=self.receive_forever, args=(stopping,), name="team_udp_receive")
        receiver.start()
        try:
            executor.spin()
        except (ExternalShutdownException, KeyboardInterrupt):
            pass
        finally:
            stopping.set()
            receiver.join()
            executor.shutdown()
            self.socket_communication.close_connection()
            self.node.destroy_node()

    def set_state_defaults(self):
        self.gamestate: GameState | None = None
        self.pose: PoseWithCovarianceStamped | None = None
        self.cmd_vel: Twist | None = None
        self.cmd_vel_time: TimeMsg | None = None
        self.ball: PointStamped | None = None
        self.ball_velocity: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.ball_covariance: list[double] = []
        self.strategy: Strategy | None = None
        self.strategy_time: TimeMsg | None = None
        self.time_to_ball: float | None = None
        self.time_to_ball_time: TimeMsg | None = None
        self.seen_robots: RobotArray | None = None
        self.move_base_goal: PoseStamped | None = None

    def create_publishers(self):
        self.team_data_publisher = self.node.create_publisher(TeamData, self.topics["team_data_topic"], qos_profile=1)

    def create_subscribers(self):
        if self.game_state_source == "model-only":
            self.node.create_subscription(String, "rcss/native_game_state", self.native_state_cb, 1)
        self.node.create_subscription(
            GameState,
            self.topics["gamestate_topic"],
            self.gamestate_cb,
            qos_profile=1,
            callback_group=MutuallyExclusiveCallbackGroup(),
        )
        self.node.create_subscription(
            PoseWithCovarianceStamped,
            self.topics["pose_topic"],
            self.pose_cb,
            qos_profile=1,
            callback_group=MutuallyExclusiveCallbackGroup(),
        )
        self.node.create_subscription(
            Twist,
            self.topics["cmd_vel_topic"],
            self.cmd_vel_cb,
            qos_profile=1,
            callback_group=MutuallyExclusiveCallbackGroup(),
        )
        self.node.create_subscription(
            PoseWithCovarianceStamped,
            self.topics["ball_topic"],
            self.ball_cb,
            qos_profile=1,
            callback_group=MutuallyExclusiveCallbackGroup(),
        )
        self.node.create_subscription(
            TwistWithCovarianceStamped,
            self.topics["ball_velocity_topic"],
            self.ball_velocity_cb,
            qos_profile=1,
            callback_group=MutuallyExclusiveCallbackGroup(),
        )
        self.node.create_subscription(
            Strategy,
            self.topics["strategy_topic"],
            self.strategy_cb,
            qos_profile=1,
            callback_group=MutuallyExclusiveCallbackGroup(),
        )
        self.node.create_subscription(
            Float32,
            self.topics["time_to_ball_topic"],
            self.time_to_ball_cb,
            qos_profile=1,
            callback_group=MutuallyExclusiveCallbackGroup(),
        )
        self.node.create_subscription(
            RobotArray,
            self.topics["robots_topic"],
            self.robots_cb,
            qos_profile=1,
            callback_group=MutuallyExclusiveCallbackGroup(),
        )
        self.node.create_subscription(
            PoseStamped,
            self.topics["move_base_goal_topic"],
            self.move_base_goal_cb,
            qos_profile=1,
            callback_group=MutuallyExclusiveCallbackGroup(),
        )

    def gamestate_cb(self, msg: GameState):
        if self.game_state_source == "model-only":
            return
        self.gamestate = msg

    def native_state_cb(self, msg: String):
        try:
            self.native_gate.update(msg.data)
        except (ValueError, TypeError) as exc:
            self.logger.warning(f"Rejected native communication state: {exc}", throttle_duration_sec=2.0)

    def pose_cb(self, msg: PoseWithCovarianceStamped):
        self.pose = msg

    def cmd_vel_cb(self, msg: Twist):
        self.cmd_vel = msg
        self.cmd_vel_time = self.get_current_time().to_msg()

    def strategy_cb(self, msg: Strategy):
        self.strategy = msg
        self.strategy_time = self.get_current_time().to_msg()

    def time_to_ball_cb(self, msg: Float32):
        self.time_to_ball = msg.data
        self.time_to_ball_time = self.get_current_time().to_msg()

    def move_base_goal_cb(self, msg: PoseStamped):
        self.move_base_goal = msg

    def robots_cb(self, msg: RobotArray):
        def transform_to_map(robot_relative: Robot) -> Robot | None:
            # @TODO: check if this is not handled by the transform itself
            robot_pose = PoseStamped(header=msg.header, pose=robot_relative.bb.center)
            try:
                robot_on_map = self.transform_to_map_frame(robot_pose)
                robot_relative.bb.center = robot_on_map.pose
                return robot_relative
            except TransformException as err:
                self.logger.warning(f"Could not transform robot to map frame: {err}", throttle_duration_sec=2.0)
                return None

        robots_on_map: list[Robot] = list(filter(None, map(transform_to_map, msg.robots)))
        self.seen_robots = RobotArray(header=msg.header, robots=robots_on_map)
        self.seen_robots.header.frame_id = self.map_frame

    def ball_cb(self, msg: PoseWithCovarianceStamped):
        ball_point = PointStamped(header=msg.header, point=msg.pose.pose.position)
        try:
            ball_in_map = self.transform_to_map_frame(ball_point)
            self.ball_covariance = msg.pose.covariance
            self.ball = ball_in_map
        except TransformException as err:
            self.logger.warning(f"Could not transform ball to map frame: {err}", throttle_duration_sec=2.0)

    def ball_velocity_cb(self, msg: TwistWithCovarianceStamped):
        self.ball_velocity = (
            msg.twist.twist.linear.x,
            msg.twist.twist.linear.y,
            msg.twist.twist.angular.z,
        )

    def transform_to_map_frame(self, field, timeout_in_s=0.3):
        return self.tf_buffer.transform(field, self.map_frame, timeout=Duration(seconds=timeout_in_s))

    def receive_forever(self, stopping: threading.Event):
        while not stopping.is_set() and rclpy.ok():
            try:
                message = self.socket_communication.receive_message()
            except (TimeoutError, struct.error):
                continue

            if message and not stopping.is_set() and rclpy.ok():
                try:
                    self.handle_message(message)
                except (DecodeError, KeyError, ValueError) as exc:
                    self.logger.warning(f"Dropped invalid team communication packet: {exc}", throttle_duration_sec=2.0)

    def handle_message(self, string_message: bytes):
        message = Proto.Message()
        message.ParseFromString(string_message)

        if self.should_message_be_discarded(message):
            self.logger.debug(
                f"Discarding msg by player {message.current_pose.player_id} "
                + f"in team {message.current_pose.team} at {message.timestamp.seconds}"
            )
            return

        team_data = self.protocol_converter.convert_from_message(message, self.create_team_data())
        self.team_data_publisher.publish(team_data)

    def send_message(self):
        if not self.is_robot_allowed_to_send_message():
            self.logger.debug("Robot is not allowed to send message")
            return

        now = self.get_current_time()
        msg = self.create_empty_message(now)

        def is_still_valid(time: TimeMsg | None) -> bool:
            return time is not None and 0 <= (now - Time.from_msg(time)).nanoseconds < self.lifetime * 1e9

        message = self.protocol_converter.convert_to_message(self, msg, is_still_valid)
        if self.game_state_source == "model-only":
            # Sending is already gated by the real local penalty and wall-clock
            # freshness. Populate only this known fact, never a fake GameState.
            message.state = Proto.UNPENALISED
        proto_msg = message.SerializeToString()
        message_size = len(proto_msg)
        if message_size > self.max_message_size:
            self.logger.warning(
                f"Team_com msg not sent, because size {message_size} bytes is above the maximum of "
                f"{self.max_message_size} bytes"
            )
        else:
            self.logger.debug(f"Sending msg with size {message_size} bytes")
            self.socket_communication.send_message(proto_msg)

    def create_empty_message(self, now: Time) -> Proto.Message:
        message = Proto.Message()
        seconds, nanoseconds = now.seconds_nanoseconds()
        message.timestamp.seconds = seconds
        message.timestamp.nanos = nanoseconds
        return message

    def create_team_data(self) -> TeamData:
        return TeamData(header=self.create_header_with_own_time())

    def create_header_with_own_time(self) -> Header:
        return Header(stamp=self.get_current_time().to_msg(), frame_id=self.map_frame)

    def should_message_be_discarded(self, message: Proto.Message) -> bool:
        player_id = message.current_pose.player_id
        team_id = message.current_pose.team

        is_own_message = player_id == self.player_id
        is_message_from_oposite_team = team_id != self.team_id

        return is_own_message or is_message_from_oposite_team

    def is_robot_allowed_to_send_message(self) -> bool:
        if self.game_state_source == "model-only":
            return self.native_gate.allowed()
        return self.gamestate is not None and not self.gamestate.penalized and not self.gamestate.message_budget < 40

    def get_current_time(self) -> Time:
        return self.node.get_clock().now()

    def extract_orientation_yaw_angle(self, quaternion: Quaternion):
        angles = self.convert_to_euler(quaternion)
        theta = angles[2]
        return theta

    def convert_to_euler(self, quaternion: Quaternion):
        return transforms3d.euler.quat2euler([quaternion.w, quaternion.x, quaternion.y, quaternion.z])


def main():
    rclpy.init(args=None)
    try:
        TeamCommunication().run()
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
