"""Check the generated message contract and watchdog without a simulation clock."""

import importlib.util
import time
import unittest
from dataclasses import asdict

HAS_ROS = importlib.util.find_spec("rclpy") is not None

if HAS_ROS:
    import rclpy
    from game_controller_hsl_interfaces.msg import GameState
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from std_msgs.msg import Bool, Int8, String

    from bitbots_macao_match.game_state import Identity
    from bitbots_macao_match.node import GameStateAdapter


@unittest.skipUnless(HAS_ROS, "Requires the built ROS workspace")
class GameStateContractTest(unittest.TestCase):
    def setUp(self):
        identity = Identity("Ours", "Rival", 6, 7, 1, 1, 1, 0, 0, 1, 1)
        args = ["--ros-args", "-r", "__ns:=/macao_gs_test", "-p", "use_sim_time:=true"]
        for name, value in asdict(identity).items():
            args.extend(["-p", f"{name}:={value}"])
        args.extend(["-p", "state_timeout:=0.3"])
        rclpy.init(args=args)
        self.adapter = GameStateAdapter()
        self.peer = Node("match_test_peer")
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.adapter)
        self.executor.add_node(self.peer)
        self.states, self.stops = [], []
        self.peer.create_subscription(GameState, "gamestate", self.states.append, 10)
        self.peer.create_subscription(Bool, "game_controller/stop_msg", self.stops.append, 10)
        self.raw = self.peer.create_publisher(String, "rcss/perception_raw", 10)
        self.wait_until(lambda: self.raw.get_subscription_count() > 0)

    def wait_until(self, condition):
        deadline = time.monotonic() + 5
        while not condition() and time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.02)
        self.assertTrue(condition(), "Timed out waiting for actual ROS delivery")

    def send(self, state="playing", extra=""):
        self.raw.publish(String(data=(
            f"(time (now 12.34))(GS (gp first_half)(s {state})(rt 100){extra}"
            "(TI (n Ours)(gk 1)(s 0)(mb 100)(RI (id 1)))"
            "(TI (n Rival)(gk 1)(s 0)(mb 100)))"
        )))

    def tearDown(self):
        self.executor.shutdown()
        self.adapter.destroy_node()
        self.peer.destroy_node()
        rclpy.shutdown()

    def test_compact_server_side_and_penalty_gate(self):
        sides = []
        self.peer.create_subscription(Int8, "rcss/team_side", sides.append, 10)
        self.raw.publish(String(data=(
            "(time (now 1.0))(GS (t 0)(pm PlayOn)(tl Rival)(tr Ours)(sl 0)(sr 0)(st 0)(ko -1))"
            "(Pen (p 1)(s 15.0))"
        )))
        self.wait_until(lambda: self.states and sides)
        self.assertEqual(sides[-1].data, 1)
        self.assertTrue(self.states[-1].penalized)
        self.assertTrue(self.stops[-1].data)

    def test_startup_stops_without_fabricating_gamestate(self):
        self.wait_until(lambda: bool(self.stops))
        self.assertTrue(all(message.data for message in self.stops))
        self.assertEqual(self.states, [])

    def test_play_and_stop_and_wall_watchdog_without_clock(self):
        self.send()
        self.wait_until(lambda: bool(self.states) and any(not message.data for message in self.stops))
        self.assertEqual(self.states[-1].main_state, GameState.STATE_PLAYING)
        original_stamp = self.states[-1].header.stamp
        self.wait_until(lambda: self.states[-1].stopped and self.stops[-1].data)
        self.assertEqual(self.states[-1].header.stamp, original_stamp)
        self.assertTrue(self.stops[-1].data)
        self.send(state="set", extra="(stop)")
        self.wait_until(lambda: self.states[-1].main_state == GameState.STATE_SET)
        self.assertTrue(self.states[-1].stopped)

    def test_invalid_update_stops_and_valid_update_recovers(self):
        self.send()
        self.wait_until(lambda: bool(self.states))
        self.send(state="unknown_state")
        self.wait_until(lambda: self.adapter.failure is not None and self.states[-1].stopped)
        self.assertTrue(self.states[-1].stopped)
        self.send(state="ready")
        self.wait_until(lambda: self.adapter.failure is None and self.states[-1].main_state == GameState.STATE_READY)
        self.assertFalse(self.states[-1].stopped)
