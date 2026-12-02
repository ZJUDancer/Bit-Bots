"""Reject a reused simulation domain before competing controllers can start."""

import argparse
import collections
import json
import os
import time

import rclpy
from rclpy.node import Node

CORE_TOPICS = ("/clock", "/rcss/perception_raw", "/joint_command", "/game_controller/stop_msg")


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--running", action="store_true", help="Check ownership of an already running match")
    options = parser.parse_args(args)
    if "ROS_DOMAIN_ID" not in os.environ:
        raise SystemExit("Set an explicit ROS_DOMAIN_ID for this robot before starting a match")
    rclpy.init(args=[])
    node = Node("macao_domain_check")
    try:
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        owners = {
            topic: [f"{info.node_namespace}/{info.node_name}".replace("//", "/")
                    for info in node.get_publishers_info_by_topic(topic)]
            for topic in CORE_TOPICS
        }
        nodes = collections.Counter(node.get_node_names_and_namespaces())
        duplicates = [f"{namespace}/{name}" for (name, namespace), count in nodes.items() if count > 1]
        if options.running:
            errors = [f"{topic} needs one publisher, found {owners[topic]}"
                      for topic in ("/clock", "/rcss/perception_raw", "/game_controller/stop_msg")
                      if len(owners[topic]) != 1]
            errors.extend(f"Duplicate node identity: {name}" for name in duplicates)
        else:
            errors = [f"Domain already has {topic} publishers: {names}"
                      for topic, names in owners.items() if names]
        print(json.dumps({"domain": os.environ["ROS_DOMAIN_ID"], "owners": owners, "errors": errors}, indent=2))
        if errors:
            raise SystemExit("Close the old simulation clients or select a dedicated robot domain; refusing overlap")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
