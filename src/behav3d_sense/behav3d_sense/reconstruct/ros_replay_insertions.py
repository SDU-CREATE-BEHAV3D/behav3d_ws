"""Replay archived scans using the same ROS insertion tracker as the live loop."""

from __future__ import annotations

import sys
import time

import rclpy
from rclpy.duration import Duration

from . import replay_insertions
from .ros_insertion import EVENT_TOPIC, ROSInsertionTracker, live_insertion_config


def main(argv: list[str] | None = None) -> int:
    rclpy.init(args=[])
    node = rclpy.create_node("iaarc_insertion_replay")
    tracker = None

    def tracker_factory(_config):
        nonlocal tracker
        tracker = ROSInsertionTracker(node, config=live_insertion_config())
        deadline = time.monotonic() + 15.0
        while tracker.event_publisher.get_subscription_count() == 0:
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                raise RuntimeError(f"No matching ROS subscriber discovered on {EVENT_TOPIC}")
            rclpy.spin_once(node, timeout_sec=min(remaining, 0.1))
        node.get_logger().info(f"Replay subscriber discovered on {EVENT_TOPIC}")
        return tracker

    try:
        forward = sys.argv[1:] if argv is None else argv
        result = replay_insertions.main(forward, tracker_factory=tracker_factory)
        if result == 0 and tracker is not None:
            if not tracker.event_publisher.wait_for_all_acked(Duration(seconds=5.0)):
                raise RuntimeError("ROS did not acknowledge the replay events")
        return result
    except RuntimeError as exc:
        node.get_logger().error(str(exc))
        return 2
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
