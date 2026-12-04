"""ROS event output for the cycle reconstruction and archive replay."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from .insertion import InsertionTracker
from .insertion_geometry import InsertionConfig


EVENT_TOPIC = "/behav3d/insertion/events"
STATE_TOPIC = "/behav3d/insertion/state"


def live_insertion_config() -> InsertionConfig:
    """Fixed-plane, minimum exposed area profile for the IAARC clay print."""
    return InsertionConfig(table_clearance_m=0.005, min_cluster_area_m2=0.0016)


class ROSInsertionTracker(InsertionTracker):
    """Publish the state of every reconstruction and an event on each insertion."""

    def __init__(self, node: Node, *, config: InsertionConfig | None = None):
        super().__init__(
            live_insertion_config() if config is None else config,
            trim_table=True,
            event_meshes_only=True,
        )
        self.event_publisher = node.create_publisher(
            String,
            EVENT_TOPIC,
            QoSProfile(
                depth=10,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
            ),
        )
        self.state_publisher = node.create_publisher(
            String,
            STATE_TOPIC,
            QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            ),
        )

    def observe(
        self,
        mesh_path: str | Path,
        *,
        expected_segments_m: np.ndarray | None,
        expected_radius_m: float | None = None,
        frame_id: str = "base",
        output_dir: str | Path | None = None,
    ) -> dict:
        record = super().observe(
            mesh_path,
            expected_segments_m=expected_segments_m,
            expected_radius_m=expected_radius_m,
            frame_id=frame_id,
            output_dir=output_dir,
        )
        output = (
            Path(output_dir).resolve() if output_dir is not None
            else Path(mesh_path).resolve().parent / "insertion"
        )
        active_mesh = record["active_insert_mesh"]
        state = {
            "schema": "behav3d.insertion_state.v1",
            "orientation_update_active": record["orientation_update_active"],
            "active_insert_ids": record["active_insert_ids"],
            "active_insert_mesh": str(output / active_mesh) if active_mesh else None,
            "scan_mesh": record["scan_mesh"],
            "report_path": str(output / "insertion.json"),
            "frame_id": record["frame_id"],
            "coordinate_units": record["coordinate_units"],
        }
        self.state_publisher.publish(String(data=json.dumps(state, allow_nan=False)))
        if record["insertion_detected"]:
            event = {
                "schema": "behav3d.insertion_event.v1",
                "status": record["status"],
                "insertion_detected": True,
                "scan_mesh": record["scan_mesh"],
                "report_path": str(output / "insertion.json"),
                "frame_id": record["frame_id"],
                "coordinate_units": record["coordinate_units"],
                "new_component_count": record["new_component_count"],
            }
            for key in ("clay_mesh", "insert_mesh"):
                event[key] = str(output / record[key]) if record[key] is not None else None
            self.event_publisher.publish(String(data=json.dumps(event, allow_nan=False)))
        return record
