"""Run the geometry-representation loop with endpoint-selected underextrusion."""
import rclpy

from .geometry_representation_scan_print_loop import GeometryRepresentationScanPrintLoopNode
from .src.fault_session import FaultSession


class GeometryRepresentationFaultScanPrintLoopNode(GeometryRepresentationScanPrintLoopNode):
    config_filename = "geometry_representation_fault_scan_print_loop_config.yaml"
    fault_session_class = FaultSession
    sequence_name = "geometry_representation_fault_scan_print_loop"

    def __init__(self):
        self.fault_session = self.fault_session_class(self)
        super().__init__(self.sequence_name)

    def _configure_print_execution(self, rt, config_path):
        if self.fault_session is None:
            self.fault_session = self.fault_session_class(self)
        self.fault_session.configure(
            rt.config, config_path=config_path, frame_id=rt.frame_id)
        self.print_session.fault_session = self.fault_session


def main(args=None):
    rclpy.init(args=args)
    node = GeometryRepresentationFaultScanPrintLoopNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
