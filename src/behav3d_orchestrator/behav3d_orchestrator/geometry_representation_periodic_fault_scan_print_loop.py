"""Run iterative scan and print with underextrusion on every Nth bead."""
import rclpy

from .geometry_representation_fault_scan_print_loop import GeometryRepresentationFaultScanPrintLoopNode
from .src.periodic_fault_session import PeriodicFaultSession


class GeometryRepresentationPeriodicFaultScanPrintLoopNode(GeometryRepresentationFaultScanPrintLoopNode):
    config_filename = "geometry_representation_periodic_fault_scan_print_loop_config.yaml"
    sequence_name = "geometry_representation_periodic_fault_scan_print_loop"
    fault_session_class = PeriodicFaultSession


def main(args=None):
    rclpy.init(args=args)
    node = GeometryRepresentationPeriodicFaultScanPrintLoopNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
