"""Print offline YAML with underextrusion on every Nth bead, then scan."""
import rclpy

from .print_yaml_fault_and_scan_sequence import PrintYamlFaultAndScanSequenceNode
from .src.periodic_fault_session import PeriodicFaultSession


class PrintYamlPeriodicFaultAndScanSequenceNode(PrintYamlFaultAndScanSequenceNode):
    config_filename = "print_yaml_periodic_fault_and_scan_sequence_config.yaml"
    sequence_name = "print_yaml_periodic_fault_and_scan_sequence"
    fault_session_class = PeriodicFaultSession


def main(args=None):
    rclpy.init(args=args)
    node = PrintYamlPeriodicFaultAndScanSequenceNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
