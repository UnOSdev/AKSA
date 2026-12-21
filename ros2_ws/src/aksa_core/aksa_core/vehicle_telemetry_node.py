import rclpy
from rclpy.node import Node
from px4_msgs.msg import VehicleStatus


class VehicleTelemetryNode(Node):
    def __init__(self):
        super().__init__("vehicle_telemetry_node")

        qos_profile = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
            durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL,
            history=rclpy.qos.HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.subscription = self.create_subscription(
            VehicleStatus,
            "/fmu/out/vehicle_status_v4",
            self.status_callback,
            qos_profile,
        )
        self.get_logger().info("AKSA Core Telemetry Node Started.")

    def status_callback(self, msg):
        self.get_logger().info(
            f"Arming State: {msg.arming_state}, Nav State:{msg.nav_state}"
        )


def main(args=None):
    rclpy.init(args=args)
    node = VehicleTelemetryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
