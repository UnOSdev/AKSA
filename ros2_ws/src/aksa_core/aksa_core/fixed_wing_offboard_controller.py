#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    QoSReliabilityPolicy,
    QoSHistoryPolicy,
    QoSDurabilityPolicy,
)

from px4_msgs.msg import OffboardControlMode
from px4_msgs.msg import TrajectorySetpoint
from px4_msgs.msg import VehicleCommand
from px4_msgs.msg import VehicleStatus


class FixedWingOffboardController(Node):
    def __init__(self):
        super().__init__("fixed_wing_offboard_controller")

        # Configure QoS profile to match PX4 MicroXRCE-DDS best-effort requirements
        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # Publishers for sending commands to PX4 via DDS proxy
        self.offboard_control_mode_pub = self.create_publisher(
            OffboardControlMode, "/fmu/in/offboard_control_mode", 10
        )
        self.trajectory_setpoint_pub = self.create_publisher(
            TrajectorySetpoint, "/fmu/in/trajectory_setpoint", 10
        )
        self.vehicle_command_pub = self.create_publisher(
            VehicleCommand, "/fmu/in/vehicle_command", 10
        )

        # Subscriber for real-time vehicle status telemetry
        self.vehicle_status_sub = self.create_subscription(
            VehicleStatus,
            "/fmu/out/vehicle_status_v4",
            self.vehicle_status_callback,
            qos_profile,
        )

        # Internal state tracking variables
        self.nav_state = VehicleStatus.NAVIGATION_STATE_MANUAL
        self.arming_state = VehicleStatus.ARMING_STATE_DISARMED

        self.offboard_setpoint_counter = 0
        self.has_switched_to_offboard = False
        self.has_armed = False

        # Timer running at 20Hz (0.05s) to satisfy the PX4 offboard heartbeat requirement
        self.timer = self.create_timer(0.05, self.timer_callback)
        self.get_logger().info("Fixed-Wing Offboard Controller Initialized.")

    def vehicle_status_callback(self, msg: VehicleStatus):
        """Callback to update system navigation and arming states from PX4."""
        self.nav_state = msg.nav_state
        self.arming_state = msg.arming_state

    def publish_offboard_control_mode(self):
        """Tells PX4 that we are supplying position setpoints externally."""
        msg = OffboardControlMode()
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        self.offboard_control_mode_pub.publish(msg)

    def publish_trajectory_setpoint(self):
        """Publishes target navigation coordinates (NED frame: X=North, Y=East, Z=Down)."""
        msg = TrajectorySetpoint()
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        # Flying straight forward / maintaining altitude preview for the Cessna
        msg.position[0] = 0.0
        msg.position[1] = 0.0
        msg.position[2] = -30.0  # 30 meters altitude (negative Z is up in NED)
        msg.yaw = 0.0
        self.trajectory_setpoint_pub.publish(msg)

    def publish_vehicle_command(self, command, param1=0.0, param2=0.0):
        """Utility function to send explicit control commands (Mode switch, Arming, etc.)."""
        msg = VehicleCommand()
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        msg.param1 = float(param1)
        msg.param2 = float(param2)
        msg.command = command
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.vehicle_command_pub.publish(msg)

    def timer_callback(self):
        """Core state machine executing at 20Hz."""
        # 1. Unconditionally stream control modes and setpoints to keep watchdog happy
        self.publish_offboard_control_mode()
        self.publish_trajectory_setpoint()

        # Give the simulation 3 seconds (60 cycles at 20Hz) to stabilize on startup
        if self.offboard_setpoint_counter < 60:
            self.offboard_setpoint_counter += 1
            return

        # 2. Request Offboard mode if not already active
        if not self.has_switched_to_offboard:
            self.get_logger().info("Requesting Offboard Mode...")
            # PX4 VehicleCommand: VEHICLE_CMD_DO_SET_MODE (176), custom mode = 6 (Offboard)
            self.publish_vehicle_command(
                VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0
            )

            # Check telemetry callback to verify if navigation state has updated
            if self.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD:
                self.has_switched_to_offboard = True
                self.get_logger().info("Offboard Mode Confirmed Active!")
            return

        # 3. Once Offboard mode is verified, send the arm command
        if (
            self.has_switched_to_offboard
            and self.arming_state != VehicleStatus.ARMING_STATE_ARMED
        ):
            self.get_logger().info("Arming Drone...")
            # PX4 VehicleCommand: VEHICLE_CMD_COMPONENT_ARM_DISARM (400), param1 = 1.0 (Arm)
            self.publish_vehicle_command(
                VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0, 0.0
            )


def main(args=None):
    rclpy.init(args=args)
    controller = FixedWingOffboardController()
    try:
        rclpy.spin(controller)
    except KeyboardInterrupt:
        pass
    finally:
        controller.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
