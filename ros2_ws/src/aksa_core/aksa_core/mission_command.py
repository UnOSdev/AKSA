#!/usr/bin/env python3
"""Send one command to the mission_manager and print its acknowledgements with the response time.

  ros2 run aksa_core mission_command continue
  ros2 run aksa_core mission_command return
  ros2 run aksa_core mission_command follow 7
  ros2 run aksa_core mission_command area now   "120,-140;260,-100;390,-130;360,-20"   (x north, y east, m)
  ros2 run aksa_core mission_command area queue "120,-140;..."      (applied at the end of the pass)
  ros2 run aksa_core mission_command area reset                     (back to the default rectangle)
Options: --wait SECONDS (default 30): how long to wait for DONE after ACCEPTED.
This is also the template for the ground station's command sender.
"""
import argparse
import sys
import time

import rclpy
from aksa_interfaces.msg import CommandAck, MissionCommand
from geometry_msgs.msg import Point
from rclpy.qos import QoSProfile
from rclpy.time import Time

NAMES = {CommandAck.ACCEPTED: "ACCEPTED", CommandAck.REJECTED: "REJECTED",
         CommandAck.DONE: "DONE", CommandAck.FAILED: "FAILED"}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    parser.add_argument("command", choices=["follow", "continue", "return", "area"])
    parser.add_argument("args", nargs="*")
    parser.add_argument("--wait", type=float, default=30.0)
    parser.add_argument("--id", type=int, default=0, help="command id (default: from the clock)")
    options, ros_args = parser.parse_known_args(argv if argv is not None else sys.argv[1:])

    cmd = MissionCommand()
    cmd.id = options.id or int(time.time() * 10) % 2_000_000_000
    if options.command == "follow":
        cmd.type, cmd.target_id = MissionCommand.FOLLOW, int(options.args[0])
    elif options.command == "continue":
        cmd.type = MissionCommand.CONTINUE_SEARCH
    elif options.command == "return":
        cmd.type = MissionCommand.RETURN_HOME
    else:
        cmd.type = MissionCommand.SET_AREA
        mode = options.args[0] if options.args else ""
        if mode not in ("now", "queue", "reset"):
            parser.error("area needs now, queue or reset")
        cmd.apply = MissionCommand.APPLY_AFTER_PASS if mode == "queue" else MissionCommand.APPLY_NOW
        if mode != "reset":
            for vertex in options.args[1].split(";"):
                x, y = (float(c) for c in vertex.split(","))
                cmd.polygon.append(Point(x=x, y=y, z=0.0))

    rclpy.init(args=ros_args)
    node = rclpy.create_node("mission_command")
    acks = []
    node.create_subscription(CommandAck, "/aksa/command_ack",
                             lambda m: acks.append(m) if m.command_id == cmd.id else None,
                             QoSProfile(depth=50))
    publisher = node.create_publisher(MissionCommand, "/aksa/command", QoSProfile(depth=50))
    end = time.time() + 5.0  # wait for the mission_manager to be there
    while publisher.get_subscription_count() == 0 and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    cmd.stamp = node.get_clock().now().to_msg()
    publisher.publish(cmd)
    print(f"sent command {cmd.id} ({options.command})")
    shown, finished = 0, False
    end = time.time() + options.wait
    last_send = time.time()
    while time.time() < end and not finished:
        rclpy.spin_once(node, timeout_sec=0.1)
        if not acks and time.time() - last_send > 1.0:  # no answer yet: send it again (same id)
            publisher.publish(cmd)
            last_send = time.time()
        while shown < len(acks):
            ack = acks[shown]
            shown += 1
            latency = (Time.from_msg(ack.ack_stamp) - Time.from_msg(ack.command_stamp)).nanoseconds * 1e-6
            print(f"  {NAMES[ack.status]:9s} after {latency:7.1f} ms  {ack.reason}")
            finished = ack.status in (CommandAck.REJECTED, CommandAck.DONE, CommandAck.FAILED)
    if not acks:
        print("  no answer: is the mission_manager running?")
    node.destroy_node()
    rclpy.shutdown()
    return 0 if finished else 1


if __name__ == "__main__":
    sys.exit(main())
