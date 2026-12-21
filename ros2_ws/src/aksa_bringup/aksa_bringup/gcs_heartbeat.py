"""Stand-in ground-station heartbeat, so PX4 arms without QGroundControl.

PX4 refuses to arm without a ground-station link (NAV_DLL_ACT). Commander accepts a GCS heartbeat from any
of its MAVLink links (Commander.cpp, telemetry_status.heartbeat_type_gcs), so this sends one per second to
PX4's offboard link (UDP 14580 + instance) and leaves QGroundControl's port 14550 free: both can run.
Only heartbeats are sent; nothing is read and no command is given.

usage: gcs_heartbeat [--instance N]   (ROS arguments added by the launch file are ignored)
"""
import argparse
import time

from pymavlink import mavutil


def main(args=None):
    parser = argparse.ArgumentParser(description="Stand-in ground-station heartbeat for PX4")
    parser.add_argument("--instance", type=int, default=0, help="PX4 instance (port 14580 + N)")
    options, _ = parser.parse_known_args(args)
    link = mavutil.mavlink_connection(f"udpout:127.0.0.1:{14580 + options.instance}", source_system=255,
                                      source_component=190)  # 190 = MAV_COMP_ID_MISSIONPLANNER (a GCS)
    print(f"Sending ground-station heartbeats to PX4 on UDP {14580 + options.instance}", flush=True)
    try:
        while True:
            link.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
