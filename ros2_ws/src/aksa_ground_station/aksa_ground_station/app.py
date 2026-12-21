"""Start the ground station: ros2 run aksa_ground_station ground_station

Options (after the usual ROS arguments are removed):
  --screenshot FILE   save a picture of the window after --after seconds and quit (also works with
                      QT_QPA_PLATFORM=offscreen, for checks without a display)
  --after SECONDS     delay for --screenshot (default 10)
  --site NAME         where the spawn point lies on the real map (default: sites.json default; 'none' = no map background)
"""
import argparse
import sys

import rclpy
from rclpy.executors import SingleThreadedExecutor

from aksa_ground_station.geo import get_site
from aksa_ground_station.ground_link import GroundLink


def main(args=None):
    from PyQt5.QtCore import QTimer
    from PyQt5.QtWidgets import QApplication

    from aksa_ground_station.main_window import MainWindow

    ros_args = rclpy.utilities.remove_ros_args(args if args is not None else sys.argv)[1:]
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    parser.add_argument("--screenshot")
    parser.add_argument("--after", type=float, default=10.0)
    parser.add_argument("--site")
    options = parser.parse_args(ros_args)

    rclpy.init(args=args)
    link = GroundLink()
    executor = SingleThreadedExecutor()
    executor.add_node(link)
    app = QApplication(sys.argv[:1])
    window = MainWindow(link)
    if options.site != "none":
        window.map.set_site(get_site(options.site))
    window.show()

    pump = QTimer()
    pump.timeout.connect(lambda: [executor.spin_once(timeout_sec=0) for _ in range(40)])
    pump.start(10)
    if options.screenshot:
        def shoot():
            window.grab().save(options.screenshot)
            app.quit()
        QTimer.singleShot(int(options.after * 1000), shoot)
    try:
        code = app.exec_()
    finally:
        executor.shutdown()
        link.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return code


if __name__ == "__main__":
    sys.exit(main())
