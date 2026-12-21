"""The window's camera panel with a real GroundLink and synthetic pictures (offscreen Qt, ROS 2 sourced)."""
import array
import os
import time

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import pytest  # noqa: E402
import rclpy  # noqa: E402
from PyQt5.QtWidgets import QApplication  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from sensor_msgs.msg import Image  # noqa: E402

from aksa_ground_station.ground_link import GroundLink  # noqa: E402
from aksa_ground_station.main_window import MainWindow  # noqa: E402


def pump(app, executor, seconds):
    end = time.time() + seconds
    while time.time() < end:
        executor.spin_once(timeout_sec=0.01)
        app.processEvents()


def test_panel_shows_both_cameras(tmp_path):
    app = QApplication.instance() or QApplication([])
    rclpy.init()
    link = GroundLink(log_dir=str(tmp_path))
    probe = rclpy.create_node("probe")
    executor = SingleThreadedExecutor()
    executor.add_node(link)
    executor.add_node(probe)
    rgb = probe.create_publisher(Image, "/aksa/perception/rgb_view", 2)
    thermal = probe.create_publisher(Image, "/aksa/perception/thermal_view", 2)
    window = MainWindow(link)
    window.show()
    try:
        panel = window.camera
        pump(app, executor, 0.5)
        assert rgb.get_subscription_count() == 1 and thermal.get_subscription_count() == 1
        assert "waiting" in panel.views["rgb"].message and panel.infos["thermal"].text() == "no pictures"

        message = Image()
        message.width, message.height, message.encoding, message.step = 640, 480, "rgb8", 640 * 3
        message.data = array.array("B", bytes([40, 160, 90]) * (640 * 480))
        rgb.publish(message)
        rgb.publish(message)
        pump(app, executor, 0.6)
        assert panel.views["rgb"].image is not None and panel.views["thermal"].image is None   # only RGB so far
        thermal.publish(message)
        thermal.publish(message)
        pump(app, executor, 0.6)
        for mode in ("rgb", "thermal"):
            assert panel.views[mode].image is not None
            assert "pictures/s, 640x480" in panel.infos[mode].text()
        assert not hasattr(panel, "buttons") and not hasattr(panel, "legend")      # no switch, no explanation
        assert window.grab().width() > 800
    finally:
        window.close()
        executor.shutdown()
        link.destroy_node()
        probe.destroy_node()
        rclpy.shutdown()
