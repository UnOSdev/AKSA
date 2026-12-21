"""The camera panel: what the plane's two cameras see, side by side.

Left the colour camera (boxes round detected people and animals), right the thermal camera in false colour
(hot spots outlined). These are the pictures perception draws for RViz; opening the panel asks for them.
"""
from PyQt5.QtCore import QRectF, Qt
from PyQt5.QtGui import QColor, QFont, QImage, QPainter
from PyQt5.QtWidgets import QGroupBox, QHBoxLayout, QLabel, QVBoxLayout, QWidget

TITLES = {"rgb": "RGB", "thermal": "Thermal"}


class ImageView(QWidget):
    """Shows one picture scaled to fit, keeping its shape; or a short message when there is none."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(240, 180)
        self.image, self._data, self.message = None, None, ""

    def show_frame(self, width, height, data):
        self._data = data       # the QImage does not copy: keep the bytes alive
        self.image = QImage(data, width, height, 3 * width, QImage.Format_RGB888)
        self.update()

    def show_message(self, text):
        self.image, self._data, self.message = None, None, text
        self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        p.fillRect(self.rect(), QColor(16, 18, 20))
        if self.image is None:
            p.setPen(QColor(150, 155, 160))
            p.setFont(QFont("Sans", 10))
            p.drawText(QRectF(self.rect()), Qt.AlignCenter | Qt.TextWordWrap, self.message)
            return
        scale = min(self.width() / self.image.width(), self.height() / self.image.height())
        width, height = self.image.width() * scale, self.image.height() * scale
        target = QRectF((self.width() - width) / 2, (self.height() - height) / 2, width, height)
        p.setRenderHint(QPainter.SmoothPixmapTransform)
        p.drawImage(target, self.image)


class CameraPanel(QGroupBox):
    def __init__(self, link, parent=None):
        super().__init__("Camera", parent)
        self.link = link
        self.views, self.infos = {}, {}
        row = QHBoxLayout(self)
        for mode, title in TITLES.items():
            column = QVBoxLayout()
            caption = QLabel(title)
            caption.setStyleSheet("font-weight: bold")
            self.views[mode], self.infos[mode] = ImageView(), QLabel("")
            column.addWidget(caption)
            column.addWidget(self.views[mode], 1)
            column.addWidget(self.infos[mode])
            row.addLayout(column, 1)
        link.enable_cameras()

    def refresh(self):
        for mode, view in self.views.items():
            frame = self.link.camera_frame(mode)
            if frame is None:
                view.show_message("waiting for the picture\n(perception starts about 10 s after take-off)")
                self.infos[mode].setText("no pictures")
            else:
                view.show_frame(*frame[:3])
                self.infos[mode].setText(f"{self.link.camera_rate(mode):.1f} pictures/s, {frame[0]}x{frame[1]}")
