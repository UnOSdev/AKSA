"""The ground station window: the map in the middle, status, detections, commands and the command log
on the right. All state lives in the GroundLink; the window only shows it and turns clicks into commands.
"""
import time

from aksa_core.polygon_coverage import shape_warnings, validate_polygon
from PyQt5.QtCore import QSize, Qt, QTimer
from PyQt5.QtGui import QColor, QIcon, QImage, QPixmap
from PyQt5.QtWidgets import (QAbstractItemView, QCheckBox, QGridLayout, QGroupBox, QHBoxLayout, QHeaderView, QLabel,
                             QListWidget, QListWidgetItem, QMainWindow, QPushButton, QSlider, QSplitter,
                             QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget)

from aksa_ground_station.camera_panel import CameraPanel
from aksa_ground_station.map_view import MapView

STATE_COLOURS = {"accepted": "#c8e6c9", "done": "#a5d6a7", "rejected": "#ffcdd2",
                 "failed": "#ffcdd2", "lost": "#ffe0b2", "sent": "#eeeeee"}
ICON_SIZE = 56


def thumbnail_icon(jpeg):
    image = QImage.fromData(jpeg, "JPG") if jpeg else QImage()
    if image.isNull():
        return QIcon()
    return QIcon(QPixmap.fromImage(image).scaled(ICON_SIZE, ICON_SIZE, Qt.KeepAspectRatio, Qt.SmoothTransformation))


def format_ms(value):
    if value is None:
        return "-"
    return f"{value:.1f} ms" if value < 1000 else f"{value / 1000:.1f} s"


class MainWindow(QMainWindow):
    def __init__(self, link):
        super().__init__()
        self.link = link
        self.setWindowTitle("AKSA ground station")
        self.resize(1280, 800)
        self.map = MapView(link)
        self.draft, self.draft_error, self.draft_warnings = [], None, []

        self.camera = CameraPanel(link)
        left = QSplitter(Qt.Vertical)
        left.addWidget(self.map)
        left.addWidget(self.camera)
        left.setStretchFactor(0, 1)
        left.setSizes([450, 350])
        split = QSplitter(Qt.Horizontal)
        split.addWidget(left)
        split.addWidget(self.build_panel())
        split.setSizes([740, 540])
        self.setCentralWidget(split)

        self.map.targetSelected.connect(self.on_map_target)
        self.map.draftChanged.connect(self.on_draft)
        self.targets_list.currentItemChanged.connect(self.on_list_target)
        self.follow_button.clicked.connect(self.on_follow)
        self.continue_button.clicked.connect(lambda: link.send_continue())
        self.return_button.clicked.connect(lambda: link.send_return())
        self.draw_button.clicked.connect(self.on_draw)
        self.cancel_button.clicked.connect(self.map.clear_draft)
        self.now_button.clicked.connect(lambda: self.apply_area(False))
        self.later_button.clicked.connect(lambda: self.apply_area(True))
        self.default_button.clicked.connect(lambda: link.send_area([]))
        self.fit_button.clicked.connect(lambda: self.map.fit())
        self.brightness_slider.valueChanged.connect(lambda v: self.map.set_brightness(v / 100.0))
        self.map_box.toggled.connect(lambda on: (setattr(self.map, "show_background", on), self.map.update()))
        self.recent_box.toggled.connect(lambda on: setattr(self.map, "max_age", 120.0 if on else None))

        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(200)
        self.map_timer = QTimer(self)
        self.map_timer.timeout.connect(self.map.update)
        self.map_timer.timeout.connect(self.camera.refresh)
        self.map_timer.start(100)
        self.refresh()

    # --- layout -------------------------------------------------------------------------------
    def build_panel(self):
        panel = QWidget()
        layout = QVBoxLayout(panel)

        status = QGroupBox("Mission")
        grid = QGridLayout(status)
        self.state_label, self.follow_label, self.area_label, self.link_label = (QLabel("-") for _ in range(4))
        for row, (name, widget) in enumerate((("State", self.state_label), ("Follow", self.follow_label),
                                              ("Area", self.area_label), ("Link", self.link_label))):
            grid.addWidget(QLabel(name + ":"), row, 0)
            grid.addWidget(widget, row, 1)
            widget.setWordWrap(True)
        layout.addWidget(status)

        targets = QGroupBox("Detections (click to select)")
        box = QVBoxLayout(targets)
        self.recent_box = QCheckBox("only targets seen in the last 2 minutes")
        box.addWidget(self.recent_box)
        self.targets_list = QListWidget()
        self.targets_list.setIconSize(QSize(ICON_SIZE, ICON_SIZE))
        self.targets_list.setMinimumHeight(190)
        box.addWidget(self.targets_list)
        layout.addWidget(targets, 3)

        commands = QGroupBox("Commands")
        row = QHBoxLayout(commands)
        self.follow_button = QPushButton("Follow selected")
        self.continue_button = QPushButton("Continue search")
        self.return_button = QPushButton("Return home")
        for button in (self.follow_button, self.continue_button, self.return_button):
            row.addWidget(button)
        layout.addWidget(commands)

        area = QGroupBox("Search area")
        column = QVBoxLayout(area)
        first = QHBoxLayout()
        self.draw_button = QPushButton("Draw new area")
        self.cancel_button = QPushButton("Cancel drawing")
        self.fit_button = QPushButton("Fit map")
        for button in (self.draw_button, self.cancel_button, self.fit_button):
            first.addWidget(button)
        second = QHBoxLayout()
        self.now_button = QPushButton("Apply now")
        self.later_button = QPushButton("Apply after this pass")
        self.default_button = QPushButton("Back to default")
        for button in (self.now_button, self.later_button, self.default_button):
            second.addWidget(button)
        self.map_box = QCheckBox("Real map background (topographic)")
        self.map_box.setChecked(True)
        self.brightness_slider = QSlider(Qt.Horizontal)
        self.brightness_slider.setRange(10, 100)
        self.brightness_slider.setValue(int(self.map.brightness * 100))
        self.brightness_slider.setToolTip("How bright the map background is")
        self.warning_label = QLabel("")
        self.warning_label.setWordWrap(True)
        column.addLayout(first)
        column.addLayout(second)
        brightness_row = QHBoxLayout()
        brightness_row.addWidget(self.map_box)
        brightness_row.addWidget(QLabel("brightness"))
        brightness_row.addWidget(self.brightness_slider, 1)
        column.addLayout(brightness_row)
        column.addWidget(self.warning_label)
        layout.addWidget(area)

        log = QGroupBox("Command log (newest first)")
        box = QVBoxLayout(log)
        self.table = QTableWidget(0, 4)
        self.table.setHorizontalHeaderLabels(["Time", "Command", "Status", "Response"])
        header = self.table.horizontalHeader()
        for column, width in ((0, 62), (2, 66), (3, 150)):
            header.setSectionResizeMode(column, QHeaderView.Fixed)
            self.table.setColumnWidth(column, width)
        header.setSectionResizeMode(1, QHeaderView.Stretch)
        self.table.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.setSelectionMode(QAbstractItemView.NoSelection)
        self.table.verticalHeader().setVisible(False)
        self.table.setMinimumHeight(160)
        box.addWidget(self.table)
        layout.addWidget(log, 2)
        return panel

    # --- actions ------------------------------------------------------------------------------
    def on_follow(self):
        if self.map.selected:
            self.link.send_follow(self.map.selected)

    def on_map_target(self, target_id):
        for i in range(self.targets_list.count()):
            if self.targets_list.item(i).data(Qt.UserRole) == target_id:
                self.targets_list.setCurrentRow(i)

    def on_list_target(self, item, _previous=None):
        if item is not None and item.data(Qt.UserRole) != self.map.selected:
            self.map.select(item.data(Qt.UserRole))

    def on_draw(self):
        self.map.start_drawing()
        self.map.setFocus()

    def on_draft(self, corners, closed):
        self.draft = corners
        self.draft_error, self.draft_warnings = None, []
        if closed:
            self.draft_error = validate_polygon(corners)
            if self.draft_error is None:
                self.draft_warnings = shape_warnings(corners)
        self.refresh_area_controls()

    def apply_area(self, after_pass):
        if self.map.draft_closed and self.draft_error is None:
            self.link.send_area(self.draft, after_pass=after_pass)
            self.map.clear_draft()

    # --- refreshing ---------------------------------------------------------------------------
    def refresh(self):
        link = self.link
        link.tick()
        status = link.status
        if not link.connected:
            self.state_label.setText("no mission_manager")
            self.link_label.setText("no status for over 3 s")
        else:
            self.state_label.setText(f"{status.state}, pass {status.pass_number}, "
                                     f"waypoint {status.waypoint_index + 1}/{status.waypoint_count}")
            self.link_label.setText(f"ok, log {link.log_path}")
            if status.follow_target:
                self.follow_label.setText(f"target #{status.follow_target}, {status.target_speed:.1f} m/s, "
                                          f"last reported {status.target_age:.0f} s ago")
            else:
                self.follow_label.setText("-")
            text = f"{len(status.polygon)} corners" if status.polygon else "default rectangle"
            if status.area_queued:
                text += ", a new area waits for the end of the pass"
            if status.predicted_outside > 1.0:
                text += f"; predicted overshoot {status.predicted_outside:.0f} m"
            self.area_label.setText(text)
        self.refresh_targets()
        self.refresh_buttons()
        self.refresh_table()

    def refresh_targets(self):
        targets = self.link.sorted_targets(self.map.max_age)
        keep = self.map.selected
        self.targets_list.blockSignals(True)
        self.targets_list.clear()
        now = time.time()
        for t in targets:
            seen = "in view" if t.age(now) < 3 else f"seen {t.age(now):.0f} s ago"
            item = QListWidgetItem(thumbnail_icon(t.thumbnail), f"{t.label} #{t.id}   {t.confidence:.2f}\n{seen}")
            item.setData(Qt.UserRole, t.id)
            if t.age(now) > 6:
                item.setForeground(QColor(130, 130, 130))
            self.targets_list.addItem(item)
            if t.id == keep:
                self.targets_list.setCurrentItem(item)
        self.targets_list.blockSignals(False)

    def refresh_buttons(self):
        connected = self.link.connected
        self.follow_button.setEnabled(connected and self.map.selected in self.link.targets)
        self.continue_button.setEnabled(connected)
        self.return_button.setEnabled(connected)
        self.default_button.setEnabled(connected)
        self.refresh_area_controls()

    def refresh_area_controls(self):
        ready = self.link.connected and self.map.draft_closed and self.draft_error is None
        self.now_button.setEnabled(ready)
        self.later_button.setEnabled(ready)
        self.cancel_button.setEnabled(self.map.draw_mode or self.map.draft_closed)
        if self.draft_error:
            self.warning_label.setText(f"Cannot use this shape: {self.draft_error}.")
        elif self.draft_warnings:
            self.warning_label.setText("Warning: " + " ".join(self.draft_warnings))
        elif self.draft and not self.map.draft_closed:
            self.warning_label.setText(f"{len(self.draft)} corners; click the first corner to close the shape.")
        elif self.map.draft_closed:
            self.warning_label.setText("Shape is fine. Apply it now or after the current pass.")
        elif not self.draft:
            status = self.link.status
            self.warning_label.setText(("Active area: " + " ".join(status.warnings))
                                       if status is not None and status.warnings else "")

    def refresh_table(self):
        records = self.link.recent_commands(40)
        self.table.setRowCount(len(records))
        for row, r in enumerate(records):
            when = time.strftime("%H:%M:%S", time.localtime(r.sent))
            retry = f" (sent {r.retransmits + 1}x)" if r.retransmits else ""
            if r.done_ms is not None:
                response = f"ack {format_ms(r.accepted_ms)}, done {format_ms(r.done_ms)}"
            elif r.accepted_ms is not None:
                response = f"ack {format_ms(r.accepted_ms)}" + (f" ({r.note})" if r.note else "")
            else:
                response = r.note or "-"
            cells = [when, r.text + retry, r.state, response]
            for col, text in enumerate(cells):
                item = QTableWidgetItem(text)
                item.setBackground(QColor(STATE_COLOURS.get(r.state, "#ffffff")))
                item.setForeground(QColor(20, 20, 20))
                self.table.setItem(row, col, item)
