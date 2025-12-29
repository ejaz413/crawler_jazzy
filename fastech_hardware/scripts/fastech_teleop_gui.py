#!/usr/bin/env python3
import sys
import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, Float64MultiArray

from PyQt5.QtWidgets import (
    QApplication,
    QWidget,
    QVBoxLayout,
    QHBoxLayout,
    QGridLayout,
    QPushButton,
    QLabel,
    QDoubleSpinBox,
    QGroupBox,
)
from PyQt5.QtCore import Qt, QTimer


class FastechTeleopNode(Node):
    def __init__(self):
        super().__init__("fastech_teleop_gui")

        # Publisher to your ForwardCommandController
        self.publisher_ = self.create_publisher(
            Float64MultiArray, "/position_controller/commands", 10
        )

        # Latest line error from vision (mm)
        self.latest_line_error_mm = 0.0

        # Subscribe to seam/line offset topic (adjust name if needed)
        self.create_subscription(
            Float64,
            "/x_line_error_mm",
            self.line_error_callback,
            10,
        )

    def line_error_callback(self, msg: Float64):
        # Just store the latest error; GUI will read it in timer
        self.latest_line_error_mm = msg.data

    def send_positions(self, positions):
        msg = Float64MultiArray()
        msg.data = list(positions)
        self.publisher_.publish(msg)


class TeleopWindow(QWidget):
    """
    Joint order: [x, y, z]
    - x, y  : linear [m]
    - z     : rotary [rad]
    """

    def __init__(self, node: FastechTeleopNode):
        super().__init__()
        self.node = node

        # Current command positions
        self.current_positions = [0.0, 0.0, 0.0]

        # Limits must match your URDF
        self.x_min, self.x_max = -0.50, 0.50
        self.y_min, self.y_max = -0.20, 0.20
        self.z_min, self.z_max = -6.283, 6.283

        # X auto scan (to/from) state
        self.x_auto_running = False
        self.x_auto_start_m = 0.0
        self.x_auto_end_m = 0.0
        self.x_auto_target = 0.0
        self.x_auto_elapsed = 0.0
        self.x_auto_period = 1.0  # seconds from start -> end

        # X line tracking state
        self.x_track_mode = False
        self.x_track_base = 0.0  # X center when tracking is enabled

        self._build_ui()
        self._update_labels()

        # Timer for control logic (auto scan + tracking)
        self.ctrl_timer = QTimer(self)
        self.ctrl_timer.setInterval(50)  # 50 ms
        self.ctrl_timer.timeout.connect(self.on_ctrl_timer)
        self.ctrl_timer.start()

    # ------------- UI BUILD -------------

    def _build_ui(self):
        self.setWindowTitle("Fastech 3-Axis Teleop + Seam Tracking")
        self.resize(520, 430)

        main_layout = QVBoxLayout()

        # ===== Axis jog controls =====
        axes_group = QGroupBox("Axis Jog")
        axes_layout = QGridLayout()

        # ---- X axis ----
        self.lbl_x = QLabel()
        self.step_x = QDoubleSpinBox()
        self.step_x.setDecimals(3)
        self.step_x.setRange(0.001, 1000.0)
        self.step_x.setSingleStep(1.0)
        self.step_x.setValue(5.0)  # mm
        self.step_x.setSuffix(" mm")

        btn_x_minus = QPushButton("X -")
        btn_x_plus = QPushButton("X +")
        btn_x_minus.clicked.connect(lambda: self.jog_x(-1))
        btn_x_plus.clicked.connect(lambda: self.jog_x(+1))

        axes_layout.addWidget(QLabel("X (linear)"), 0, 0)
        axes_layout.addWidget(self.lbl_x,            0, 1)
        axes_layout.addWidget(btn_x_minus,          0, 2)
        axes_layout.addWidget(btn_x_plus,           0, 3)
        axes_layout.addWidget(QLabel("Step:"),      0, 4)
        axes_layout.addWidget(self.step_x,          0, 5)

        # ---- Y axis ----
        self.lbl_y = QLabel()
        self.step_y = QDoubleSpinBox()
        self.step_y.setDecimals(3)
        self.step_y.setRange(0.001, 1000.0)
        self.step_y.setSingleStep(1.0)
        self.step_y.setValue(1.0)  # mm
        self.step_y.setSuffix(" mm")

        btn_y_minus = QPushButton("Y -")
        btn_y_plus = QPushButton("Y +")
        btn_y_minus.clicked.connect(lambda: self.jog_y(-1))
        btn_y_plus.clicked.connect(lambda: self.jog_y(+1))

        axes_layout.addWidget(QLabel("Y (linear)"), 1, 0)
        axes_layout.addWidget(self.lbl_y,            1, 1)
        axes_layout.addWidget(btn_y_minus,          1, 2)
        axes_layout.addWidget(btn_y_plus,           1, 3)
        axes_layout.addWidget(QLabel("Step:"),      1, 4)
        axes_layout.addWidget(self.step_y,          1, 5)

        # ---- Z axis ----
        self.lbl_z = QLabel()
        self.step_z = QDoubleSpinBox()
        self.step_z.setDecimals(2)
        self.step_z.setRange(0.1, 360.0)
        self.step_z.setSingleStep(1.0)
        self.step_z.setValue(5.0)  # deg
        self.step_z.setSuffix(" deg")

        btn_z_minus = QPushButton("Z -")
        btn_z_plus = QPushButton("Z +")
        btn_z_minus.clicked.connect(lambda: self.jog_z(-1))
        btn_z_plus.clicked.connect(lambda: self.jog_z(+1))

        axes_layout.addWidget(QLabel("Z (rotary)"), 2, 0)
        axes_layout.addWidget(self.lbl_z,            2, 1)
        axes_layout.addWidget(btn_z_minus,          2, 2)
        axes_layout.addWidget(btn_z_plus,           2, 3)
        axes_layout.addWidget(QLabel("Step:"),      2, 4)
        axes_layout.addWidget(self.step_z,          2, 5)

        axes_group.setLayout(axes_layout)
        main_layout.addWidget(axes_group)

        # ===== X axis auto to-from group =====
        auto_group = QGroupBox("X Axis Auto To-From Motion")
        auto_layout = QGridLayout()

        self.x_auto_start = QDoubleSpinBox()
        self.x_auto_start.setDecimals(3)
        self.x_auto_start.setRange(-500.0, 500.0)
        self.x_auto_start.setSingleStep(1.0)
        self.x_auto_start.setValue(0.0)
        self.x_auto_start.setSuffix(" mm")

        self.x_auto_end = QDoubleSpinBox()
        self.x_auto_end.setDecimals(3)
        self.x_auto_end.setRange(-500.0, 500.0)
        self.x_auto_end.setSingleStep(1.0)
        self.x_auto_end.setValue(100.0)
        self.x_auto_end.setSuffix(" mm")

        self.x_auto_speed = QDoubleSpinBox()
        self.x_auto_speed.setDecimals(3)
        self.x_auto_speed.setRange(0.1, 1000.0)
        self.x_auto_speed.setSingleStep(1.0)
        self.x_auto_speed.setValue(10.0)
        self.x_auto_speed.setSuffix(" mm/s")

        self.btn_x_auto = QPushButton("Start X Auto")
        self.btn_x_auto.setCheckable(True)
        self.btn_x_auto.toggled.connect(self.on_x_auto_toggled)

        auto_layout.addWidget(QLabel("Start pos:"), 0, 0)
        auto_layout.addWidget(self.x_auto_start,    0, 1)
        auto_layout.addWidget(QLabel("End pos:"),   1, 0)
        auto_layout.addWidget(self.x_auto_end,      1, 1)
        auto_layout.addWidget(QLabel("Speed:"),     2, 0)
        auto_layout.addWidget(self.x_auto_speed,    2, 1)
        auto_layout.addWidget(self.btn_x_auto,      0, 2, 3, 1)

        auto_group.setLayout(auto_layout)
        main_layout.addWidget(auto_group)

        # ===== X axis line tracking group =====
        track_group = QGroupBox("X Axis Line Tracking (Seam)")
        track_layout = QGridLayout()

        # Gain: how much X moves for each mm of error
        self.x_track_gain = QDoubleSpinBox()
        self.x_track_gain.setDecimals(3)
        self.x_track_gain.setRange(0.0, 10.0)
        self.x_track_gain.setSingleStep(0.1)
        self.x_track_gain.setValue(1.0)
        self.x_track_gain.setSuffix(" mm/mm")

        # Optional: max step per control cycle (to avoid sudden jump)
        self.x_track_max_step = QDoubleSpinBox()
        self.x_track_max_step.setDecimals(3)
        self.x_track_max_step.setRange(0.01, 100.0)
        self.x_track_max_step.setSingleStep(0.5)
        self.x_track_max_step.setValue(2.0)  # mm per 50 ms

        self.btn_x_track = QPushButton("Start X Track")
        self.btn_x_track.setCheckable(True)
        self.btn_x_track.toggled.connect(self.on_x_track_toggled)

        track_layout.addWidget(QLabel("Gain (mm/mm):"),   0, 0)
        track_layout.addWidget(self.x_track_gain,         0, 1)
        track_layout.addWidget(QLabel("Max step:"),       1, 0)
        track_layout.addWidget(self.x_track_max_step,     1, 1)
        track_layout.addWidget(QLabel("(per 50 ms)"),     1, 2)
        track_layout.addWidget(self.btn_x_track,          0, 2)

        track_group.setLayout(track_layout)
        main_layout.addWidget(track_group)

        # Reset button
        btn_reset = QPushButton("Reset all joints to 0")
        btn_reset.clicked.connect(self.reset_all)
        main_layout.addWidget(btn_reset)

        self.setLayout(main_layout)

    # ------------- HELPERS -------------

    @staticmethod
    def _clamp(v: float, vmin: float, vmax: float) -> float:
        return max(min(v, vmax), vmin)

    def _update_labels(self):
        self.lbl_x.setText(f"{self.current_positions[0]:.3f} m")
        self.lbl_y.setText(f"{self.current_positions[1]:.3f} m")
        self.lbl_z.setText(f"{math.degrees(self.current_positions[2]):.2f} deg")

    def _publish(self):
        self.node.send_positions(self.current_positions)

    def _update_and_publish(self):
        self._update_labels()
        self._publish()

    # ------------- BUTTON HANDLERS -------------

    def reset_all(self):
        # Stop auto & tracking
        if self.x_auto_running:
            self.btn_x_auto.setChecked(False)
        if self.x_track_mode:
            self.btn_x_track.setChecked(False)

        self.current_positions = [0.0, 0.0, 0.0]
        self._update_and_publish()

    def jog_x(self, direction: int):
        # If auto or tracking are running, stop them
        if self.x_auto_running:
            self.btn_x_auto.setChecked(False)
        if self.x_track_mode:
            self.btn_x_track.setChecked(False)

        step_m = self.step_x.value() * 0.001  # mm -> m
        new_pos = self.current_positions[0] + direction * step_m
        self.current_positions[0] = self._clamp(new_pos, self.x_min, self.x_max)
        self._update_and_publish()

    def jog_y(self, direction: int):
        step_m = self.step_y.value() * 0.001  # mm -> m
        new_pos = self.current_positions[1] + direction * step_m
        self.current_positions[1] = self._clamp(new_pos, self.y_min, self.y_max)
        self._update_and_publish()

    def jog_z(self, direction: int):
        step_rad = math.radians(self.step_z.value())  # deg -> rad
        new_pos = self.current_positions[2] + direction * step_rad
        self.current_positions[2] = self._clamp(new_pos, self.z_min, self.z_max)
        self._update_and_publish()

    # ------------- X AUTO TO/FRO -------------

    def on_x_auto_toggled(self, checked: bool):
        if checked:
            # Stop line tracking if running
            if self.x_track_mode:
                self.btn_x_track.setChecked(False)

            # Read and clamp start/end in meters
            start_m = self.x_auto_start.value() * 0.001
            end_m   = self.x_auto_end.value()   * 0.001

            if start_m > end_m:
                start_m, end_m = end_m, start_m

            start_m = self._clamp(start_m, self.x_min, self.x_max)
            end_m   = self._clamp(end_m,   self.x_min, self.x_max)

            self.x_auto_start_m = start_m
            self.x_auto_end_m   = end_m

            # Start at "start" and first target is "end"
            self.current_positions[0] = start_m
            self.x_auto_target = end_m
            self.x_auto_elapsed = 0.0

            # Compute stroke time from GUI "speed" (mm/s)
            dist_m  = abs(end_m - start_m)
            dist_mm = dist_m * 1000.0
            speed_mm_s = max(self.x_auto_speed.value(), 0.1)

            if dist_mm < 1e-6:
                self.x_auto_period = 1.0
            else:
                self.x_auto_period = dist_mm / speed_mm_s
                if self.x_auto_period < 0.1:
                    self.x_auto_period = 0.1

            self.x_auto_running = True
            self.btn_x_auto.setText("Stop X Auto")

            self._update_and_publish()
        else:
            self.x_auto_running = False
            self.btn_x_auto.setText("Start X Auto")

    # ------------- X LINE TRACKING -------------

    def on_x_track_toggled(self, checked: bool):
        if checked:
            # Stop auto scan if running
            if self.x_auto_running:
                self.btn_x_auto.setChecked(False)

            self.x_track_mode = True
            # Use current X as "center" position for tracking
            self.x_track_base = self.current_positions[0]
            self.btn_x_track.setText("Stop X Track")
        else:
            self.x_track_mode = False
            self.btn_x_track.setText("Start X Track")

    # ------------- CONTROL TIMER -------------

    def on_ctrl_timer(self):
        # Priority: if tracking is enabled, we do NOT run auto scan
        if self.x_track_mode:
            # Read latest error from node (mm)
            err_mm = self.node.latest_line_error_mm

            # Gain in mm/mm: how much X moves for 1 mm of seam error
            gain = self.x_track_gain.value()
            # Correction in mm:
            correction_mm = gain * err_mm
            # Convert to meters:
            desired_x = self.x_track_base + correction_mm * 0.001

            # Clamp to limits
            desired_x = self._clamp(desired_x, self.x_min, self.x_max)

            # Limit max step per cycle (to avoid violent jumps)
            max_step_m = self.x_track_max_step.value() * 0.001  # mm -> m
            delta = desired_x - self.current_positions[0]
            if delta > max_step_m:
                delta = max_step_m
            elif delta < -max_step_m:
                delta = -max_step_m

            self.current_positions[0] += delta
            # Y, Z commanded where they already are (usually moving along weld by another node)
            self._update_and_publish()
            return

        # If not tracking, maybe auto scan is ON
        if self.x_auto_running:
            self.x_auto_elapsed += self.ctrl_timer.interval() / 1000.0

            if self.x_auto_elapsed >= self.x_auto_period:
                self.x_auto_elapsed = 0.0

                if abs(self.x_auto_target - self.x_auto_start_m) < 1e-9:
                    self.x_auto_target = self.x_auto_end_m
                else:
                    self.x_auto_target = self.x_auto_start_m

                self.current_positions[0] = self.x_auto_target
                self._update_and_publish()
            return

        # If neither tracking nor auto, timer does nothing (manual jog only)
        return


def main(args=None):
    rclpy.init(args=args)
    node = FastechTeleopNode()

    app = QApplication(sys.argv)
    win = TeleopWindow(node)
    win.show()

    # Spin rclpy without blocking Qt
    ros_timer = QTimer()
    ros_timer.setInterval(10)
    ros_timer.timeout.connect(lambda: rclpy.spin_once(node, timeout_sec=0.0))
    ros_timer.start()

    try:
        app.exec_()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
