#!/usr/bin/env python3
import sys
import math
from dataclasses import dataclass, field
from collections import deque
import os

from PyQt6.QtCore import QTimer, Qt
from PyQt6.QtGui import QPainter, QPen, QFont, QPixmap
from PyQt6.QtWidgets import (
    QApplication, QWidget, QPushButton, QGridLayout, QLabel,
    QDoubleSpinBox, QVBoxLayout, QHBoxLayout, QCheckBox
)

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from rclpy.time import Time

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray, Bool


CMD_TOPIC = "/diff_drive_controller/cmd_vel"
ODOM_TOPIC = "/diff_drive_controller/odom"


def yaw_from_quat(x, y, z, w) -> float:
    # yaw (z-axis rotation) from quaternion, rad
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


@dataclass
class OdomState:
    ok: bool = False
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0          # rad
    v: float = 0.0            # m/s
    w: float = 0.0            # rad/s
    stamp: Time = field(default_factory=lambda: Time(seconds=0, nanoseconds=0))


class TeleopNode(Node):
    def __init__(self):
        super().__init__("teleop_pyqt_buttons")

        # --- Diff drive cmd_vel publisher ---
        qos_cmd = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.cmd_pub = self.create_publisher(TwistStamped, CMD_TOPIC, qos_cmd)

        # --- Odom subscriber ---
        qos_odom = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=50,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.odom_sub = self.create_subscription(Odometry, ODOM_TOPIC, self._on_odom, qos_odom)

        # --- Fastech axis command publishers ---
        qos_axis = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.x_cmd_pub = self.create_publisher(Float64MultiArray, "/x_axis_controller/commands", qos_axis)
        self.y_cmd_pub = self.create_publisher(Float64MultiArray, "/y_axis_controller/commands", qos_axis)
        self.z_cmd_pub = self.create_publisher(Float64MultiArray, "/z_axis_controller/commands", qos_axis)

        # NEW: X-axis tracking enable flag publisher
        self.x_track_pub = self.create_publisher(Bool, "/x_axis_tracking_enabled", qos_axis)

        # base commands
        self.target_v = 0.0   # m/s
        self.target_w = 0.0   # rad/s
        self.enabled = True

        # odom state
        self.odom = OdomState()

        # fastech last commanded positions
        self.x_cmd = 0.0  # m
        self.y_cmd = 0.0  # m
        self.z_cmd = 0.0  # rad

    # ---------- Diff drive ----------
    def publish_cmd(self):
        if not self.enabled:
            return

        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = ""

        msg.twist.linear.x = float(self.target_v)
        msg.twist.linear.y = 0.0
        msg.twist.linear.z = 0.0
        msg.twist.angular.x = 0.0
        msg.twist.angular.y = 0.0
        msg.twist.angular.z = float(self.target_w)

        self.cmd_pub.publish(msg)

    def stop_base(self):
        self.target_v = 0.0
        self.target_w = 0.0
        self.publish_cmd()

    def _on_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        t = msg.twist.twist

        self.odom.x = float(p.x)
        self.odom.y = float(p.y)
        self.odom.yaw = yaw_from_quat(q.x, q.y, q.z, q.w)
        self.odom.v = float(t.linear.x)
        self.odom.w = float(t.angular.z)
        self.odom.ok = True

        try:
            self.odom.stamp = Time.from_msg(msg.header.stamp)
        except Exception:
            self.odom.stamp = self.get_clock().now()

    # ---------- Fastech axes ----------
    def send_axis_cmd(self, axis: str, value: float):
        msg = Float64MultiArray()
        msg.data = [float(value)]

        if axis == "x":
            self.x_cmd = float(value)
            self.x_cmd_pub.publish(msg)
        elif axis == "y":
            self.y_cmd = float(value)
            self.y_cmd_pub.publish(msg)
        elif axis == "z":
            self.z_cmd = float(value)
            self.z_cmd_pub.publish(msg)

    # ---------- NEW: X-axis tracking flag ----------
    def set_x_tracking_enabled(self, enabled: bool):
        msg = Bool()
        msg.data = bool(enabled)
        self.x_track_pub.publish(msg)
        state = "ENABLED" if enabled else "DISABLED"
        self.get_logger().info(f"X-axis path tracking {state}")


class OdomCanvas(QWidget):
    """
    Simple 2D map:
      - grid
      - path trail
      - robot triangle using yaw
    World unit: meters (odom frame)
    """
    def __init__(self, node: TeleopNode):
        super().__init__()
        self.node = node

        self.setMinimumHeight(320)
        self.setMinimumWidth(320)

        self.follow_robot = True
        self.px_per_m = 200.0  # zoom
        self.max_points = 2000
        self.path = deque(maxlen=self.max_points)  # (x, y)
        self.last_added = None

        # robot drawing size (meters)
        self.robot_len_m = 0.20
        self.robot_w_m = 0.12

    def clear_path(self):
        self.path.clear()
        self.last_added = None
        self.update()

    def set_follow(self, follow: bool):
        self.follow_robot = bool(follow)
        self.update()

    def set_zoom(self, px_per_m: float):
        self.px_per_m = max(10.0, float(px_per_m))
        self.update()

    def _world_to_screen(self, x, y, cx_w, cy_w):
        # center world (cx_w, cy_w) -> center of widget
        w = self.width()
        h = self.height()
        sx = (x - cx_w) * self.px_per_m + w * 0.5
        sy = (-(y - cy_w)) * self.px_per_m + h * 0.5  # invert Y for screen
        return sx, sy

    def _maybe_append_point(self, x, y):
        # reduce point spam: only add if moved enough
        if self.last_added is None:
            self.path.append((x, y))
            self.last_added = (x, y)
            return
        lx, ly = self.last_added
        if (x - lx) ** 2 + (y - ly) ** 2 >= (0.002 ** 2):  # 2 mm threshold
            self.path.append((x, y))
            self.last_added = (x, y)

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)

        # background
        painter.fillRect(self.rect(), Qt.GlobalColor.white)

        od = self.node.odom
        if od.ok:
            self._maybe_append_point(od.x, od.y)

        # decide center
        if self.follow_robot and od.ok:
            cx_w, cy_w = od.x, od.y
        else:
            cx_w, cy_w = 0.0, 0.0

        # draw grid
        self._draw_grid(painter, cx_w, cy_w)

        # draw axes (world origin)
        self._draw_axes(painter, cx_w, cy_w)

        # draw path
        self._draw_path(painter, cx_w, cy_w)

        # draw robot
        if od.ok:
            self._draw_robot(painter, od.x, od.y, od.yaw, cx_w, cy_w)

        # overlay text
        painter.setPen(QPen(Qt.GlobalColor.black, 1))
        painter.setFont(QFont("Monospace", 9))
        painter.drawText(8, 16, f"zoom: {self.px_per_m:.0f} px/m  follow: {self.follow_robot}")

        painter.end()

    def _draw_grid(self, painter, cx_w, cy_w):
        w = self.width()
        h = self.height()

        minor_step = 0.1
        major_step = 1.0

        draw_minor = self.px_per_m >= 80.0

        half_w_m = (w * 0.5) / self.px_per_m
        half_h_m = (h * 0.5) / self.px_per_m
        x_min = cx_w - half_w_m
        x_max = cx_w + half_w_m
        y_min = cy_w - half_h_m
        y_max = cy_w + half_h_m

        def frange_start(step, vmin):
            return math.floor(vmin / step) * step

        # minor
        if draw_minor:
            painter.setPen(QPen(Qt.GlobalColor.lightGray, 1))
            xs = frange_start(minor_step, x_min)
            while xs <= x_max:
                x1, y1 = self._world_to_screen(xs, y_min, cx_w, cy_w)
                x2, y2 = self._world_to_screen(xs, y_max, cx_w, cy_w)
                painter.drawLine(int(x1), int(y1), int(x2), int(y2))
                xs += minor_step

            ys = frange_start(minor_step, y_min)
            while ys <= y_max:
                x1, y1 = self._world_to_screen(x_min, ys, cx_w, cy_w)
                x2, y2 = self._world_to_screen(x_max, ys, cx_w, cy_w)
                painter.drawLine(int(x1), int(y1), int(x2), int(y2))
                ys += minor_step

        # major
        painter.setPen(QPen(Qt.GlobalColor.gray, 1))
        xs = frange_start(major_step, x_min)
        while xs <= x_max:
            x1, y1 = self._world_to_screen(xs, y_min, cx_w, cy_w)
            x2, y2 = self._world_to_screen(xs, y_max, cx_w, cy_w)
            painter.drawLine(int(x1), int(y1), int(x2), int(y2))
            xs += major_step

        ys = frange_start(major_step, y_min)
        while ys <= y_max:
            x1, y1 = self._world_to_screen(x_min, ys, cx_w, cy_w)
            x2, y2 = self._world_to_screen(x_max, ys, cx_w, cy_w)
            painter.drawLine(int(x1), int(y1), int(x2), int(y2))
            ys += major_step

    def _draw_axes(self, painter, cx_w, cy_w):
        painter.setPen(QPen(Qt.GlobalColor.black, 2))

        # x-axis (y=0)
        x1, y1 = self._world_to_screen(-1e6, 0.0, cx_w, cy_w)
        x2, y2 = self._world_to_screen(+1e6, 0.0, cx_w, cy_w)
        painter.drawLine(int(x1), int(y1), int(x2), int(y2))

        # y-axis (x=0)
        x1, y1 = self._world_to_screen(0.0, -1e6, cx_w, cy_w)
        x2, y2 = self._world_to_screen(0.0, +1e6, cx_w, cy_w)
        painter.drawLine(int(x1), int(y1), int(x2), int(y2))

    def _draw_path(self, painter, cx_w, cy_w):
        if len(self.path) < 2:
            return
        painter.setPen(QPen(Qt.GlobalColor.blue, 2))

        prev = None
        for (x, y) in self.path:
            sx, sy = self._world_to_screen(x, y, cx_w, cy_w)
            if prev is not None:
                painter.drawLine(int(prev[0]), int(prev[1]), int(sx), int(sy))
            prev = (sx, sy)

    def _draw_robot(self, painter, x, y, yaw, cx_w, cy_w):
        L = self.robot_len_m
        W = self.robot_w_m

        pts = [
            (+L * 0.5, 0.0),        # front
            (-L * 0.5, +W * 0.5),   # rear-left
            (-L * 0.5, -W * 0.5),   # rear-right
        ]

        cy = math.cos(yaw)
        sy = math.sin(yaw)

        screen_pts = []
        for px, py in pts:
            wx = x + (px * cy - py * sy)
            wy = y + (px * sy + py * cy)
            sx1, sy1 = self._world_to_screen(wx, wy, cx_w, cy_w)
            screen_pts.append((sx1, sy1))

        painter.setPen(QPen(Qt.GlobalColor.red, 2))
        painter.drawLine(int(screen_pts[0][0]), int(screen_pts[0][1]),
                         int(screen_pts[1][0]), int(screen_pts[1][1]))
        painter.drawLine(int(screen_pts[1][0]), int(screen_pts[1][1]),
                         int(screen_pts[2][0]), int(screen_pts[2][1]))
        painter.drawLine(int(screen_pts[2][0]), int(screen_pts[2][1]),
                         int(screen_pts[0][0]), int(screen_pts[0][1]))

        cx_s, cy_s = self._world_to_screen(x, y, cx_w, cy_w)
        painter.setPen(QPen(Qt.GlobalColor.red, 6))
        painter.drawPoint(int(cx_s), int(cy_s))


class TeleopUI(QWidget):
    def __init__(self, node: TeleopNode):
        super().__init__()
        self.node = node
        self.setWindowTitle("Crawler Teleop + Fastech Axes")

        # Make window fit screen & start maximized
        screen = QApplication.primaryScreen()
        if screen is not None:
            geom = screen.availableGeometry()
            self.setGeometry(geom)

        # ---- speed controls (base) ----
        self.v_step = QDoubleSpinBox()
        self.v_step.setRange(0.001, 1.0)
        self.v_step.setSingleStep(0.005)
        self.v_step.setValue(0.01)

        self.v_max = QDoubleSpinBox()
        self.v_max.setRange(0.01, 2.0)
        self.v_max.setSingleStep(0.01)
        self.v_max.setValue(0.05)

        self.w_step = QDoubleSpinBox()
        self.w_step.setRange(0.001, 5.0)
        self.w_step.setSingleStep(0.01)
        self.w_step.setValue(0.05)

        self.w_max = QDoubleSpinBox()
        self.w_max.setRange(0.01, 10.0)
        self.w_max.setSingleStep(0.05)
        self.w_max.setValue(0.20)

        # ---- Fastech Axis controls ----
        # X axis (m)
        self.x_target = QDoubleSpinBox()
        self.x_target.setRange(-0.5, 0.5)
        self.x_target.setDecimals(4)
        self.x_target.setSingleStep(0.001)
        self.x_target.setValue(0.0)
        self.x_step = QDoubleSpinBox()
        self.x_step.setRange(0.0001, 0.1)
        self.x_step.setDecimals(4)
        self.x_step.setSingleStep(0.001)
        self.x_step.setValue(0.005)
        self.btn_x_minus = QPushButton("X -")
        self.btn_x_plus = QPushButton("X +")
        self.btn_x_go = QPushButton("X Go")

        # NEW: X-axis tracking toggle button
        self.btn_x_track = QPushButton("Track X Path")
        self.btn_x_track.setCheckable(True)
        self.btn_x_track.setStyleSheet(
            "QPushButton:checked { background-color: #66cc66; }"
        )
        self.btn_x_track.toggled.connect(self._on_x_track_toggled)

        # Y axis (m)
        self.y_target = QDoubleSpinBox()
        self.y_target.setRange(-0.2, 0.2)
        self.y_target.setDecimals(4)
        self.y_target.setSingleStep(0.001)
        self.y_target.setValue(0.0)
        self.y_step = QDoubleSpinBox()
        self.y_step.setRange(0.0001, 0.1)
        self.y_step.setDecimals(4)
        self.y_step.setSingleStep(0.001)
        self.y_step.setValue(0.005)
        self.btn_y_minus = QPushButton("Y -")
        self.btn_y_plus = QPushButton("Y +")
        self.btn_y_go = QPushButton("Y Go")

        # Z axis (rad)
        self.z_target = QDoubleSpinBox()
        self.z_target.setRange(-6.283, 6.283)
        self.z_target.setDecimals(3)
        self.z_target.setSingleStep(0.01)
        self.z_target.setValue(0.0)
        self.z_step = QDoubleSpinBox()
        self.z_step.setRange(0.001, 1.0)
        self.z_step.setDecimals(3)
        self.z_step.setSingleStep(0.01)
        self.z_step.setValue(0.05)
        self.btn_z_minus = QPushButton("Z -")
        self.btn_z_plus = QPushButton("Z +")
        self.btn_z_go = QPushButton("Z Go")

        # ---- map controls
        self.follow_cb = QCheckBox("Follow robot")
        self.follow_cb.setChecked(True)

        self.zoom = QDoubleSpinBox()
        self.zoom.setRange(10.0, 2000.0)
        self.zoom.setSingleStep(50.0)
        self.zoom.setValue(200.0)
        self.zoom.setSuffix(" px/m")

        self.btn_clear = QPushButton("Clear Path")

        # ---- base teleop buttons
        self.btn_fwd = QPushButton("W\nForward")
        self.btn_back = QPushButton("S\nBackward")
        self.btn_left = QPushButton("A\nTurn Left")
        self.btn_right = QPushButton("D\nTurn Right")
        self.btn_stop = QPushButton("SPACE\nSTOP")

        # ---- status labels
        self.cmd_label = QLabel("cmd: v=0.000 m/s, w=0.000 rad/s")
        self.odom_xy = QLabel("odom: x=---, y=---")
        self.odom_yaw = QLabel("yaw: --- deg")
        self.odom_twist = QLabel("vel: v=--- m/s, w=--- rad/s")
        self.odom_age = QLabel("odom: waiting...")
        self.fastech_label = QLabel("Fastech cmd: x=0.0000 m, y=0.0000 m, z=0.000 rad")

        # ---- map canvas
        self.canvas = OdomCanvas(node)

        # ---- layouts ----
        # Header: logo + title
        header = QHBoxLayout()
        logo_label = QLabel()
        logo_path = os.path.join(os.path.dirname(__file__), "image.png")
        if os.path.exists(logo_path):
            pix = QPixmap(logo_path)
            if not pix.isNull():
                pix = pix.scaledToHeight(128, Qt.TransformationMode.SmoothTransformation)
                logo_label.setPixmap(pix)
        logo_label.setAlignment(Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter)

        title_label = QLabel("Crawler")
        title_font = title_label.font()
        title_font.setPointSize(16)
        title_font.setBold(True)
        title_label.setFont(title_font)

        header.addWidget(logo_label)
        header.addSpacing(12)
        header.addWidget(title_label)
        header.addStretch(1)

        cfg = QGridLayout()
        cfg.addWidget(QLabel("v_step (m/s)"), 0, 0)
        cfg.addWidget(self.v_step, 0, 1)
        cfg.addWidget(QLabel("v_max (m/s)"), 0, 2)
        cfg.addWidget(self.v_max, 0, 3)
        cfg.addWidget(QLabel("w_step (rad/s)"), 1, 0)
        cfg.addWidget(self.w_step, 1, 1)
        cfg.addWidget(QLabel("w_max (rad/s)"), 1, 2)
        cfg.addWidget(self.w_max, 1, 3)

        grid = QGridLayout()
        grid.addWidget(self.btn_fwd, 0, 1)
        grid.addWidget(self.btn_left, 1, 0)
        grid.addWidget(self.btn_stop, 1, 1)
        grid.addWidget(self.btn_right, 1, 2)
        grid.addWidget(self.btn_back, 2, 1)

        # Fastech axes layout
        axes = QGridLayout()
        row = 0
        axes.addWidget(QLabel("X (m)"), row, 0)
        axes.addWidget(self.x_target, row, 1)
        axes.addWidget(QLabel("step"), row, 2)
        axes.addWidget(self.x_step, row, 3)
        axes.addWidget(self.btn_x_minus, row, 4)
        axes.addWidget(self.btn_x_plus, row, 5)
        axes.addWidget(self.btn_x_go, row, 6)
        axes.addWidget(self.btn_x_track, row, 7)  # NEW: tracking button

        row += 1
        axes.addWidget(QLabel("Y (m)"), row, 0)
        axes.addWidget(self.y_target, row, 1)
        axes.addWidget(QLabel("step"), row, 2)
        axes.addWidget(self.y_step, row, 3)
        axes.addWidget(self.btn_y_minus, row, 4)
        axes.addWidget(self.btn_y_plus, row, 5)
        axes.addWidget(self.btn_y_go, row, 6)

        row += 1
        axes.addWidget(QLabel("Z (rad)"), row, 0)
        axes.addWidget(self.z_target, row, 1)
        axes.addWidget(QLabel("step"), row, 2)
        axes.addWidget(self.z_step, row, 3)
        axes.addWidget(self.btn_z_minus, row, 4)
        axes.addWidget(self.btn_z_plus, row, 5)
        axes.addWidget(self.btn_z_go, row, 6)

        map_ctrl = QHBoxLayout()
        map_ctrl.addWidget(self.follow_cb)
        map_ctrl.addWidget(QLabel("Zoom:"))
        map_ctrl.addWidget(self.zoom)
        map_ctrl.addStretch(1)
        map_ctrl.addWidget(self.btn_clear)

        root = QVBoxLayout()
        root.addLayout(header)
        root.addSpacing(8)
        root.addLayout(cfg)
        root.addLayout(grid)
        root.addWidget(self.cmd_label)
        root.addWidget(self.odom_xy)
        root.addWidget(self.odom_yaw)
        root.addWidget(self.odom_twist)
        root.addWidget(self.odom_age)
        root.addSpacing(12)
        root.addLayout(axes)
        root.addWidget(self.fastech_label)
        root.addSpacing(8)
        root.addLayout(map_ctrl)
        root.addWidget(self.canvas)
        self.setLayout(root)

        # ---- base teleop buttons (hold-to-move) ----
        self.btn_fwd.pressed.connect(lambda: self._set_v(+1))
        self.btn_fwd.released.connect(self._stop_base)

        self.btn_back.pressed.connect(lambda: self._set_v(-1))
        self.btn_back.released.connect(self._stop_base)

        self.btn_left.pressed.connect(lambda: self._set_w(+1))
        self.btn_left.released.connect(self._stop_base)

        self.btn_right.pressed.connect(lambda: self._set_w(-1))
        self.btn_right.released.connect(self._stop_base)

        self.btn_stop.clicked.connect(self._stop_base)

        # ---- Fastech axis signals ----
        self.btn_x_minus.clicked.connect(lambda: self._jog_axis("x", -1))
        self.btn_x_plus.clicked.connect(lambda: self._jog_axis("x", +1))
        self.btn_x_go.clicked.connect(lambda: self._axis_go("x"))

        self.btn_y_minus.clicked.connect(lambda: self._jog_axis("y", -1))
        self.btn_y_plus.clicked.connect(lambda: self._jog_axis("y", +1))
        self.btn_y_go.clicked.connect(lambda: self._axis_go("y"))

        self.btn_z_minus.clicked.connect(lambda: self._jog_axis("z", -1))
        self.btn_z_plus.clicked.connect(lambda: self._jog_axis("z", +1))
        self.btn_z_go.clicked.connect(lambda: self._axis_go("z"))

        # ---- map controls ----
        self.follow_cb.toggled.connect(self.canvas.set_follow)
        self.zoom.valueChanged.connect(self.canvas.set_zoom)
        self.btn_clear.clicked.connect(self.canvas.clear_path)

        # publish timer (20 Hz)
        self.pub_timer = QTimer(self)
        self.pub_timer.setInterval(50)
        self.pub_timer.timeout.connect(self.node.publish_cmd)
        self.pub_timer.start()

        # UI refresh timer (10 Hz)
        self.ui_timer = QTimer(self)
        self.ui_timer.setInterval(100)
        self.ui_timer.timeout.connect(self._refresh_ui)
        self.ui_timer.start()

        # canvas refresh timer (30 Hz)
        self.canvas_timer = QTimer(self)
        self.canvas_timer.setInterval(33)
        self.canvas_timer.timeout.connect(self.canvas.update)
        self.canvas_timer.start()

        self._update_cmd_label()
        self._update_fastech_label()

    # -------- base helpers --------
    def _clamp(self, x, x_max):
        return max(-x_max, min(x_max, x))

    def _set_v(self, sign):
        v = sign * float(self.v_step.value())
        v = self._clamp(v, float(self.v_max.value()))
        self.node.target_v = v
        self.node.target_w = 0.0
        self._update_cmd_label()

    def _set_w(self, sign):
        w = sign * float(self.w_step.value())
        w = self._clamp(w, float(self.w_max.value()))
        self.node.target_v = 0.0
        self.node.target_w = w
        self._update_cmd_label()

    def _stop_base(self):
        self.node.stop_base()
        self._update_cmd_label()

    def _update_cmd_label(self):
        self.cmd_label.setText(f"cmd: v={self.node.target_v:.3f} m/s, w={self.node.target_w:.3f} rad/s")

    # -------- fastech helpers --------
    def _axis_go(self, axis: str):
        if axis == "x":
            val = float(self.x_target.value())
        elif axis == "y":
            val = float(self.y_target.value())
        else:  # z
            val = float(self.z_target.value())

        self.node.send_axis_cmd(axis, val)
        self._update_fastech_label()

    def _jog_axis(self, axis: str, sign: int):
        if axis == "x":
            step = float(self.x_step.value())
            self.x_target.setValue(self.x_target.value() + sign * step)
        elif axis == "y":
            step = float(self.y_step.value())
            self.y_target.setValue(self.y_target.value() + sign * step)
        else:  # z
            step = float(self.z_step.value())
            self.z_target.setValue(self.z_target.value() + sign * step)

        self._axis_go(axis)

    def _update_fastech_label(self):
        self.fastech_label.setText(
            f"Fastech cmd: x={self.node.x_cmd:.4f} m, "
            f"y={self.node.y_cmd:.4f} m, "
            f"z={self.node.z_cmd:.3f} rad"
        )

    # -------- NEW: X tracking button slot --------
    def _on_x_track_toggled(self, checked: bool):
        self.node.set_x_tracking_enabled(checked)
        if checked:
            self.btn_x_track.setText("Tracking X Path (ON)")
        else:
            self.btn_x_track.setText("Track X Path")

    # -------- UI refresh --------
    def _refresh_ui(self):
        od = self.node.odom
        if not od.ok:
            self.odom_age.setText("odom: waiting...")
            return

        yaw_deg = od.yaw * 180.0 / math.pi
        self.odom_xy.setText(f"odom: x={od.x:.3f} m, y={od.y:.3f} m")
        self.odom_yaw.setText(f"yaw: {yaw_deg:.1f} deg")
        self.odom_twist.setText(f"vel: v={od.v:.3f} m/s, w={od.w:.3f} rad/s")

        now = self.node.get_clock().now()
        age_ms = (now - od.stamp).nanoseconds / 1e6 if od.stamp.nanoseconds else 0.0
        self.odom_age.setText(f"odom: OK  (age {age_ms:.0f} ms)")

    def closeEvent(self, event):
        self.node.stop_base()
        super().closeEvent(event)


def main():
    rclpy.init()
    node = TeleopNode()

    app = QApplication(sys.argv)
    ui = TeleopUI(node)
    ui.showMaximized()  # ensure it fills the screen

    # ROS spin inside Qt loop
    spin_timer = QTimer()
    spin_timer.setInterval(10)
    spin_timer.timeout.connect(lambda: rclpy.spin_once(node, timeout_sec=0.0))
    spin_timer.start()

    code = app.exec()

    node.stop_base()
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
