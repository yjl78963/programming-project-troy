#!/usr/bin/env python3
"""Speed display for the live demo (Kim Jaewon 12/17): current speed, target speed and driving mode
in large text, next to RViz. Read-only: subscribes to /ego/state, /control/target_speed and
/system/mode (best effort, so it never back-pressures the pipeline). Run with the demo's
ROS_DOMAIN_ID=97 ROS_LOCALHOST_ONLY=1.

    python3 scripts/speed_hud.py
"""
import sys

import rclpy
from rclpy.qos import qos_profile_sensor_data
from python_qt_binding import QtCore, QtWidgets
from pp_msgs.msg import DrivingMode, EgoState, TargetSpeed

MODES = {0: 'NORMAL', 1: 'SCHOOL ZONE', 2: 'MRM (safe stop)', 3: 'STOPPED (MRC)', 4: 'SENSOR DEGRADED'}  # ASCII: the container may lack CJK fonts


class Hud(QtWidgets.QWidget):
    def __init__(self, node):
        super().__init__()
        self.node, self.speed, self.target, self.mode, self.reason = node, None, None, None, ''
        node.create_subscription(EgoState, '/ego/state', self.on_ego, qos_profile_sensor_data)
        node.create_subscription(TargetSpeed, '/control/target_speed', self.on_target, qos_profile_sensor_data)
        node.create_subscription(DrivingMode, '/system/mode', self.on_mode, qos_profile_sensor_data)
        self.setWindowTitle('Speed')
        self.setStyleSheet('background:#101418; color:white;')
        self.big = QtWidgets.QLabel('-- km/h')
        self.big.setStyleSheet('font-size:96px; font-weight:bold;')
        self.big.setAlignment(QtCore.Qt.AlignCenter)
        self.small = QtWidgets.QLabel('')
        self.small.setStyleSheet('font-size:32px; color:#9fb3c8;')
        self.small.setAlignment(QtCore.Qt.AlignCenter)
        self.modelbl = QtWidgets.QLabel('')
        self.modelbl.setStyleSheet('font-size:32px; font-weight:bold;')
        self.modelbl.setAlignment(QtCore.Qt.AlignCenter)
        lay = QtWidgets.QVBoxLayout(self)
        for w in (self.big, self.small, self.modelbl):
            lay.addWidget(w)
        self.resize(520, 340)
        t = QtCore.QTimer(self)
        t.timeout.connect(self.tick)
        t.start(50)

    def on_ego(self, m):
        self.speed = m.speed

    def on_target(self, m):
        self.target = m.speed

    def on_mode(self, m):
        self.mode, self.reason = m.mode, m.reason

    def tick(self):
        rclpy.spin_once(self.node, timeout_sec=0.0)
        if self.speed is not None:
            self.big.setText(f'{max(self.speed, 0.0) * 3.6:.0f} km/h')
        if self.target is not None:
            self.small.setText(f'target {max(self.target, 0.0) * 3.6:.0f} km/h')
        if self.mode is not None:
            colour = '#ff6b6b' if self.mode in (2, 3, 4) else ('#ffd166' if self.mode == 1 else '#7bd389')
            self.modelbl.setStyleSheet(f'font-size:32px; font-weight:bold; color:{colour};')
            self.modelbl.setText(MODES.get(self.mode, str(self.mode)))


def main():
    rclpy.init()
    node = rclpy.create_node('speed_hud')
    app = QtWidgets.QApplication(sys.argv)
    hud = Hud(node)
    hud.show()
    try:
        app.exec_()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
