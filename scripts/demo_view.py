#!/usr/bin/env python3
"""One demo window (Kim Jaewon 12/17): the front camera with speed, target speed and driving mode
drawn on top. Read-only, best-effort subscriptions (never back-pressures the pipeline). Resize or
maximize freely; F11 or double-click toggles full screen, Esc leaves it. Run with the demo's
ROS_DOMAIN_ID=97 ROS_LOCALHOST_ONLY=1.

    python3 scripts/demo_view.py
"""
import sys

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from python_qt_binding import QtCore, QtGui, QtWidgets
from sensor_msgs.msg import Image
from pp_msgs.msg import DrivingMode, EgoState, TargetSpeed

# ASCII labels: the container may lack CJK fonts
MODES = {0: ('NORMAL', '#7bd389'), 1: ('SCHOOL ZONE', '#ffd166'), 2: ('MRM  safe stop', '#ff6b6b'),
         3: ('STOPPED (MRC)', '#ff6b6b'), 4: ('SENSOR DEGRADED', '#ff6b6b')}
CHANNELS = {'bgr8': 3, 'rgb8': 3, 'bgra8': 4, 'rgba8': 4}


class View(QtWidgets.QWidget):
    def __init__(self, node):
        super().__init__()
        self.node, self.frame, self.speed, self.target, self.mode = node, None, None, None, None
        node.create_subscription(Image, '/ego/camera/front/image_raw', self.on_image, qos_profile_sensor_data)
        node.create_subscription(EgoState, '/ego/state', self.on_ego, qos_profile_sensor_data)
        node.create_subscription(TargetSpeed, '/control/target_speed', self.on_target, qos_profile_sensor_data)
        node.create_subscription(DrivingMode, '/system/mode', self.on_mode, qos_profile_sensor_data)
        self.setWindowTitle('Demo view')
        self.resize(1280, 720)
        t = QtCore.QTimer(self)
        t.timeout.connect(self.tick)
        t.start(30)

    def on_image(self, m):
        c = CHANNELS.get(m.encoding)
        if c is None:
            return
        a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width*c].reshape(m.height, m.width, c)
        a = a[:, :, :3] if m.encoding.startswith('rgb') else a[:, :, 2::-1]   # to RGB
        a = np.ascontiguousarray(a)
        self.frame = QtGui.QImage(a.data, m.width, m.height, 3*m.width, QtGui.QImage.Format_RGB888).copy()

    def on_ego(self, m):
        self.speed = m.speed

    def on_target(self, m):
        self.target = m.speed

    def on_mode(self, m):
        self.mode = m.mode

    def tick(self):
        rclpy.spin_once(self.node, timeout_sec=0.0)
        rclpy.spin_once(self.node, timeout_sec=0.0)
        self.update()

    def paintEvent(self, _):
        p = QtGui.QPainter(self)
        p.fillRect(self.rect(), QtGui.QColor('#101418'))
        if self.frame is not None:
            img = self.frame.scaled(self.size(), QtCore.Qt.KeepAspectRatio, QtCore.Qt.SmoothTransformation)
            x, y = (self.width()-img.width())//2, (self.height()-img.height())//2
            p.drawImage(x, y, img)
        else:
            p.setPen(QtGui.QColor('#9fb3c8'))
            p.setFont(QtGui.QFont('Sans', 24))
            p.drawText(self.rect(), QtCore.Qt.AlignCenter, 'waiting for the camera ...')
        # speed box, bottom left, scaled with the window
        k = max(0.5, min(self.width()/1280, self.height()/720))
        w, h = int(430*k), int(190*k)
        box = QtCore.QRect(int(20*k), self.height()-h-int(20*k), w, h)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        p.setBrush(QtGui.QColor(10, 14, 20, 190))
        p.setPen(QtCore.Qt.NoPen)
        p.drawRoundedRect(box, 14*k, 14*k)
        p.setPen(QtGui.QColor('white'))
        f = QtGui.QFont('Sans')
        f.setBold(True)
        f.setPixelSize(int(78*k))
        p.setFont(f)
        spd = '--' if self.speed is None else f'{max(self.speed, 0.0)*3.6:.0f}'
        p.drawText(box.adjusted(int(22*k), int(8*k), 0, 0), QtCore.Qt.AlignLeft | QtCore.Qt.AlignTop, f'{spd} km/h')
        f.setBold(False)
        f.setPixelSize(int(28*k))
        p.setFont(f)
        p.setPen(QtGui.QColor('#9fb3c8'))
        tgt = '--' if self.target is None else f'{max(self.target, 0.0)*3.6:.0f}'
        p.drawText(box.adjusted(int(24*k), int(100*k), 0, 0), QtCore.Qt.AlignLeft | QtCore.Qt.AlignTop, f'target {tgt} km/h')
        if self.mode is not None:
            name, colour = MODES.get(self.mode, (str(self.mode), 'white'))
            f.setBold(True)
            f.setPixelSize(int(30*k))
            p.setFont(f)
            p.setPen(QtGui.QColor(colour))
            p.drawText(box.adjusted(int(24*k), int(140*k), 0, 0), QtCore.Qt.AlignLeft | QtCore.Qt.AlignTop, name)
        p.end()

    def toggle(self):
        self.showNormal() if self.isFullScreen() else self.showFullScreen()

    def keyPressEvent(self, e):
        if e.key() == QtCore.Qt.Key_F11:
            self.toggle()
        elif e.key() == QtCore.Qt.Key_Escape and self.isFullScreen():
            self.showNormal()

    def mouseDoubleClickEvent(self, _):
        self.toggle()


def main():
    import signal
    signal.signal(signal.SIGINT, signal.SIG_DFL)   # Ctrl+C closes the window (Qt would swallow it)
    rclpy.init()
    node = rclpy.create_node('demo_view')
    app = QtWidgets.QApplication(sys.argv)
    v = View(node)
    v.show()
    try:
        app.exec_()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
