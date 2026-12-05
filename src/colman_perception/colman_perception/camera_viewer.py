"""A window that shows any camera image topic, picked from a dropdown.

The dropdown lists every sensor_msgs/Image topic that currently has a publisher. It
updates itself, so a camera that starts later appears and one that is unplugged goes
away. rqt_image_view does neither (and crashed switching to the wrist camera here).

    ros2 run colman_perception camera_viewer [topic]
"""

import sys

import cv2
import numpy as np
import rclpy
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QImage, QPixmap
from PyQt5.QtWidgets import QApplication, QComboBox, QLabel, QVBoxLayout, QWidget
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

IMAGE_TYPE = "sensor_msgs/msg/Image"
LIST_REFRESH_MS = 1000
DRAW_MS = 40  # 25 fps is plenty to look at
MAX_SHOWN_WIDTH = 1280  # frames are shrunk before drawing; 4K is slow to paint
NO_TOPIC = "(waiting for a camera)"


def to_bgr(msg):
    """The message as an 8-bit BGR image, or None for an encoding we do not show."""
    channels = {"bgr8": 3, "rgb8": 3, "mono8": 1}.get(msg.encoding)
    if channels is None:
        return None
    data = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    data = data[:, : msg.width * channels]
    if channels == 1:
        return cv2.cvtColor(data, cv2.COLOR_GRAY2BGR)
    image = data.reshape(msg.height, msg.width, 3)
    return image if msg.encoding == "bgr8" else cv2.cvtColor(image, cv2.COLOR_RGB2BGR)


class Viewer(QWidget):
    def __init__(self, node, first_topic=None):
        super().__init__()
        self.node = node
        self.subscription = None
        self.topic = None
        self.latest = None
        self.wanted = first_topic  # the topic to show once it exists
        self.setWindowTitle("cameras")
        self.picker = QComboBox()
        self.picture = QLabel(NO_TOPIC)
        self.picture.setAlignment(Qt.AlignCenter)
        self.picture.setMinimumSize(640, 360)
        layout = QVBoxLayout(self)
        layout.addWidget(self.picker)
        layout.addWidget(self.picture, 1)
        self.picker.activated.connect(self.on_picked)
        self.refresh_list()
        for interval, tick in (
            (LIST_REFRESH_MS, self.refresh_list),
            (DRAW_MS, self.draw),
        ):
            timer = QTimer(self)
            timer.timeout.connect(tick)
            timer.start(interval)
        spin = QTimer(self)
        spin.timeout.connect(lambda: rclpy.spin_once(node, timeout_sec=0))
        spin.start(5)

    def image_topics(self):
        return sorted(
            name
            for name, types in self.node.get_topic_names_and_types()
            if IMAGE_TYPE in types and self.node.count_publishers(name) > 0
        )

    def refresh_list(self):
        topics = self.image_topics()
        shown = [self.picker.itemText(i) for i in range(self.picker.count())]
        if topics != shown:
            self.picker.blockSignals(True)
            self.picker.clear()
            self.picker.addItems(topics)
            if self.topic in topics:
                self.picker.setCurrentText(self.topic)
            elif self.wanted in topics:
                self.picker.setCurrentText(self.wanted)
            self.picker.blockSignals(False)
        if topics and self.topic is None:
            # nothing picked yet: take the wanted topic, else the first one
            self.select(self.picker.currentText())
        elif self.topic is not None and self.topic not in topics:
            self.latest = None
            self.picture.setText(f"{self.topic} is gone; waiting for it")
            self.picture.setPixmap(QPixmap())
        elif self.topic in topics and self.latest is None and self.subscription is None:
            self.select(self.topic)

    def on_picked(self, _index):
        self.select(self.picker.currentText())
        self.wanted = self.topic

    def select(self, topic):
        if self.subscription is not None:
            self.node.destroy_subscription(self.subscription)
        self.topic, self.latest = topic, None
        self.subscription = self.node.create_subscription(
            Image, topic, self.on_image, qos_profile_sensor_data
        )
        self.picture.setText(f"waiting for frames on {topic}")
        self.picture.setPixmap(QPixmap())

    def on_image(self, msg):
        self.latest = msg  # converted in draw(), only as often as it is drawn

    def draw(self):
        msg, self.latest = self.latest, None
        if msg is None:
            return
        image = to_bgr(msg)
        if image is None:
            self.picture.setText(f"cannot show {msg.encoding} images")
            return
        if image.shape[1] > MAX_SHOWN_WIDTH:
            scale = MAX_SHOWN_WIDTH / image.shape[1]
            image = cv2.resize(
                image, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA
            )
        image = np.ascontiguousarray(image[:, :, ::-1])  # to RGB
        height, width = image.shape[:2]
        frame = QImage(image.data, width, height, 3 * width, QImage.Format_RGB888)
        self.picture.setPixmap(
            QPixmap.fromImage(frame).scaled(
                self.picture.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation
            )
        )


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--ros-args")]
    rclpy.init()
    node = Node("camera_viewer")
    app = QApplication(sys.argv[:1])
    viewer = Viewer(node, args[0] if args else None)
    viewer.resize(1280, 760)
    viewer.show()
    try:
        app.exec_()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
