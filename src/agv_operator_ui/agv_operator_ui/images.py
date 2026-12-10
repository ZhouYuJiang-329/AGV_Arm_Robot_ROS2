import cv2
import numpy as np
from PyQt5.QtCore import Qt, pyqtSignal
from PyQt5.QtGui import QImage, QPixmap
from PyQt5.QtWidgets import QLabel


def decode_image(bridge, message, depth, config):
    if not depth:
        return bridge.imgmsg_to_cv2(message, 'rgb8'), None
    encodings = {'16UC1': config['depth_16u_to_mm'], '32FC1': 1000.0}
    if message.encoding not in encodings:
        raise ValueError('不支持的深度编码 ' + message.encoding)
    values = bridge.imgmsg_to_cv2(message, 'passthrough').astype(np.float32)
    values *= encodings[message.encoding]
    valid = np.isfinite(values) & (values > 0)
    values[~valid] = 0
    colors = np.clip(values * (255 / config['depth_display_max_mm']), 0, 255).astype(np.uint8)
    rgb = cv2.cvtColor(cv2.applyColorMap(colors, cv2.COLORMAP_TURBO), cv2.COLOR_BGR2RGB)
    rgb[~valid] = 0
    return rgb, values


class ImageView(QLabel):
    sample = pyqtSignal(str)

    def __init__(self, empty):
        super().__init__()
        self.setObjectName('imageViewport')
        from PyQt5.QtWidgets import QSizePolicy
        self.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        self.setMinimumSize(150, 120)
        self.setAlignment(Qt.AlignCenter)
        self.setMouseTracking(True)
        self.empty = empty
        self.rgb = self.depth = self.source = None
        self.setText(empty)

    def display(self, image):
        if image is None:
            if self.source is not None:
                self.rgb = self.depth = self.source = None
                self.clear()
            self.setText(self.empty)
            self.sample.emit('')
        elif self.rgb is not image[0]:
            self.rgb, self.depth = image
            rows, cols = self.rgb.shape[:2]
            self.source = QPixmap.fromImage(QImage(
                self.rgb.data, cols, rows, self.rgb.strides[0], QImage.Format_RGB888))
            self.fit()

    def fit(self):
        if self.source is not None:
            self.setPixmap(self.source.scaled(self.contentsRect().size(), Qt.KeepAspectRatio,
                                             Qt.SmoothTransformation))

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self.fit()

    def mouseMoveEvent(self, event):
        pixmap = self.pixmap()
        if self.depth is None or not pixmap or pixmap.isNull():
            return
        bounds = self.contentsRect()
        x = event.x() - bounds.x() - (bounds.width() - pixmap.width()) // 2
        y = event.y() - bounds.y() - (bounds.height() - pixmap.height()) // 2
        if 0 <= x < pixmap.width() and 0 <= y < pixmap.height():
            rows, cols = self.depth.shape
            value = self.depth[y * rows // pixmap.height(), x * cols // pixmap.width()]
            self.sample.emit(f'{value:.0f} mm' if value > 0 else '无测量')
        else:
            self.sample.emit('')

    def leaveEvent(self, event):
        self.sample.emit('')
        super().leaveEvent(event)
