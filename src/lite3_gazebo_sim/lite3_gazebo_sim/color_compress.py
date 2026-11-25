"""color_compress: Gazebo's colour camera as the Orbbec driver publishes it on the real dog.

  /lite3/color/image (rgb8, bridged)  ->  /camera/color/image_raw/compressed  (JPEG, quality 80)
                                          /camera/color/camera_info

Frame camera_color_optical_frame (gz_lite3 publishes it under camera_link). Like cloud_relay,
each image is restamped with the time it arrived: the stack runs on wall time, Gazebo on sim time.
The raw image is only subscribed (and so only bridged, rendered and encoded) while someone
listens to the compressed topic or camera_info.
"""

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

from .sdf_world import COLOR

FRAME = 'camera_color_optical_frame'


def camera_info(w, h, fx):
    cx, cy = (w - 1) / 2.0, (h - 1) / 2.0     # Gazebo's principal point: the image centre
    msg = CameraInfo(width=w, height=h, distortion_model='plumb_bob')
    msg.header.frame_id = FRAME
    msg.d = [0.0] * 5
    msg.k = [fx, 0.0, cx, 0.0, fx, cy, 0.0, 0.0, 1.0]
    msg.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    msg.p = [fx, 0.0, cx, 0.0, 0.0, fx, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
    return msg


class ColorCompress(Node):

    def __init__(self):
        super().__init__('color_compress')
        self.declare_parameter('jpeg_quality', 80)
        self.quality = int(self.get_parameter('jpeg_quality').value)
        self.jpg_pub = self.create_publisher(
            CompressedImage, '/camera/color/image_raw/compressed', qos_profile_sensor_data)
        self.info_pub = self.create_publisher(
            CameraInfo, '/camera/color/camera_info', qos_profile_sensor_data)
        self.info = camera_info(COLOR['width'], COLOR['height'], COLOR['fx'])
        self.sub = None
        self.count = 0
        self.create_timer(0.5, self.update_subscription)
        self.create_timer(10.0, self.report)

    def update_subscription(self):
        wanted = (self.jpg_pub.get_subscription_count() + self.info_pub.get_subscription_count()) > 0
        if wanted and self.sub is None:
            self.sub = self.create_subscription(Image, '/lite3/color/image', self.on_image,
                                                qos_profile_sensor_data)
        elif not wanted and self.sub is not None:
            self.destroy_subscription(self.sub)
            self.sub = None

    def on_image(self, msg):
        stamp = self.get_clock().now().to_msg()
        self.info.header.stamp = stamp
        self.info_pub.publish(self.info)
        if self.jpg_pub.get_subscription_count() == 0:
            return
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        img = img[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        if msg.encoding == 'rgb8':
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
        if not ok:
            return
        out = CompressedImage(format='rgb8; jpeg compressed bgr8', data=buf.tobytes())
        out.header.stamp, out.header.frame_id = stamp, FRAME
        self.jpg_pub.publish(out)
        self.count += 1

    def report(self):
        if self.count:
            self.get_logger().info(f'colour frames compressed in the last 10 s: {self.count}')
        self.count = 0


def main():
    rclpy.init()
    node = ColorCompress()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
