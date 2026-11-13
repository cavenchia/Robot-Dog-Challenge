## initial test over detect workshop

import time, cv2, numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image
from cv_bridge import CvBridge
from ultralytics import YOLO
from PIL import Image as PILImage
from transformers import CLIPModel, CLIPProcessor

ROOMS = {
    'room_kitchen':    'a photo of a toy kitchen with a stove, sink and microwave',
    'room_market':     'a photo of a toy shop or supermarket with shelves and a shopping cart',
    'room_medical':    'a photo of a medical station with a first aid kit and medicine',
    'room_workshop':   'a photo of a workshop with tools on a workbench',
    'room_electrical': 'a photo of an electrical panel with switches and warning signs',
    'none':            'a photo of plywood walls, wooden floor or an empty corridor',
}

class SceneNode(Node):
    def __init__(self):
        super().__init__('scene_node')
        self.latest = None
        self.bridge = CvBridge()
        self.qr = cv2.QRCodeDetector()
        self.yolo = YOLO('yolov8n.pt')
        self.clip = CLIPModel.from_pretrained('openai/clip-vit-base-patch32')
        self.proc = CLIPProcessor.from_pretrained('openai/clip-vit-base-patch32')
        self.room_names, self.room_prompts = list(ROOMS), list(ROOMS.values())
        self.room, self.last_clip = 'unknown', 0.0

        # LISTEN to the camera (works with live dog, rosbag or sim)
        self.create_subscription(CompressedImage, '/camera/color/image_raw/compressed',
                                 self.on_image, qos_profile_sensor_data)
        # PUBLISH a labelled image you can watch in rqt_image_view
        self.debug_pub = self.create_publisher(Image, '/scene/debug_image', 1)
        # Process 2 times per second, not every frame (saves CPU)
        self.create_timer(0.5, self.process)
        self.get_logger().info('Scene node ready, waiting for images...')

    def on_image(self, msg):
        self.latest = msg   # just keep the newest frame

    def process(self):
        if self.latest is None:
            return
        img = cv2.imdecode(np.frombuffer(self.latest.data, np.uint8), cv2.IMREAD_COLOR)
        self.latest = None

        # QR code
        text, _, _ = self.qr.detectAndDecode(img)
        if text:
            self.get_logger().info(f'QR: "{text}"')

        # Survivors (person class)
        for box in self.yolo(img, classes=[0], verbose=False)[0].boxes:
            conf = float(box.conf)
            if conf < 0.5:
                continue
            x1, y1, x2, y2 = map(int, box.xyxy[0])
            self.get_logger().info(f'Survivor seen ({conf:.2f}) at pixels ({x1},{y1})-({x2},{y2})')
            cv2.rectangle(img, (x1, y1), (x2, y2), (0, 255, 0), 3)

        # Room type: only every 2 s, CLIP is slow on a laptop CPU
        if time.time() - self.last_clip > 2.0:
            self.last_clip = time.time()
            pil = PILImage.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
            inputs = self.proc(text=self.room_prompts, images=pil, return_tensors='pt', padding=True)
            probs = self.clip(**inputs).logits_per_image.softmax(dim=1)[0].tolist()
            best = max(range(len(probs)), key=lambda i: probs[i])
            self.room = f'{self.room_names[best]} {probs[best]:.2f}' if probs[best] > 0.6 else 'unsure'
            self.get_logger().info(f'Room: {self.room}')

        cv2.putText(img, self.room, (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 255, 0), 3)
        self.debug_pub.publish(self.bridge.cv2_to_imgmsg(img, 'bgr8'))

def main():
    rclpy.init()
    rclpy.spin(SceneNode())

if __name__ == '__main__':
    main()