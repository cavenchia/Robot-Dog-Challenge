## tried to fix overdetection

import time, cv2, numpy as np
import torch
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image
from cv_bridge import CvBridge
from ultralytics import YOLO, YOLOWorld
from PIL import Image as PILImage
from transformers import CLIPModel, CLIPProcessor

# Same prompts as scene_node.py (which detected market well); only the workshop one is changed.
ROOMS = {
    'room_kitchen':    ['a toy kitchen with a stove, sink and microwave'],
    'room_market':     ['a toy shop or supermarket with shelves of toy foods and a shopping cart, has a label Market'],
    'room_medical':    ['a medical station with a first aid kit and medicine'],
    'room_workshop':   ['hand tools such as a hammer, wrench, screwdriver and pliers'],  # no "workbench" -> less wood bias
    'room_electrical': ['an electrical panel with switches and warning signs'],
    'none':            ['plywood walls, wooden floor or an empty corridor'],
}

# Key objects, 2 steps:
#  1) YOLO-World only PROPOSES boxes (its labels are unreliable on toys, so they are ignored)
#  2) CLIP looks at each cropped box and decides which room's object it is (or 'none')
PROPOSE_NAMES = ['shopping cart', 'shopping basket', 'microwave', 'stove', 'cooking pot',
                 'first aid kit', 'medicine bottle', 'hammer', 'wrench', 'toolbox',
                 'electrical panel', 'warning sign', 'toy', 'box']
OBJECT_PROMPTS = {   # what CLIP compares each crop against - describe the toys as they really look
    'room_market':     ['a toy shopping cart', 'a small plastic shopping trolley', 'a shopping basket',
                        'toy food and groceries'],
    'room_kitchen':    ['a toy microwave', 'a toy stove', 'toy pots and pans', 'a toy kitchen sink'],
    'room_medical':    ['a first aid kit', 'a red cross symbol', 'a toy doctor kit', 'medicine bottles'],
    'room_workshop':   ['a toy hammer', 'a toy wrench', 'a toy screwdriver', 'a plastic toy tool set'],
    'room_electrical': ['an electrical panel with switches', 'a high voltage warning sign'],
    'none':            ['a wooden wall', 'a wooden floor', 'a person', 'a blurry photo', 'a cardboard box'],
}
PROPOSE_CONF = 0.10  # low on purpose: YOLO-World just needs to find candidates, CLIP filters them
MAX_CROPS    = 5     # check at most this many boxes per frame (CPU time)
CROP_MIN_PROB = 0.5  # CLIP prob (summed over that room's prompts) needed to accept a crop
OBJ_HOLD_S   = 4.0   # keep an object-based room this long after the object was last seen

# Tuning knobs (watch the 'Room scores' log line while tuning)
MIN_PROB     = 0.6                       # same as scene_node.py
ROOM_MIN_PROB = {'room_workshop': 0.8}   # stricter only for the room that over-triggers
STABLE_RUNS  = 1                         # set 2 to also need the same answer twice in a row

def _emb(out):
    # transformers <5 returns a tensor, >=5 returns an output object with the projected embedding in pooler_output
    t = out if torch.is_tensor(out) else out.pooler_output
    return t / t.norm(dim=-1, keepdim=True)

class SceneNode(Node):
    def __init__(self):
        super().__init__('scene_node')
        self.latest = None
        self.bridge = CvBridge()
        self.qr = cv2.QRCodeDetector()
        self.yolo = YOLO('yolov8n.pt')
        self.clip = CLIPModel.from_pretrained('openai/clip-vit-base-patch32')
        self.proc = CLIPProcessor.from_pretrained('openai/clip-vit-base-patch32')
        self.room_names = list(ROOMS)
        prompts, self.prompt_cls = [], []
        for i, name in enumerate(self.room_names):
            prompts += [f'a photo of {p}' for p in ROOMS[name]]
            self.prompt_cls += [i] * len(ROOMS[name])
        self.prompt_cls = torch.tensor(self.prompt_cls)
        with torch.no_grad():
            t = self.clip.get_text_features(**self.proc(text=prompts, return_tensors='pt', padding=True))
        self.text_emb = _emb(t)
        self.none_idx = self.room_names.index('none')

        # YOLO-World key-object detector. Its text encoder is CLIP ViT-B/32 - the same model loaded above -
        # so we compute the class embeddings here instead of needing the separate 'clip' pip package.
        with torch.no_grad():
            o = self.clip.get_text_features(**self.proc(text=PROPOSE_NAMES, return_tensors='pt', padding=True))
        self.world = YOLOWorld('yolov8s-worldv2.pt')
        self.world.model.txt_feats = _emb(o).reshape(1, len(PROPOSE_NAMES), -1)
        self.world.model.model[-1].nc = len(PROPOSE_NAMES)
        self.world.model.names = PROPOSE_NAMES

        # CLIP prompts for judging crops
        self.obj_rooms = list(OBJECT_PROMPTS)
        prompts, idx = [], []
        for i, room in enumerate(self.obj_rooms):
            prompts += [f'a photo of {p}' for p in OBJECT_PROMPTS[room]]
            idx += [i] * len(OBJECT_PROMPTS[room])
        self.obj_prompt_room = torch.tensor(idx)
        with torch.no_grad():
            t = self.clip.get_text_features(**self.proc(text=prompts, return_tensors='pt', padding=True))
        self.obj_text_emb = _emb(t)
        self.obj_seen_t = 0.0
        self.candidate, self.streak = None, 0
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

        # Key objects: YOLO-World proposes boxes, CLIP judges each crop (a toy cart -> market, etc.)
        best_obj = self.check_objects(img)
        if best_obj:
            room, prob, (x1, y1, x2, y2) = best_obj
            self.obj_seen_t = time.time()
            self.room = f'{room} (object {prob:.2f})'
            cv2.rectangle(img, (x1, y1), (x2, y2), (255, 128, 0), 3)
            self.get_logger().info(f'Key object -> {self.room}')
        object_active = time.time() - self.obj_seen_t < OBJ_HOLD_S

        # Room type from the whole image (CLIP) - only every 2 s, and only if no key object was seen recently
        if not object_active and time.time() - self.last_clip > 2.0:
            self.last_clip = time.time()
            pil = PILImage.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
            with torch.no_grad():
                im = self.clip.get_image_features(**self.proc(images=pil, return_tensors='pt'))
            im = _emb(im)
            sims = (im @ self.text_emb.T)[0]                       # one score per prompt
            cls = torch.full((len(self.room_names),), -1.0)
            cls = cls.scatter_reduce(0, self.prompt_cls, sims, reduce='mean', include_self=False)  # avg over a room's prompts
            probs = (100 * cls).softmax(0)
            best = int(probs.argmax())

            ok = best != self.none_idx and probs[best] > ROOM_MIN_PROB.get(self.room_names[best], MIN_PROB)
            guess = self.room_names[best] if ok else 'none'
            self.streak = self.streak + 1 if guess == self.candidate else 1
            self.candidate = guess
            if self.streak >= STABLE_RUNS:
                shown = best if ok else self.none_idx
                self.room = f'{guess} {float(probs[shown]):.2f}'
            scores = ' '.join(f'{n.replace("room_", "")}={float(p):.2f}/{float(c):.3f}'
                              for n, p, c in zip(self.room_names, probs, cls))
            self.get_logger().info(f'Room scores (prob/cos): {scores} -> {self.room}')

        cv2.putText(img, self.room, (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 255, 0), 3)
        self.debug_pub.publish(self.bridge.cv2_to_imgmsg(img, 'bgr8'))

    def check_objects(self, img):
        """Return (room, prob, box) for the most confident key object in the frame, or None."""
        boxes = self.world.predict(img, conf=PROPOSE_CONF, verbose=False)[0].boxes
        h, w = img.shape[:2]
        crops, rects = [], []
        for box in sorted(boxes, key=lambda b: -float(b.conf))[:MAX_CROPS]:
            x1, y1, x2, y2 = map(int, box.xyxy[0])
            if x2 - x1 < 32 or y2 - y1 < 32:
                continue
            px, py = (x2 - x1) // 10, (y2 - y1) // 10           # a bit of context around the object
            x1, y1, x2, y2 = max(x1 - px, 0), max(y1 - py, 0), min(x2 + px, w), min(y2 + py, h)
            crops.append(PILImage.fromarray(cv2.cvtColor(img[y1:y2, x1:x2], cv2.COLOR_BGR2RGB)))
            rects.append((x1, y1, x2, y2))
            cv2.rectangle(img, (x1, y1), (x2, y2), (160, 160, 160), 1)   # grey = candidate
        if not crops:
            return None
        with torch.no_grad():
            im = _emb(self.clip.get_image_features(**self.proc(images=crops, return_tensors='pt')))
        p = (100 * im @ self.obj_text_emb.T).softmax(-1)           # [crops, prompts]
        room_p = torch.zeros(len(crops), len(self.obj_rooms)).index_add_(1, self.obj_prompt_room, p)
        best = None
        for c in range(len(crops)):
            r = int(room_p[c].argmax())
            room, prob = self.obj_rooms[r], float(room_p[c, r])
            self.get_logger().info(f'  crop {rects[c]}: {room} {prob:.2f}')
            if room != 'none' and prob > CROP_MIN_PROB and (best is None or prob > best[1]):
                best = (room, prob, rects[c])
        return best

def main():
    rclpy.init()
    rclpy.spin(SceneNode())

if __name__ == '__main__':
    main()