import glob, os, cv2
from PIL import Image
from transformers import CLIPModel, CLIPProcessor
from ultralytics import YOLO

# Room labels (team naming) and the description CLIP compares against
ROOMS = {
    'room_kitchen':    'a photo of a toy kitchen with a stove, sink and microwave',
    'room_market':     'a photo of a toy shop or supermarket with shelves and a shopping cart',
    'room_medical':    'a photo of a medical station with a first aid kit and medicine',
    'room_workshop':   'a photo of a workshop with tools on a workbench',
    'room_electrical': 'a photo of an electrical panel with switches and warning signs',
    'none':            'a photo of an empty wooden room or corridor',
}
KITCHEN_OBJECTS = {'microwave', 'oven', 'toaster', 'sink', 'refrigerator'}

clip = CLIPModel.from_pretrained('openai/clip-vit-base-patch32')
proc = CLIPProcessor.from_pretrained('openai/clip-vit-base-patch32')
yolo = YOLO('yolov8n.pt')

names, prompts = list(ROOMS), list(ROOMS.values())
os.makedirs('/home/agnes/room_results', exist_ok=True)

for path in sorted(glob.glob('/home/agnes/test_images/*.*')):
    img = cv2.imread(path)
    if img is None:
        continue
    name = os.path.basename(path)

    # Evidence 1: CLIP whole-picture guess
    pil = Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
    inputs = proc(text=prompts, images=pil, return_tensors='pt', padding=True)
    probs = clip(**inputs).logits_per_image.softmax(dim=1)[0].tolist()
    ranked = sorted(zip(names, probs), key=lambda x: -x[1])
    best, best_p = ranked[0]

    # Evidence 2: kitchen objects found by YOLO
    found = set()
    for box in yolo(img, verbose=False)[0].boxes:
        label = yolo.names[int(box.cls)]
        if label in KITCHEN_OBJECTS and float(box.conf) > 0.3:
            found.add(label)
            x1, y1, x2, y2 = map(int, box.xyxy[0])
            cv2.rectangle(img, (x1, y1), (x2, y2), (0, 200, 255), 3)
            cv2.putText(img, label, (x1, y1 - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 200, 255), 2)

    # Decision: confident only if CLIP is sure, or CLIP + objects agree
    if best_p > 0.6 or (best == 'room_kitchen' and found):
        verdict = best
    else:
        verdict = 'unsure - look closer'

    print(f'\n{name}: {verdict}')
    print('  CLIP:', ', '.join(f'{n} {p:.2f}' for n, p in ranked[:3]))
    print('  kitchen objects:', ', '.join(found) if found else 'none')

    cv2.putText(img, f'{verdict} ({best_p:.2f})', (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.4, (0, 255, 0), 3)
    cv2.imwrite(f'/home/agnes/room_results/{name}', img)