import cv2, glob, os
from ultralytics import YOLO

qr = cv2.QRCodeDetector()
model = YOLO('yolov8n.pt')            # downloads once (~6 MB)
os.makedirs('/home/agnes/test_results', exist_ok=True)

for path in sorted(glob.glob('/home/agnes/test_images/*.*')):
    img = cv2.imread(path)
    if img is None:
        continue
    name = os.path.basename(path)

    # QR code
    text, pts, _ = qr.detectAndDecode(img)
    print(f'{name}: QR = {text if text else "none"}')

    # Survivors (YOLO class 0 = person)
    for box in model(img, classes=[0], verbose=False)[0].boxes:
        x1, y1, x2, y2 = map(int, box.xyxy[0])
        conf = float(box.conf)
        print(f'{name}: person {conf:.2f} at ({x1},{y1})-({x2},{y2})')
        cv2.rectangle(img, (x1, y1), (x2, y2), (0, 255, 0), 3)
        cv2.putText(img, f'survivor {conf:.2f}', (x1, y1 - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)

    cv2.imwrite(f'/home/agnes/test_results/{name}', img)