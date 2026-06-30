import os
import serial
import serial.tools.list_ports
import time
import cv2
import sqlite3
import threading
from picamera2 import Picamera2
from ultralytics import YOLO

# -- Setup ------------------------------------------------------

def find_serial_port():
    """يبحث تلقائياً عن الأردوينو أو أي جهاز serial متوصل"""
    common_ports = ['/dev/ttyACM0', '/dev/ttyACM1', '/dev/ttyUSB0', '/dev/ttyUSB1']
    for port in common_ports:
        if os.path.exists(port):
            return port
    # لو مش لاقي، يجرب يلاقي أي port متاح
    available = serial.tools.list_ports.comports()
    if available:
        return available[0].device
    return None

def connect_serial(retries=10, delay=3):
    """يحاول يتوصل بالـ serial، ولو فشل يكمل من غيره"""
    for attempt in range(1, retries + 1):
        port = find_serial_port()
        if port:
            try:
                s = serial.Serial(port, 115200, timeout=1)
                print(f"[Serial] متوصل على {port}")
                return s
            except serial.SerialException as e:
                print(f"[Serial] فشل الاتصال على {port}: {e}")
        else:
            print(f"[Serial] محاولة {attempt}/{retries} — مفيش جهاز serial. انتظر {delay}s...")
        time.sleep(delay)
    print("[Serial] تعذر الاتصال — هيكمل الكود من غير serial")
    return None

def safe_serial_write(s, data):
    """بيكتب على الـ serial بأمان، لو فيه مشكلة بيرجع False"""
    if s is None:
        return False
    try:
        s.write(data)
        return True
    except (serial.SerialException, OSError) as e:
        print(f"[Serial] خطأ في الإرسال: {e}")
        return False

ser = connect_serial()
model = YOLO('/home/pi/best_ncnn_model')

# -- Images Directory -------------------------------------------
IMAGES_DIR = '/home/pi/detections'
os.makedirs(IMAGES_DIR, exist_ok=True)

# -- Shared Frame (RAM disk) — يقرأ منها main.py للبث -----------
SHARED_FRAME_PATH = "/dev/shm/plantbot_frame.jpg"

def write_shared_frame(rgb_frame):
    """اكتب الـ frame في RAM disk بشكل atomic — يحول RGB→BGR قبل الحفظ"""
    bgr = cv2.cvtColor(rgb_frame, cv2.COLOR_RGB2BGR)
    tmp = SHARED_FRAME_PATH + ".tmp.jpg"
    cv2.imwrite(tmp, bgr, [cv2.IMWRITE_JPEG_QUALITY, 70])
    os.replace(tmp, SHARED_FRAME_PATH)

# -- Database ---------------------------------------------------
conn = sqlite3.connect('/home/pi/detections.db', check_same_thread=False)
conn.execute('''CREATE TABLE IF NOT EXISTS detections (
    id          INTEGER PRIMARY KEY AUTOINCREMENT,
    disease     TEXT,
    confidence  REAL,
    timestamp   TEXT,
    image_path  TEXT
)''')
conn.commit()
db_lock = threading.Lock()

# -- Camera -----------------------------------------------------
picam2 = Picamera2()
picam2.configure(picam2.create_preview_configuration(
    main={"format": "RGB888", "size": (640, 640)}
))
picam2.start()
time.sleep(2)

SHOW_CAMERA = True
last_detection_time = 0

# -- Save Function (runs in separate thread) --------------------
def save_detection(disease, confidence, annotated_frame):
    timestamp_str = time.strftime('%Y-%m-%dT%H-%M-%S')
    filename = f"{disease}_{timestamp_str}.jpg"
    image_path = os.path.join(IMAGES_DIR, filename)
    cv2.imwrite(image_path, cv2.cvtColor(annotated_frame, cv2.COLOR_RGB2BGR))
    with db_lock:
        conn.execute(
            "INSERT INTO detections (disease, confidence, timestamp, image_path) VALUES (?, ?, ?, ?)",
            (disease, confidence, time.strftime('%Y-%m-%dT%H:%M:%S'), image_path)
        )
        conn.commit()
    print(f"[Saved] {filename}")

# -- Main Loop --------------------------------------------------
while True:
    frame = picam2.capture_array()
    results = model.predict(frame, conf=0.5, verbose=False, imgsz=640)
    boxes = results[0].boxes

    annotated = results[0].plot()
    write_shared_frame(annotated)

    if len(boxes) == 0:
        if SHOW_CAMERA:
            cv2.imshow("Detection", frame)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
        continue

    disease_detected = False
    detected_name = ""
    detected_conf = 0.0

    for box in boxes:
        class_id   = int(box.cls)
        class_name = model.names[class_id]
        confidence = float(box.conf)
        if 'Healthy' not in class_name:
            disease_detected = True
            detected_name    = class_name
            detected_conf    = confidence
            break

    if disease_detected and (time.time() - last_detection_time > 3):
        print(f"Disease: {detected_name} ({detected_conf:.0%})")
        sent = safe_serial_write(ser, b'DETECTED\n')
        if not sent:
            print("[Serial] الإشارة لم تُرسل — الأردوينو غير متوصل")
        threading.Thread(
            target=save_detection,
            args=(detected_name, detected_conf, annotated.copy()),
            daemon=True
        ).start()
        last_detection_time = time.time()

    if SHOW_CAMERA:
        cv2.imshow("Detection", annotated)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

# -- Cleanup ----------------------------------------------------
picam2.stop()
cv2.destroyAllWindows()
conn.close()
if ser:
    ser.close()

try:
    os.remove(SHARED_FRAME_PATH)
except FileNotFoundError:
    pass
