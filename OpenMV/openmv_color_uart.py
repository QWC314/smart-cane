# OpenMV4 H7 vision and recording task for Smart Cane.
# UART to STM32 USART1, one line per frame:
#   RED,area,cx,cy
#   GREEN,area,cx,cy
#   NONE,0,0,0
#   OBJ,label,risk,distance_cm,area,cx,cy,w,h
# Command from STM32:
#   FALL
# UART wiring on OpenMV4 H7: UART(3), P4=TX, P5=RX, 115200 8N1.

import sensor
import image
import time
import os
import mjpeg
from pyb import UART, LED
import pyb

try:
    import tf
except ImportError:
    tf = None

# LAB thresholds for color status output.
RED_THRESHOLDS = [
    (25, 80, 25, 80, 10, 70),
    (15, 70, 20, 80, -10, 50),
]
GREEN_THRESHOLDS = [
    (25, 85, -80, -20, -10, 70),
]

MIN_PIXELS = 120
MIN_AREA = 120
FRAME_SKIP = 20
UART_BAUD = 115200
VIDEO_DIR = "video_save"
VIDEO_SEGMENT_MS = 5000
VIDEO_PRE_SECONDS = 30
VIDEO_RING_SEGMENTS = (
    (VIDEO_PRE_SECONDS * 1000 + VIDEO_SEGMENT_MS - 1) // VIDEO_SEGMENT_MS + 1
)
VIDEO_RETENTION_MS = 60 * 60 * 1000
VIDEO_CLEANUP_MS = 60 * 1000
VIDEO_FRAME_INTERVAL_MS = 200
VIDEO_JPEG_QUALITY = 70
FRAME_W = 160
FRAME_H = 120
OBSTACLE_ROI = (0, 42, FRAME_W, 78)
OBSTACLE_MIN_PIXELS = 650
OBSTACLE_MIN_AREA = 850
OBSTACLE_MIN_DENSITY = 0.22
OBSTACLE_CONFIRM_FRAMES = 3
OBSTACLE_FOCAL_PX = 132.0
OBSTACLE_DEFAULT_WIDTH_CM = 45.0
OBSTACLE_HIGH_CM = 85
OBSTACLE_MED_CM = 145
OBSTACLE_LOW_CM = 230
OBSTACLE_MODEL_PATH = "obstacle.tflite"
OBSTACLE_LABELS_PATH = "obstacle_labels.txt"
OBSTACLE_ML_MIN_CONF = 0.55
OBSTACLE_ML_INTERVAL_MS = 700
OBSTACLE_LIGHT_MIN = 14
OBSTACLE_LIGHT_MAX = 92
OBSTACLE_MIN_CENTER_Y = 62

# Obstacle size priors in centimeters.
OBSTACLE_WIDTH_CM = {
    "person": 45.0,
    "vehicle": 160.0,
    "car": 160.0,
    "bike": 55.0,
    "bicycle": 55.0,
    "motorcycle": 75.0,
    "chair": 45.0,
    "table": 85.0,
    "step": 80.0,
    "stairs": 90.0,
    "curb": 80.0,
    "tree": 35.0,
    "pole": 25.0,
    "cone": 28.0,
    "barrier": 90.0,
    "wall": 120.0,
    "door": 80.0,
    "box": 45.0,
    "trash": 45.0,
    "traffic_light": 35.0,
    "generic": OBSTACLE_DEFAULT_WIDTH_CM,
}

LABEL_ALIASES = {
    "background": "background",
    "none": "background",
    "unknown": "background",
    "person": "person",
    "pedestrian": "person",
    "car": "vehicle",
    "bus": "vehicle",
    "truck": "vehicle",
    "van": "vehicle",
    "automobile": "vehicle",
    "vehicle": "vehicle",
    "bike": "bike",
    "bicycle": "bike",
    "motorbike": "motorcycle",
    "motorcycle": "motorcycle",
    "chair": "chair",
    "bench": "chair",
    "sofa": "chair",
    "couch": "chair",
    "table": "table",
    "dining table": "table",
    "desk": "table",
    "step": "step",
    "stair": "stairs",
    "stairs": "stairs",
    "curb": "curb",
    "kerb": "curb",
    "tree": "tree",
    "plant": "tree",
    "potted plant": "tree",
    "pole": "pole",
    "post": "pole",
    "cone": "cone",
    "traffic cone": "cone",
    "barrier": "barrier",
    "fence": "barrier",
    "wall": "wall",
    "door": "door",
    "box": "box",
    "carton": "box",
    "suitcase": "box",
    "backpack": "box",
    "trash": "trash",
    "trash can": "trash",
    "bin": "trash",
    "traffic light": "traffic_light",
    "traffic_light": "traffic_light",
}

GENERIC_OBSTACLE_THRESHOLDS = [
    (0, 34, -128, 127, -128, 127),       # dark objects
    (72, 100, -128, 127, -128, 127),     # bright objects
    (18, 90, 25, 127, -128, 127),        # red/orange/yellow saturation
    (18, 90, -128, -18, -128, 127),      # green/cyan saturation
    (18, 90, -128, 127, 18, 127),        # blue/yellow contrast
]

uart = UART(3, UART_BAUD, timeout_char=20)
clock = time.clock()

red_led = LED(1)
green_led = LED(2)
blue_led = LED(3)

cmd_line = ""
video = None
video_segment_index = 0
video_segment_start = 0
video_last_frame = 0
video_last_sync = 0
video_last_cleanup = 0
video_slots_valid = [False] * VIDEO_RING_SEGMENTS
video_enabled = True
fall_banner_until = 0
obstacle_candidate = None
obstacle_confirm_count = 0
last_obstacle = None
last_obstacle_none_tick = 0
last_ml_tick = 0
obstacle_model = None
obstacle_labels = []

sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QQVGA)
sensor.skip_frames(time=1500)
sensor.set_auto_exposure(True)
sensor.set_auto_gain(False)
sensor.set_auto_whitebal(False)


def ticks_ms():
    return pyb.millis()


def elapsed_ms(start):
    return pyb.elapsed_millis(start)


def video_path(name):
    return VIDEO_DIR + "/" + name


def pre_name(index):
    return "pre_%02d.mjpeg" % index


def fall_name(event_tick, order):
    return "fall_%010d_%02d.mjpeg" % (event_tick, order)


def ensure_video_dir():
    try:
        os.mkdir(VIDEO_DIR)
    except OSError:
        pass


def safe_remove(path):
    try:
        os.remove(path)
    except OSError:
        pass


def parse_fall_tick(name):
    if not name.startswith("fall_") or not name.endswith(".mjpeg"):
        return None
    try:
        return int(name.split("_")[1])
    except (IndexError, ValueError):
        return None


def cleanup_old_videos(force=False):
    global video_last_cleanup

    now = ticks_ms()
    if (not force) and elapsed_ms(video_last_cleanup) < VIDEO_CLEANUP_MS:
        return

    video_last_cleanup = now
    try:
        names = os.listdir(VIDEO_DIR)
    except OSError:
        return

    for name in names:
        event_tick = parse_fall_tick(name)
        if event_tick is None:
            continue
        if (event_tick <= now) and (pyb.elapsed_millis(event_tick) > VIDEO_RETENTION_MS):
            safe_remove(video_path(name))


def close_video_segment():
    global video

    if video is None:
        return
    try:
        video.close()
    except Exception:
        pass
    video = None


def open_video_segment(index):
    global video, video_segment_start, video_last_sync, video_enabled

    if not video_enabled:
        return

    ensure_video_dir()
    path = video_path(pre_name(index))
    safe_remove(path)
    try:
        video = mjpeg.Mjpeg(path)
        video_slots_valid[index] = True
        video_segment_start = ticks_ms()
        video_last_sync = video_segment_start
    except Exception:
        video = None
        video_enabled = False
        blue_led.on()


def rotate_video_segment():
    global video_segment_index

    close_video_segment()
    video_segment_index = (video_segment_index + 1) % VIDEO_RING_SEGMENTS
    open_video_segment(video_segment_index)


def start_video_recording():
    global video_segment_index, video_last_frame, video_last_cleanup

    video_segment_index = 0
    video_last_frame = ticks_ms()
    video_last_cleanup = ticks_ms()
    cleanup_old_videos(force=True)
    open_video_segment(video_segment_index)


def record_video_frame(img):
    global video_last_frame, video_last_sync

    if (not video_enabled) or (video is None):
        return

    now = ticks_ms()
    if elapsed_ms(video_last_frame) >= VIDEO_FRAME_INTERVAL_MS:
        try:
            video.add_frame(img, quality=VIDEO_JPEG_QUALITY)
            video_last_frame = now
        except Exception:
            close_video_segment()
            return

    if elapsed_ms(video_last_sync) >= 1000:
        try:
            video.sync()
        except Exception:
            pass
        video_last_sync = now

    if elapsed_ms(video_segment_start) >= VIDEO_SEGMENT_MS:
        rotate_video_segment()


def save_fall_video():
    global video_segment_index, fall_banner_until

    if not video_enabled:
        return

    close_video_segment()
    event_tick = ticks_ms()
    oldest = (video_segment_index + 1) % VIDEO_RING_SEGMENTS
    order = 0

    for offset in range(VIDEO_RING_SEGMENTS):
        index = (oldest + offset) % VIDEO_RING_SEGMENTS
        if not video_slots_valid[index]:
            continue
        src = video_path(pre_name(index))
        dst = video_path(fall_name(event_tick, order))
        safe_remove(dst)
        try:
            os.rename(src, dst)
            video_slots_valid[index] = False
            order += 1
        except OSError:
            pass

    cleanup_old_videos(force=True)
    video_segment_index = (video_segment_index + 1) % VIDEO_RING_SEGMENTS
    open_video_segment(video_segment_index)
    fall_banner_until = event_tick + 3000


def handle_command(line):
    if line == "FALL":
        save_fall_video()


def poll_uart_commands():
    global cmd_line

    data = uart.read()
    if not data:
        return

    for ch in data:
        if ch == 13:
            continue
        if ch == 10:
            if cmd_line:
                handle_command(cmd_line)
                cmd_line = ""
            continue
        if len(cmd_line) < 16:
            cmd_line += chr(ch)
        else:
            cmd_line = ""


def file_exists(path):
    try:
        os.stat(path)
        return True
    except OSError:
        return False


def load_labels(path):
    labels = []
    try:
        with open(path, "r") as f:
            for line in f:
                label = line.strip()
                if label:
                    labels.append(label)
    except OSError:
        pass
    return labels


def load_obstacle_model():
    global obstacle_model, obstacle_labels

    if tf is None:
        return

    if file_exists(OBSTACLE_MODEL_PATH):
        obstacle_labels = load_labels(OBSTACLE_LABELS_PATH)
        try:
            obstacle_model = tf.load(OBSTACLE_MODEL_PATH, load_to_fb=True)
            return
        except Exception:
            obstacle_model = None

    try:
        obstacle_model = tf.load("person_detection")
        obstacle_labels = ["background", "person"]
    except Exception:
        obstacle_model = None


def class_width_cm(label):
    return OBSTACLE_WIDTH_CM.get(label, OBSTACLE_DEFAULT_WIDTH_CM)


def normalize_label(label):
    key = label.strip().lower().replace("-", " ").replace("_", " ")
    if key in LABEL_ALIASES:
        return LABEL_ALIASES[key]
    key = key.replace(" ", "_")
    return LABEL_ALIASES.get(key, key)


def estimate_distance_cm(label, width_px, height_px):
    px = max(width_px, height_px // 2, 1)
    return int((class_width_cm(label) * OBSTACLE_FOCAL_PX) / px)


def risk_from_geometry(distance_cm, area, cx, cy, w, h):
    center_score = 1.0 - min(abs(cx - (FRAME_W // 2)) / float(FRAME_W // 2), 1.0)
    lower_score = max((cy - 28) / float(FRAME_H - 28), 0.0)

    if distance_cm <= OBSTACLE_HIGH_CM or (area > 7200 and lower_score > 0.35):
        return "HIGH"
    if distance_cm <= OBSTACLE_MED_CM or (area > 3900 and center_score > 0.35):
        return "MED"
    if distance_cm <= OBSTACLE_LOW_CM and center_score > 0.25:
        return "LOW"
    return "NONE"


def make_obstacle(label, rect, pixels, score=1.0):
    x, y, w, h = rect
    area = w * h
    cx = x + (w // 2)
    cy = y + (h // 2)
    distance = estimate_distance_cm(label, w, h)
    risk = risk_from_geometry(distance, area, cx, cy, w, h)
    return {
        "label": label,
        "risk": risk,
        "distance": distance,
        "area": area,
        "pixels": pixels,
        "cx": cx,
        "cy": cy,
        "w": w,
        "h": h,
        "score": score,
    }


def scene_light_ok(img):
    try:
        stats = img.get_statistics(roi=OBSTACLE_ROI)
        l_mean = stats.l_mean()
        return (l_mean >= OBSTACLE_LIGHT_MIN) and (l_mean <= OBSTACLE_LIGHT_MAX)
    except Exception:
        return True


def detect_with_model(img):
    global last_ml_tick

    if obstacle_model is None:
        return None
    if elapsed_ms(last_ml_tick) < OBSTACLE_ML_INTERVAL_MS:
        return last_obstacle

    last_ml_tick = ticks_ms()
    best = None

    try:
        for obj in obstacle_model.classify(img, min_scale=0.55, scale_mul=0.75,
                                           x_overlap=0.45, y_overlap=0.45):
            try:
                outputs = obj.classification_output()
            except AttributeError:
                outputs = obj[4]
            best_i = 0
            best_score = outputs[0]
            for i in range(1, len(outputs)):
                if outputs[i] > best_score:
                    best_i = i
                    best_score = outputs[i]

            if best_score < OBSTACLE_ML_MIN_CONF:
                continue
            if best_i < len(obstacle_labels):
                label = normalize_label(obstacle_labels[best_i])
            else:
                label = "generic"
            if label == "background":
                continue

            candidate = make_obstacle(label, obj.rect(),
                                      obj.rect()[2] * obj.rect()[3],
                                      best_score)
            if (best is None) or (candidate["score"] > best["score"]):
                best = candidate
    except Exception:
        return None

    return best


def blob_score(blob):
    w = blob.w()
    h = blob.h()
    area = w * h
    if area <= 0:
        return 0
    density = blob.pixels() / float(area)
    lower_bonus = max(blob.cy() - 30, 0)
    center_bonus = FRAME_W - abs(blob.cx() - (FRAME_W // 2))
    return int(blob.pixels() + lower_bonus * 18 + center_bonus * 3 + density * 500)


def guess_generic_label(blob):
    w = blob.w()
    h = blob.h()
    area = w * h
    ratio = h / float(max(w, 1))

    if blob.cy() > 88 and w > 72 and h < 34:
        return "step"
    if area > 10500 and w > 118 and h > 62:
        return "wall"
    if ratio > 2.5 and w < 24 and h > 52:
        return "pole"
    if ratio > 1.65 and 26 <= w <= 62 and h > 58:
        return "person"
    if w > 92 and h > 36 and blob.cy() > 72:
        return "barrier"
    if 30 <= w <= 78 and 26 <= h <= 76 and blob.cy() > 70:
        return "box"
    return "generic"


def detect_generic_obstacle(img):
    if not scene_light_ok(img):
        return None

    best_blob_obj = None
    best_score_value = 0

    for threshold in GENERIC_OBSTACLE_THRESHOLDS:
        blobs = img.find_blobs([threshold],
                               roi=OBSTACLE_ROI,
                               pixels_threshold=OBSTACLE_MIN_PIXELS,
                               area_threshold=OBSTACLE_MIN_AREA,
                               merge=True,
                               margin=8)
        for blob in blobs:
            w = blob.w()
            h = blob.h()
            area = w * h
            if area <= 0:
                continue
            density = blob.pixels() / float(area)
            if density < OBSTACLE_MIN_DENSITY:
                continue
            if w < 18 or h < 18:
                continue
            if blob.cy() < OBSTACLE_MIN_CENTER_Y:
                continue
            if (blob.y() <= (OBSTACLE_ROI[1] + 2)) and (blob.h() < 46):
                continue

            score = blob_score(blob)
            if score > best_score_value:
                best_score_value = score
                best_blob_obj = blob

    if best_blob_obj is None:
        return None

    return make_obstacle(guess_generic_label(best_blob_obj), best_blob_obj.rect(),
                         best_blob_obj.pixels(),
                         best_score_value)


def same_obstacle(a, b):
    if a is None or b is None:
        return False
    if a["label"] != b["label"]:
        return False
    if abs(a["cx"] - b["cx"]) > 24:
        return False
    if abs(a["cy"] - b["cy"]) > 24:
        return False
    return True


def stabilize_obstacle(candidate):
    global obstacle_candidate, obstacle_confirm_count, last_obstacle

    if candidate is None or candidate["risk"] == "NONE":
        obstacle_candidate = None
        obstacle_confirm_count = 0
        last_obstacle = None
        return None

    if same_obstacle(candidate, obstacle_candidate):
        obstacle_confirm_count += 1
    else:
        obstacle_candidate = candidate
        obstacle_confirm_count = 1

    if obstacle_confirm_count >= OBSTACLE_CONFIRM_FRAMES:
        last_obstacle = candidate
        return candidate

    return None


def detect_obstacle(img):
    candidate = detect_with_model(img)
    if candidate is None:
        candidate = detect_generic_obstacle(img)
    return stabilize_obstacle(candidate)


def send_obstacle_result(obstacle):
    global last_obstacle_none_tick

    if obstacle is None:
        if elapsed_ms(last_obstacle_none_tick) >= 500:
            uart.write("OBJ,NONE,NONE,0,0,0,0,0,0\n")
            last_obstacle_none_tick = ticks_ms()
        return

    uart.write("OBJ,%s,%s,%d,%d,%d,%d,%d,%d\n" %
               (obstacle["label"], obstacle["risk"], obstacle["distance"],
                obstacle["area"], obstacle["cx"], obstacle["cy"],
                obstacle["w"], obstacle["h"]))


def draw_obstacle(img, obstacle):
    if obstacle is None:
        return
    color = (255, 0, 0) if obstacle["risk"] == "HIGH" else (255, 180, 0)
    img.draw_rectangle((obstacle["cx"] - obstacle["w"] // 2,
                        obstacle["cy"] - obstacle["h"] // 2,
                        obstacle["w"], obstacle["h"]),
                       color=color, thickness=2)
    img.draw_string(2, 104, "%s %s %dcm" %
                    (obstacle["label"], obstacle["risk"], obstacle["distance"]),
                    color=color, scale=1)


def best_blob(blobs):
    if not blobs:
        return None
    return max(blobs, key=lambda b: b.pixels())


def send_result(name, blob):
    if blob is None:
        uart.write("NONE,0,0,0\n")
    else:
        uart.write("%s,%d,%d,%d\n" % (name, blob.pixels(), blob.cx(), blob.cy()))


def set_led(name):
    red_led.off()
    green_led.off()
    blue_led.off()
    if name == "RED":
        red_led.on()
    elif name == "GREEN":
        green_led.on()
    elif name == "BAD":
        blue_led.on()

load_obstacle_model()
start_video_recording()

while True:
    clock.tick()
    img = sensor.snapshot()
    poll_uart_commands()

    red_blob = best_blob(img.find_blobs(RED_THRESHOLDS,
                                        pixels_threshold=MIN_PIXELS,
                                        area_threshold=MIN_AREA,
                                        merge=True))
    green_blob = best_blob(img.find_blobs(GREEN_THRESHOLDS,
                                          pixels_threshold=MIN_PIXELS,
                                          area_threshold=MIN_AREA,
                                          merge=True))

    result_name = "NONE"
    result_blob = None

    if red_blob and green_blob:
        if red_blob.pixels() >= green_blob.pixels():
            result_name = "RED"
            result_blob = red_blob
        else:
            result_name = "GREEN"
            result_blob = green_blob
    elif red_blob:
        result_name = "RED"
        result_blob = red_blob
    elif green_blob:
        result_name = "GREEN"
        result_blob = green_blob

    if result_blob:
        draw_color = (255, 0, 0) if result_name == "RED" else (0, 255, 0)
        img.draw_rectangle(result_blob.rect(), color=draw_color, thickness=2)
        img.draw_cross(result_blob.cx(), result_blob.cy(), color=draw_color)
        img.draw_string(2, 2, "%s A:%d" % (result_name, result_blob.pixels()),
                        color=draw_color, scale=1)
    else:
        img.draw_string(2, 2, "NONE", color=(255, 255, 255), scale=1)

    obstacle = detect_obstacle(img)
    draw_obstacle(img, obstacle)

    if ticks_ms() < fall_banner_until:
        img.draw_string(2, 14, "FALL VIDEO SAVED", color=(255, 255, 0), scale=1)

    record_video_frame(img)
    cleanup_old_videos()
    send_result(result_name, result_blob)
    send_obstacle_result(obstacle)
    set_led(result_name)
    time.sleep_ms(FRAME_SKIP)
