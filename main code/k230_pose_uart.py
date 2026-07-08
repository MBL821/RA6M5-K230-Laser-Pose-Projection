# K230 AL human keypoint -> RA6M5 laser projector UART sender
# Based on 02.person_keypoint_detect.py.
#
# Flow:
#   K230 camera + yolov8n-pose.kmodel -> 13 keypoints -> UART -> RA6M5
#
# RA6M5 packet:
#   0x5A 0xA5 + 13*(int16 x,int16 y little-endian) + checksum + 0x5B

from libs.PipeLine import PipeLine, ScopedTiming
from libs.AIBase import AIBase
from libs.AI2D import Ai2d
from media.media import *
import nncase_runtime as nn
import ulab.numpy as np
import aidemo
import image
import gc
import time

try:
    import struct
except ImportError:
    import ustruct as struct

try:
    from machine import UART, FPIOA
except ImportError:
    from machine import UART
    FPIOA = None

# -------- User settings --------
DISPLAY_MODE = "lcd"                  # "lcd" or "hdmi"
KMODEL_PATH = "/sdcard/kmodel/yolov8n-pose.kmodel"
RGB888P_SIZE = [640, 480]
DISPLAY_SIZE_LCD = [640, 480]
DISPLAY_SIZE_HDMI = [640, 360]
MODEL_INPUT_SIZE = [320, 320]
CONFIDENCE_THRESHOLD = 0.2
NMS_THRESHOLD = 0.5
DEBUG_MODE = 0

TARGET_W = 320
TARGET_H = 240
BAUD_RATE = 115200
SEND_INTERVAL_MS = 40
GESTURE_HOLD_MS = 650
GESTURE_COOLDOWN_MS = 1200
SHOW_RESULT = True
START_IMMEDIATELY = True

# Adjust these for your K230 board if needed.
UART_ID = UART.UART1
UART_TX_PIN = 42
UART_RX_PIN = 43
UART_PIN_CANDIDATES = (
    # Yahboom dedicated communication connector near USB:
    # GPIO9 = UART1_TXD, GPIO10 = UART1_RXD
    ("UART1", 9, 10),
    # Yahboom 12-pin side connector:
    # GPIO32 = UART3_TXD, GPIO33 = UART3_RXD
    ("UART3", 32, 33),
)

POINT_ORDER = (
    "head",
    "hand_l",
    "hand_r",
    "foot_l",
    "foot_r",
    "elbow_l",
    "elbow_r",
    "knee_l",
    "knee_r",
    "shoulder_l",
    "shoulder_r",
    "hip_l",
    "hip_r",
)

GESTURE_COMMANDS = {
    "POSE": b"@FX,POSE\n",
    "BURST": b"@FX,BURST\n",
    "WAVE_L": b"@FX,WAVE_L\n",
    "WAVE_R": b"@FX,WAVE_R\n",
    "HEART_PULSE": b"@FX,HEART_PULSE\n",
}

uart = None
running = START_IMMEDIATELY
_gesture_candidate = None
_gesture_candidate_since = 0
_active_gesture = None
_last_gesture_command_time = 0
_last_send_time = 0
_tx_pose_count = 0
_last_tx_debug_time = 0
_current_gesture_name = "NONE"
_current_mode_name = "POSE"
_last_pose_nonzero = 0
_last_pose_checksum = 0
_last_pose_seen_ms = 0
_uart_status = "INIT"
_ra6m5_state = "--"
_rx_text_buffer = b""
_rx_byte_count = 0
_last_rx_line = "--"


def send_mode_command(gesture):
    global _active_gesture, _last_gesture_command_time, _current_mode_name
    if uart is None:
        return
    cmd = GESTURE_COMMANDS.get(gesture)
    if cmd is None:
        return
    uart.write(cmd)
    _active_gesture = gesture
    _last_gesture_command_time = ticks_ms()
    _current_mode_name = gesture
    print("Mode:", gesture)


def rgb_color(color):
    if color is None:
        return (255, 255, 255)
    if len(color) >= 4:
        return (color[1], color[2], color[3])
    return color


def osd_draw_string(osd, x, y, text, color=(255, 255, 255), scale=2):
    c = rgb_color(color)
    try:
        osd.draw_string_advanced(x, y, 18, text, color=c)
        return
    except Exception:
        pass
    try:
        osd.draw_string(x, y, text, color=c, scale=scale, mono_space=False)
        return
    except Exception:
        pass
    try:
        osd.draw_string(x, y, text, color=c, scale=scale)
        return
    except Exception:
        pass
    try:
        osd.draw_string(x, y, text, c, scale)
        return
    except Exception:
        pass
    try:
        osd.draw_string(x, y, text)
    except Exception:
        pass


def draw_status_overlay(pl, has_person):
    now = ticks_ms()
    age = ticks_diff(now, _last_pose_seen_ms) if _last_pose_seen_ms else -1
    state = "RUN" if running else "WAIT"
    person = "BODY" if has_person else "NO BODY"
    uart_state = _uart_status if uart is not None else "OFF"
    age_text = "--" if age < 0 else str(age)
    lines = []
    lines.append("RA:" + _ra6m5_state)
    lines.append("K230 " + state + " UART:" + uart_state)
    lines.extend((
        person + " TX:" + str(_tx_pose_count),
        "PTS:" + str(_last_pose_nonzero) + " SUM:" + str(_last_pose_checksum),
        "RX:" + str(_rx_byte_count) + " LAST:" + _last_rx_line,
        "GEST:" + _current_gesture_name,
        "AGE:" + age_text + "ms",
    ))
    x = 8
    y = 8
    bg = (0, 0, 0)
    fg = (255, 255, 255)
    warn = (255, 80, 80)
    ok = (80, 255, 120)

    try:
        pl.osd_img.draw_rectangle(0, 0, 430, 150, color=bg, thickness=2, fill=True)
    except Exception:
        try:
            pl.osd_img.draw_rectangle(0, 0, 360, 130, bg, 2, True)
        except Exception:
            pass

    try:
        pl.osd_img.draw_circle(14, 14, 7, color=(0, 255, 0) if running else (255, 0, 0), thickness=2, fill=True)
        pl.osd_img.draw_line(28, 14, 105, 14, color=ok if running else warn, thickness=4)
    except Exception:
        pass

    for i, line in enumerate(lines):
        color = fg
        if line.startswith("RA:"):
            color = (80, 200, 255)
        elif line.startswith("K230"):
            color = ok if running and uart is not None else warn
        elif line.startswith("BODY") or line.startswith("NO BODY"):
            color = ok if has_person else warn
        osd_draw_string(pl.osd_img, x, y + i * 20, line, color=color, scale=2)


class PersonKeyPointApp(AIBase):
    def __init__(self, kmodel_path, model_input_size, confidence_threshold=0.2, nms_threshold=0.5,
                 rgb888p_size=[1280, 720], display_size=[640, 360], debug_mode=0):
        super().__init__(kmodel_path, model_input_size, rgb888p_size, debug_mode)
        self.kmodel_path = kmodel_path
        self.model_input_size = model_input_size
        self.confidence_threshold = confidence_threshold
        self.nms_threshold = nms_threshold
        self.rgb888p_size = [ALIGN_UP(rgb888p_size[0], 16), rgb888p_size[1]]
        self.display_size = [ALIGN_UP(display_size[0], 16), display_size[1]]
        self.debug_mode = debug_mode

        self.SKELETON = [(16, 14), (14, 12), (17, 15), (15, 13), (12, 13), (6, 12), (7, 13), (6, 7),
                         (6, 8), (7, 9), (8, 10), (9, 11), (2, 3), (1, 2), (1, 3), (2, 4), (3, 5),
                         (4, 6), (5, 7)]
        self.LIMB_COLORS = [(255, 51, 153, 255), (255, 51, 153, 255), (255, 51, 153, 255),
                            (255, 51, 153, 255), (255, 255, 51, 255), (255, 255, 51, 255),
                            (255, 255, 51, 255), (255, 255, 128, 0), (255, 255, 128, 0),
                            (255, 255, 128, 0), (255, 255, 128, 0), (255, 255, 128, 0),
                            (255, 0, 255, 0), (255, 0, 255, 0), (255, 0, 255, 0),
                            (255, 0, 255, 0), (255, 0, 255, 0), (255, 0, 255, 0), (255, 0, 255, 0)]
        self.KPS_COLORS = [(255, 0, 255, 0), (255, 0, 255, 0), (255, 0, 255, 0), (255, 0, 255, 0),
                           (255, 0, 255, 0), (255, 255, 128, 0), (255, 255, 128, 0),
                           (255, 255, 128, 0), (255, 255, 128, 0), (255, 255, 128, 0),
                           (255, 255, 128, 0), (255, 51, 153, 255), (255, 51, 153, 255),
                           (255, 51, 153, 255), (255, 51, 153, 255), (255, 51, 153, 255),
                           (255, 51, 153, 255)]

        self.ai2d = Ai2d(debug_mode)
        self.ai2d.set_ai2d_dtype(nn.ai2d_format.NCHW_FMT, nn.ai2d_format.NCHW_FMT, np.uint8, np.uint8)

    def config_preprocess(self, input_image_size=None):
        with ScopedTiming("set preprocess config", self.debug_mode > 0):
            ai2d_input_size = input_image_size if input_image_size else self.rgb888p_size
            top, bottom, left, right = self.get_padding_param()
            self.ai2d.pad([0, 0, 0, 0, top, bottom, left, right], 0, [0, 0, 0])
            self.ai2d.resize(nn.interp_method.tf_bilinear, nn.interp_mode.half_pixel)
            self.ai2d.build([1, 3, ai2d_input_size[1], ai2d_input_size[0]],
                            [1, 3, self.model_input_size[1], self.model_input_size[0]])

    def postprocess(self, results):
        with ScopedTiming("postprocess", self.debug_mode > 0):
            return aidemo.person_kp_postprocess(
                results[0],
                [self.rgb888p_size[1], self.rgb888p_size[0]],
                self.model_input_size,
                self.confidence_threshold,
                self.nms_threshold,
            )

    def draw_result(self, pl, res):
        with ScopedTiming("display_draw", self.debug_mode > 0):
            pl.osd_img.clear()
            if not res[0]:
                return
            kpses = res[1]
            for i in range(len(res[0])):
                for k in range(17 + 2):
                    if k < 17:
                        kps_x = round(kpses[i][k][0])
                        kps_y = round(kpses[i][k][1])
                        kps_s = kpses[i][k][2]
                        kps_x1 = int(float(kps_x) * self.display_size[0] // self.rgb888p_size[0])
                        kps_y1 = int(float(kps_y) * self.display_size[1] // self.rgb888p_size[1])
                        if kps_s > 0:
                            pl.osd_img.draw_circle(kps_x1, kps_y1, 5, self.KPS_COLORS[k], 4)
                    ske = self.SKELETON[k]
                    pos1_x = round(kpses[i][ske[0] - 1][0])
                    pos1_y = round(kpses[i][ske[0] - 1][1])
                    pos2_x = round(kpses[i][ske[1] - 1][0])
                    pos2_y = round(kpses[i][ske[1] - 1][1])
                    pos1_x_ = int(float(pos1_x) * self.display_size[0] // self.rgb888p_size[0])
                    pos1_y_ = int(float(pos1_y) * self.display_size[1] // self.rgb888p_size[1])
                    pos2_x_ = int(float(pos2_x) * self.display_size[0] // self.rgb888p_size[0])
                    pos2_y_ = int(float(pos2_y) * self.display_size[1] // self.rgb888p_size[1])
                    pos1_s = kpses[i][ske[0] - 1][2]
                    pos2_s = kpses[i][ske[1] - 1][2]
                    if pos1_s > 0.0 and pos2_s > 0.0:
                        pl.osd_img.draw_line(pos1_x_, pos1_y_, pos2_x_, pos2_y_, self.LIMB_COLORS[k], 4)
            gc.collect()

    def get_padding_param(self):
        dst_w = self.model_input_size[0]
        dst_h = self.model_input_size[1]
        input_width = self.rgb888p_size[0]
        input_high = self.rgb888p_size[1]
        ratio_w = dst_w / input_width
        ratio_h = dst_h / input_high
        ratio = ratio_w if ratio_w < ratio_h else ratio_h
        new_w = int(ratio * input_width)
        new_h = int(ratio * input_high)
        dw = (dst_w - new_w) / 2
        dh = (dst_h - new_h) / 2
        top = int(round(dh - 0.1))
        bottom = int(round(dh + 0.1))
        left = int(round(dw - 0.1))
        right = int(round(dw - 0.1))
        return top, bottom, left, right


def ticks_ms():
    try:
        return time.ticks_ms()
    except AttributeError:
        return int(time.time() * 1000)


def sleep_ms(ms):
    try:
        time.sleep_ms(ms)
    except AttributeError:
        time.sleep(ms / 1000.0)


def ticks_diff(now, old):
    try:
        return time.ticks_diff(now, old)
    except AttributeError:
        return now - old


def get_uart_id(name):
    return getattr(UART, name, None)


def get_fpioa_function(fpioa, name, suffix):
    for pattern in (name + "_" + suffix, name.lower() + "_" + suffix.lower(), name + suffix):
        func = getattr(fpioa, pattern, None)
        if func is None and FPIOA is not None:
            func = getattr(FPIOA, pattern, None)
        if func is not None:
            return func
    return None


def try_set_pin_function(fpioa, pin, func, is_tx):
    ie = 0 if is_tx else 1
    oe = 1 if is_tx else 0
    try:
        fpioa.set_function(pin, func, ie=ie, oe=oe)
        return "pin_func_ieoe"
    except Exception:
        try:
            fpioa.set_function(pin, func)
            return "pin_func"
        except Exception:
            return None


def init_uart():
    global uart, _uart_status
    if FPIOA is None:
        try:
            uart = UART(UART_ID, BAUD_RATE, 8, 0, 1, timeout=0)
            _uart_status = "OK"
            print("UART ready without FPIOA")
        except Exception as e:
            uart = None
            _uart_status = "OFF"
            print("UART disabled:", e)
        return

    fpioa = FPIOA()
    for uart_name, tx_pin, rx_pin in UART_PIN_CANDIDATES:
        uart_id = get_uart_id(uart_name)
        tx_func = get_fpioa_function(fpioa, uart_name, "TXD")
        rx_func = get_fpioa_function(fpioa, uart_name, "RXD")
        if uart_id is None or tx_func is None or rx_func is None:
            print("UART candidate missing:", uart_name)
            continue

        tx_order = try_set_pin_function(fpioa, tx_pin, tx_func, True)
        rx_order = try_set_pin_function(fpioa, rx_pin, rx_func, False)
        if tx_order is None or rx_order is None:
            print("UART candidate failed:", uart_name, "TX=IO", tx_pin, "RX=IO", rx_pin, "set pin func failed")
            continue

        try:
            uart = UART(uart_id, BAUD_RATE, 8, 0, 1, timeout=0)
            _uart_status = uart_name
            print("UART ready:", uart_name, "TX=IO", tx_pin, "RX=IO", rx_pin, "order", tx_order, rx_order)
            return
        except Exception as e:
            print("UART open failed:", uart_name, e)

    try:
        uart = UART(UART_ID, BAUD_RATE, 8, 0, 1, timeout=0)
        _uart_status = "FB"
        print("UART fallback ready, but FPIOA mapping failed")
    except Exception as e:
        uart = None
        _uart_status = "OFF"
        print("UART disabled:", e)


def init_k230_pose_model():
    display_size = DISPLAY_SIZE_HDMI if DISPLAY_MODE == "hdmi" else DISPLAY_SIZE_LCD
    pl = PipeLine(rgb888p_size=RGB888P_SIZE, display_size=display_size, display_mode=DISPLAY_MODE)
    pl.create()
    person_kp = PersonKeyPointApp(
        KMODEL_PATH,
        model_input_size=MODEL_INPUT_SIZE,
        confidence_threshold=CONFIDENCE_THRESHOLD,
        nms_threshold=NMS_THRESHOLD,
        rgb888p_size=RGB888P_SIZE,
        display_size=display_size,
        debug_mode=DEBUG_MODE,
    )
    person_kp.config_preprocess()
    return {"pl": pl, "person_kp": person_kp}


def score_of(kp):
    return kp[2] if len(kp) >= 3 else 1.0


def pick_person(res):
    if not res or not res[0]:
        return None
    kpses = res[1]
    best_i = 0
    best_score = -1.0
    for i in range(len(res[0])):
        score = 0.0
        for k in range(17):
            score += score_of(kpses[i][k])
        if score > best_score:
            best_score = score
            best_i = i
    return kpses[best_i]


def kp(kps, index):
    p = kps[index]
    return (float(p[0]), float(p[1]), float(p[2]))


def read_k230_pose_points(model_ctx):
    pl = model_ctx["pl"]
    person_kp = model_ctx["person_kp"]
    img = pl.get_frame()
    res = person_kp.run(img)

    kps = pick_person(res)
    if SHOW_RESULT:
        person_kp.draw_result(pl, res)
        pl.show_image()
    if kps is None:
        return None

    # COCO-17 mapping used by yolov8 pose:
    # 0 nose, 5/6 shoulders, 7/8 elbows, 9/10 wrists,
    # 11/12 hips, 13/14 knees, 15/16 ankles.
    return {
        "head": kp(kps, 0),
        "hand_l": kp(kps, 9),
        "hand_r": kp(kps, 10),
        "foot_l": kp(kps, 15),
        "foot_r": kp(kps, 16),
        "elbow_l": kp(kps, 7),
        "elbow_r": kp(kps, 8),
        "knee_l": kp(kps, 13),
        "knee_r": kp(kps, 14),
        "shoulder_l": kp(kps, 5),
        "shoulder_r": kp(kps, 6),
        "hip_l": kp(kps, 11),
        "hip_r": kp(kps, 12),
    }


def is_finite(v):
    return v == v and v != float("inf") and v != -float("inf")


def valid_point(p):
    if p is None:
        return False
    if len(p) >= 3 and p[2] < 0.25:
        return False
    return is_finite(p[0]) and is_finite(p[1])


def scale_point(p):
    if not valid_point(p):
        return 0, 0
    x = int(p[0] * TARGET_W / RGB888P_SIZE[0])
    y = int(p[1] * TARGET_H / RGB888P_SIZE[1])
    if x < 0:
        x = 0
    elif x > TARGET_W:
        x = TARGET_W
    if y < 0:
        y = 0
    elif y > TARGET_H:
        y = TARGET_H
    return x, y


def build_pose_payload(pose):
    values = []
    for name in POINT_ORDER:
        x, y = scale_point(pose.get(name))
        values.extend((x, y))
    return struct.pack("<hhhhhhhhhhhhhhhhhhhhhhhhhh", *values)


def send_pose(pose):
    global _tx_pose_count, _last_tx_debug_time, _last_pose_nonzero, _last_pose_checksum, _last_pose_seen_ms
    payload = build_pose_payload(pose)
    checksum = sum(payload) & 0xFF
    if uart is not None:
        uart.write(bytes([0x5A, 0xA5]) + payload + bytes([checksum, 0x5B]))
        _tx_pose_count += 1
        nonzero = 0
        for name in POINT_ORDER:
            x, y = scale_point(pose.get(name))
            if x != 0 or y != 0:
                nonzero += 1
        _last_pose_nonzero = nonzero
        _last_pose_checksum = checksum
        _last_pose_seen_ms = ticks_ms()
        now = ticks_ms()
        if ticks_diff(now, _last_tx_debug_time) >= 1000:
            print("TX pose", _tx_pose_count, "nonzero", nonzero, "checksum", checksum)
            _last_tx_debug_time = now


def classify_gesture(pose):
    hand_l = pose.get("hand_l")
    hand_r = pose.get("hand_r")
    shoulder_l = pose.get("shoulder_l")
    shoulder_r = pose.get("shoulder_r")
    hip_l = pose.get("hip_l")
    hip_r = pose.get("hip_r")

    shoulders = [p for p in (shoulder_l, shoulder_r) if valid_point(p)]
    if not shoulders:
        return None
    shoulder_y = sum(p[1] for p in shoulders) / len(shoulders)

    hips = [p for p in (hip_l, hip_r) if valid_point(p)]
    hip_y = sum(p[1] for p in hips) / len(hips) if hips else shoulder_y + RGB888P_SIZE[1] * 0.28

    left_up = valid_point(hand_l) and hand_l[1] < shoulder_y - RGB888P_SIZE[1] * 0.05
    right_up = valid_point(hand_r) and hand_r[1] < shoulder_y - RGB888P_SIZE[1] * 0.05
    left_down = valid_point(hand_l) and hand_l[1] > shoulder_y + RGB888P_SIZE[1] * 0.12
    right_down = valid_point(hand_r) and hand_r[1] > shoulder_y + RGB888P_SIZE[1] * 0.12
    hands_close = (
        valid_point(hand_l)
        and valid_point(hand_r)
        and abs(hand_l[0] - hand_r[0]) < RGB888P_SIZE[0] * 0.18
        and abs(hand_l[1] - hand_r[1]) < RGB888P_SIZE[1] * 0.16
        and hand_l[1] < hip_y
    )

    if hands_close:
        return "HEART_PULSE"
    if left_up and right_up:
        return "BURST"
    if left_up and not right_up:
        return "WAVE_L"
    if right_up and not left_up:
        return "WAVE_R"
    if left_down and right_down and (hand_l[1] > hip_y - RGB888P_SIZE[1] * 0.10 or hand_r[1] > hip_y - RGB888P_SIZE[1] * 0.10):
        return "POSE"
    return None


def update_gesture(gesture):
    global _gesture_candidate, _gesture_candidate_since, _active_gesture, _last_gesture_command_time, _current_gesture_name
    now = ticks_ms()
    if gesture is None:
        _current_gesture_name = "NONE"
        _gesture_candidate = None
        _gesture_candidate_since = 0
        return
    _current_gesture_name = gesture
    if gesture != _gesture_candidate:
        _gesture_candidate = gesture
        _gesture_candidate_since = now
        return
    if ticks_diff(now, _gesture_candidate_since) < GESTURE_HOLD_MS:
        return
    if gesture == _active_gesture:
        return
    if ticks_diff(now, _last_gesture_command_time) < GESTURE_COOLDOWN_MS:
        return
    send_mode_command(gesture)
    print("Gesture:", gesture)


def handle_ra6m5_command():
    global running, _ra6m5_state, _rx_text_buffer, _rx_byte_count, _last_rx_line
    try:
        if uart is None:
            return
        data = uart.read()
    except Exception:
        data = None
    if not data:
        return
    _rx_byte_count += len(data)
    _rx_text_buffer += data
    if len(_rx_text_buffer) > 160:
        _rx_text_buffer = _rx_text_buffer[-160:]

    while b"\n" in _rx_text_buffer:
        line, _rx_text_buffer = _rx_text_buffer.split(b"\n", 1)
        line = line.strip()
        if not line:
            continue
        try:
            _last_rx_line = line.decode()
        except Exception:
            _last_rx_line = str(line)
        if len(_last_rx_line) > 18:
            _last_rx_line = _last_rx_line[:18]
        if line == b"START":
            running = True
            _ra6m5_state = "REALTIME"
            print("START")
        elif line == b"STOP":
            running = False
            _ra6m5_state = "--"
            if uart is not None:
                uart.write(b"@STANDBY\n")
            print("STOP")
        elif line.startswith(b"STATE:"):
            try:
                _ra6m5_state = line[6:].decode()
            except Exception:
                _ra6m5_state = str(line[6:])
            print("RA state:", _ra6m5_state)


def main():
    global _last_send_time
    init_uart()
    model_ctx = init_k230_pose_model()
    print("K230 pose UART sender ready")

    try:
        while True:
            handle_ra6m5_command()
            if not running:
                if SHOW_RESULT:
                    try:
                        model_ctx["pl"].osd_img.clear()
                        model_ctx["pl"].show_image()
                    except Exception:
                        pass
                sleep_ms(20)
                continue

            pose = read_k230_pose_points(model_ctx)
            if pose is None:
                sleep_ms(10)
                continue

            gesture = classify_gesture(pose)
            update_gesture(gesture)

            now = ticks_ms()
            if ticks_diff(now, _last_send_time) >= SEND_INTERVAL_MS:
                send_pose(pose)
                _last_send_time = now
            gc.collect()
    finally:
        try:
            model_ctx["person_kp"].deinit()
            model_ctx["pl"].destroy()
        except Exception:
            pass


main()
