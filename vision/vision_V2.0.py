# ============================================================
# 车载平衡滚球视觉程序 V2.0
#
# 功能：
# 1. 使用 YOLOv5 在水管 ROI 内检测钢球。
# 2. 在 YOLO 检测框附近使用 OpenCV 轮廓和最小外接圆精修球心。
# 3. 计算钢球在 ROI 内的 X 像素坐标，同时保留中心相对偏移用于显示。
# 4. 使用三点分段线性标定，将球心像素映射为相对中心 O 的厘米坐标。
# 5. 根据真实帧间隔计算钢球沿水管方向的速度（cm/s）。
# 6. 复用 vision_V8.9.py TRACK 状态的 13 字节 UART 帧格式和 CRC16。
# 7. 在屏幕左上角显示识别、位置、速度、帧率和 UART 调试信息。
#
# V1.0 UART 约定：
#   sign  = 111 = BALL_XY(1) * 100 + FORWARD(1) * 10 + GRAB(1)
#   angle = 0
#   pos_x = 球心绝对X坐标 - ROI_X
#   pos_y = 0
#
# STM32 解码：
#   roi_x_px = pos_x，范围为 0 ~ ROI_W-1
#
# 注意：
# - 当前串口只发送 X 像素偏移，不发送厘米位置、速度、置信度和序号。
# - 没检测到钢球时发送 NONE + STOP 帧（sign=1），不发送陈旧位置。
# - KMODEL_PATH、LABELS、PIPE_ROI 和三个标定像素点必须按实物修改。
# ============================================================

import time
import os
import gc
import math
import image
import cv2
from media.sensor import *
from media.display import *
from media.media import MediaManager
from machine import UART
from machine import FPIOA
from libs.YOLO import YOLOv5
from libs.Utils import *
import ulab.numpy as np


VERSION = "H-Ball Vision V1.0"


# ===================== 相机与显示 =====================
sensor_id = 2
sensor = None
yolo = None
uart = None
osd_img = None

SENSOR_WIDTH = 800
SENSOR_HEIGHT = 480

# CH0：直接绑定到显示。
# CH1：RGB888 打包格式，专供 OpenCV。
# CH2：RGBP888 平面格式，专供 YOLO。
DISPLAY_CHN = CAM_CHN_ID_0
CV_CHN = CAM_CHN_ID_1
YOLO_CHN = CAM_CHN_ID_2

DISPLAY_SIZE = [SENSOR_WIDTH, SENSOR_HEIGHT]
RGB888P_SIZE = [SENSOR_WIDTH, SENSOR_HEIGHT]


# ===================== YOLOv5 模型配置 =====================
# 必须改成钢球模型在 K230 SD 卡上的真实路径。
KMODEL_PATH = "/sdcard/model/super_ball.kmodel"

# 必须与模型训练时的类别顺序完全一致。
# 单类别钢球模型一般只需要一个标签。
LABELS = [
    "steel_ball",
]

# 允许被视为钢球的类别名。
# 如果模型实际标签叫 ball，请同时修改上面的 LABELS。
BALL_LABEL_NAMES = (
    "steel_ball",
)

MODEL_INPUT_SIZE = [320, 320]
CONFIDENCE_THRESHOLD = 0.45
NMS_THRESHOLD = 0.45
MAX_BOXES_NUM = 20

# YOLO 检测框的基本过滤。
YOLO_MIN_BOX_AREA = 40
YOLO_MAX_BOX_AREA = 100000


# ===================== 水管 ROI =====================
# 格式：(x, y, width, height)，坐标基于 800x480 图像。
# 初始值只用于第一次上板，必须根据实际摄像头画面修改。
# 调整原则：
# 1. ROI 覆盖整个有效刻度区和钢球运动范围；
# 2. 尽量少包含车体、舵机、桌面和强反光背景；
# 3. ROI 的几何中心应尽量对准水管物理中心 O。
PIPE_ROI = (1, 150, 750, 160)

ROI_X = PIPE_ROI[0]
ROI_Y = PIPE_ROI[1]
ROI_W = PIPE_ROI[2]
ROI_H = PIPE_ROI[3]
ROI_RIGHT = ROI_X + ROI_W
ROI_BOTTOM = ROI_Y + ROI_H
ROI_CENTER_X = ROI_X + ROI_W // 2
ROI_CENTER_Y = ROI_Y + ROI_H // 2


# ===================== 像素到厘米标定 =====================
# 图示刻度有效范围约为 -12cm 到 +12cm。
# 请把钢球中心依次放在 -12cm、0cm、+12cm 刻度，记录屏幕 RAW_X，
# 再用实测值替换下面三个像素坐标。
#
# 默认值使用 ROI 两侧各缩进 12 像素，仅保证程序初次运行不除零，
# 不能直接作为正式标定数据。
CALIB_LEFT_X = 95
CALIB_CENTER_X = 372
CALIB_RIGHT_X = 650

# 实测位置（画面绝对X）；UART发送时还会减去ROI_X。
# 当前安装中图像X减小方向为物理正方向，因此：
TASK_POSITIVE_5CM_X = 256
TASK_NEGATIVE_5CM_X = 496
TASK_POSITIVE_5CM_ROI_X = TASK_POSITIVE_5CM_X - ROI_X  # STM32接收255
TASK_NEGATIVE_5CM_ROI_X = TASK_NEGATIVE_5CM_X - ROI_X  # STM32接收495

CALIB_LEFT_CM = 12.0
CALIB_CENTER_CM = 0.0
CALIB_RIGHT_CM = -12.0


# ===================== OpenCV 球心精修 =====================
# YOLO 框外扩像素。应覆盖完整球边缘，但不要扩得过大。
CV_REFINE_MARGIN = 12

# Canny 和形态学参数。
CV_GAUSSIAN_KERNEL = (5, 5)
CV_CANNY_LOW = 45
CV_CANNY_HIGH = 130
CV_MORPH_KERNEL_SIZE = (5, 5)
CV_MORPH_KERNEL = cv2.getStructuringElement(
    cv2.MORPH_ELLIPSE,
    CV_MORPH_KERNEL_SIZE
)

# 轮廓候选过滤参数。
CV_MIN_CONTOUR_AREA = 18
CV_MIN_CIRCULARITY = 0.20
CV_MIN_RADIUS_PX = 3
CV_MAX_RADIUS_PX = 100

# 精修圆心与 YOLO 框中心允许的最大距离。
# 同时会根据 YOLO 框尺寸动态放宽。
CV_MAX_CENTER_DISTANCE_PX = 45

# 如果 OpenCV 精修失败，是否允许退回 YOLO 框中心。
USE_YOLO_CENTER_FALLBACK = True


# ===================== 位置与速度滤波 =====================
# 位置 EMA：越大越跟手，越小越平滑。
POSITION_EMA_ALPHA = 0.65

# 速度 EMA：速度微分噪声更大，因此通常比位置滤波更强。
VELOCITY_EMA_ALPHA = 0.35

# 不合理速度剔除。钢球真实速度超过该值时仍会被限幅，仅用于防止误检跳点。
MAX_ABS_SPEED_CM_S = 250.0

# 检测结果至少满足该置信度才更新位置。
MIN_VALID_CONFIDENCE = CONFIDENCE_THRESHOLD

# 连续丢球达到该帧数后清除位置、速度滤波器，避免重新出现时混入旧位置。
LOST_RESET_FRAMES = 3


# ===================== UART：复用 V8.9 TRACK 协议 =====================
UART_SEND_MIN_INTERVAL_MS = 30
UART_FRAME_LENGTH = 13
UART_FIELD_MAX = 65535
VISION_POS_MAX = ROI_W - 1

# pos_x直接使用ROI内坐标：
#   ROI最左端 -> pos_x = 0
#   ROI中心   -> pos_x = ROI_W // 2
#   ROI最右端 -> pos_x = ROI_W - 1

last_sent_payload = None
last_send_time = 0


class MoveCmd:
    STOP = 0x00
    FORWARD = 0x01


class GripAction:
    # 为保持与 V8.9 TRACK 帧 sign=111 一致，V1.0 固定使用 GRAB=1。
    GRAB = 0x01


class VisionMode:
    NONE = 0x00
    BALL_XY = 0x01


# ===================== 运行状态 =====================
last_target_x = None
filtered_position_cm = None
last_filtered_position_cm = None
filtered_velocity_cm_s = 0.0
last_measure_time_ms = None
lost_frame_count = 0

fps_value = 0.0
fps_frame_count = 0
fps_window_start_ms = 0

debug_print_count = 0


def point_in_pipe_roi(x, y):
    return ROI_X <= x < ROI_RIGHT and ROI_Y <= y < ROI_BOTTOM


def clamp(value, low, high):
    if value < low:
        return low
    if value > high:
        return high
    return value


def clamp_u16(value):
    value = int(value)
    return clamp(value, 0, UART_FIELD_MAX)


def clamp_vision_pos(value):
    value = int(value)
    return clamp(value, 0, VISION_POS_MAX)


def calculate_crc16(data, start_byte, end_byte):
    crc = 0xFFFF
    for i in range(start_byte, end_byte + 1):
        crc ^= data[i]
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


def pack_sign(cmd, vision_mode, grip_action):
    return int(vision_mode) * 100 + int(cmd) * 10 + int(grip_action)


def build_frame(payload):
    # 与 vision_V8.9.py 完全相同的 13 字节帧布局：
    # 55 0D sign angle pos_x pos_y CRC_L CRC_H AA
    frame = bytearray(UART_FRAME_LENGTH)
    frame[0] = 0x55
    frame[1] = UART_FRAME_LENGTH

    for i in range(4):
        value = clamp_u16(payload[i])
        frame[2 + i * 2] = (value >> 8) & 0xFF
        frame[3 + i * 2] = value & 0xFF

    crc16 = calculate_crc16(frame, 0, 9)
    frame[10] = crc16 & 0xFF
    frame[11] = (crc16 >> 8) & 0xFF
    frame[12] = 0xAA
    return frame


def make_track_payload(roi_x_px):
    # V1.0发送以ROI最左端为零点的非负X像素坐标。
    encoded_x = clamp_vision_pos(
        int(round(roi_x_px))
    )
    sign = pack_sign(
        MoveCmd.FORWARD,
        VisionMode.BALL_XY,
        GripAction.GRAB
    )
    return (sign, 0, encoded_x, 0)


def make_no_target_payload():
    # 没有有效目标时切换到 NONE + STOP，避免下位机把旧位置当作新反馈。
    sign = pack_sign(
        MoveCmd.STOP,
        VisionMode.NONE,
        GripAction.GRAB
    )
    return (sign, 0, 0, 0)


def send_payload(payload):
    uart.write(build_frame(payload))


def send_payload_if_needed(payload):
    global last_sent_payload, last_send_time

    now = time.ticks_ms()
    changed = last_sent_payload != payload
    timeout = time.ticks_diff(now, last_send_time) >= UART_SEND_MIN_INTERVAL_MS

    if changed or timeout:
        send_payload(payload)
        last_sent_payload = tuple(payload)
        last_send_time = now


def UART_init():
    # 复用 vision_V8.9.py 的 UART2 引脚。
    # 实际接线变化时必须同步修改。
    fpioa = FPIOA()
    fpioa.set_function(11, FPIOA.UART2_TXD)
    fpioa.set_function(12, FPIOA.UART2_RXD)


def draw_label(img, x, y, text, color=(255, 255, 255), size=24):
    # ARGB OSD 上增加黑色阴影，便于在亮色水管背景上阅读。
    img.draw_string_advanced(x + 1, y + 1, size, text, (0, 0, 0))
    img.draw_string_advanced(x, y, size, text, color)


def linear_map(value, in_min, in_max, out_min, out_max):
    if in_max == in_min:
        return out_min
    ratio = (float(value) - float(in_min)) / float(in_max - in_min)
    return float(out_min) + ratio * float(out_max - out_min)


def pixel_to_cm(x_pixel):
    # 用中心点把水管分成左右两段，分别做线性映射。
    # 这样可以补偿相机没有完全垂直时左右像素比例不一致的问题。
    if x_pixel <= CALIB_CENTER_X:
        return linear_map(
            x_pixel,
            CALIB_LEFT_X,
            CALIB_CENTER_X,
            CALIB_LEFT_CM,
            CALIB_CENTER_CM
        )

    return linear_map(
        x_pixel,
        CALIB_CENTER_X,
        CALIB_RIGHT_X,
        CALIB_CENTER_CM,
        CALIB_RIGHT_CM
    )


def update_position_and_velocity(raw_position_cm, now_ms):
    global filtered_position_cm
    global last_filtered_position_cm
    global filtered_velocity_cm_s
    global last_measure_time_ms

    if filtered_position_cm is None:
        filtered_position_cm = raw_position_cm
        last_filtered_position_cm = raw_position_cm
        filtered_velocity_cm_s = 0.0
        last_measure_time_ms = now_ms
        return filtered_position_cm, filtered_velocity_cm_s

    filtered_position_cm = (
        POSITION_EMA_ALPHA * raw_position_cm
        + (1.0 - POSITION_EMA_ALPHA) * filtered_position_cm
    )

    dt_ms = time.ticks_diff(now_ms, last_measure_time_ms)
    if dt_ms > 0:
        dt_s = dt_ms / 1000.0
        raw_velocity = (
            filtered_position_cm - last_filtered_position_cm
        ) / dt_s
        raw_velocity = clamp(
            raw_velocity,
            -MAX_ABS_SPEED_CM_S,
            MAX_ABS_SPEED_CM_S
        )
        filtered_velocity_cm_s = (
            VELOCITY_EMA_ALPHA * raw_velocity
            + (1.0 - VELOCITY_EMA_ALPHA) * filtered_velocity_cm_s
        )

    last_filtered_position_cm = filtered_position_cm
    last_measure_time_ms = now_ms
    return filtered_position_cm, filtered_velocity_cm_s


def reset_motion_filter():
    global filtered_position_cm
    global last_filtered_position_cm
    global filtered_velocity_cm_s
    global last_measure_time_ms
    global last_target_x

    filtered_position_cm = None
    last_filtered_position_cm = None
    filtered_velocity_cm_s = 0.0
    last_measure_time_ms = None
    last_target_x = None


def parse_yolo_results(res):
    # 兼容 V8.9 已经验证过的 YOLOv5 返回形式。
    dets = []
    if res is None:
        return dets

    def append_det(x1, y1, x2, y2, score, class_id, label):
        if label is None and class_id is not None:
            try:
                class_index = int(class_id)
                if 0 <= class_index < len(LABELS):
                    label = LABELS[class_index]
            except Exception:
                label = None

        try:
            x1 = int(x1)
            y1 = int(y1)
            x2 = int(x2)
            y2 = int(y2)
        except Exception:
            return

        if x2 < x1 or y2 < y1:
            x2 = x1 + max(0, x2)
            y2 = y1 + max(0, y2)

        x1 = clamp(x1, 0, SENSOR_WIDTH - 1)
        y1 = clamp(y1, 0, SENSOR_HEIGHT - 1)
        x2 = clamp(x2, 0, SENSOR_WIDTH)
        y2 = clamp(y2, 0, SENSOR_HEIGHT)

        w = max(0, x2 - x1)
        h = max(0, y2 - y1)
        if w == 0 or h == 0:
            return

        if score is None:
            score = 0.0

        dets.append({
            "x1": x1,
            "y1": y1,
            "x2": x2,
            "y2": y2,
            "w": w,
            "h": h,
            "cx": x1 + w // 2,
            "cy": y1 + h // 2,
            "area": w * h,
            "score": float(score),
            "class_id": class_id,
            "label": label,
            "rect": (x1, y1, w, h),
        })

    if isinstance(res, (tuple, list)) and len(res) == 3:
        boxes = res[0]
        class_ids = res[1]
        scores = res[2]
        if isinstance(boxes, (tuple, list)) and isinstance(class_ids, (tuple, list)):
            count = min(len(boxes), len(class_ids))
            if isinstance(scores, (tuple, list)):
                count = min(count, len(scores))

            for i in range(count):
                box = boxes[i]
                if box is None or len(box) < 4:
                    continue
                score = scores[i] if isinstance(scores, (tuple, list)) else 0.0
                class_id = class_ids[i]

                # K230 aidemo.yolov5_det_postprocess：
                # box = [x, y, width, height]
                append_det(
                    box[0],
                    box[1],
                    box[0] + box[2],
                    box[1] + box[3],
                    score,
                    class_id,
                    None
                )
            return dets

    try:
        entries = res
        for entry in entries:
            if entry is None:
                continue

            x1 = y1 = x2 = y2 = score = class_id = label = None

            if isinstance(entry, dict):
                x1 = entry.get("x1")
                if x1 is None:
                    x1 = entry.get("x")
                y1 = entry.get("y1")
                if y1 is None:
                    y1 = entry.get("y")
                x2 = entry.get("x2")
                y2 = entry.get("y2")
                score = entry.get("score")
                if score is None:
                    score = entry.get("confidence")
                class_id = entry.get("class_id")
                if class_id is None:
                    class_id = entry.get("classid")
                label = entry.get("label")

                if x2 is None and entry.get("w") is not None and x1 is not None:
                    x2 = x1 + entry.get("w")
                if y2 is None and entry.get("h") is not None and y1 is not None:
                    y2 = y1 + entry.get("h")

            elif isinstance(entry, (tuple, list)):
                if len(entry) >= 6:
                    a0, a1, a2, a3, a4, a5 = entry[:6]
                    if int(a0) >= 0 and int(a0) < len(LABELS) and float(a1) <= 1.0:
                        class_id, score, x1, y1, x2, y2 = (
                            a0, a1, a2, a3, a4, a5
                        )
                    else:
                        x1, y1, x2, y2, score, class_id = (
                            a0, a1, a2, a3, a4, a5
                        )
                else:
                    continue
            else:
                continue

            append_det(x1, y1, x2, y2, score, class_id, label)
    except Exception:
        pass

    return dets


def is_ball_label(label):
    if label in BALL_LABEL_NAMES:
        return True

    # 单类别模型在标签尚未改名时仍允许 class_id=0 进入候选。
    if len(LABELS) == 1 and label == LABELS[0]:
        return True

    return False


def select_yolo_ball(detections):
    global last_target_x

    candidates = []
    for det in detections:
        if not is_ball_label(det["label"]):
            continue
        if det["score"] < MIN_VALID_CONFIDENCE:
            continue
        if det["area"] < YOLO_MIN_BOX_AREA or det["area"] > YOLO_MAX_BOX_AREA:
            continue
        if not point_in_pipe_roi(det["cx"], det["cy"]):
            continue
        candidates.append(det)

    if not candidates:
        return None

    # 单球场景优先置信度；检测到多个候选时增加对上一帧位置的连续性偏好。
    def target_score(det):
        score = det["score"] * 1000.0
        if last_target_x is not None:
            score -= abs(det["cx"] - last_target_x) * 2.0
        return score

    return max(candidates, key=target_score)


def intersect_rect(x1, y1, x2, y2, rx1, ry1, rx2, ry2):
    x1 = max(x1, rx1)
    y1 = max(y1, ry1)
    x2 = min(x2, rx2)
    y2 = min(y2, ry2)
    if x2 <= x1 or y2 <= y1:
        return None
    return (x1, y1, x2 - x1, y2 - y1)


def refine_ball_center_with_cv(cv_frame_np, yolo_det):
    # 只处理 YOLO 框附近的小块图像，避免全画面 OpenCV 降低帧率。
    x1 = yolo_det["x1"] - CV_REFINE_MARGIN
    y1 = yolo_det["y1"] - CV_REFINE_MARGIN
    x2 = yolo_det["x2"] + CV_REFINE_MARGIN
    y2 = yolo_det["y2"] + CV_REFINE_MARGIN

    refine_rect = intersect_rect(
        x1, y1, x2, y2,
        ROI_X, ROI_Y, ROI_RIGHT, ROI_BOTTOM
    )
    if refine_rect is None:
        return None

    rx, ry, rw, rh = refine_rect
    if rw < 8 or rh < 8:
        return None

    try:
        roi_np = cv_frame_np[ry:ry + rh, rx:rx + rw]
        gray = cv2.cvtColor(roi_np, cv2.COLOR_BGR2GRAY)
        gray = cv2.GaussianBlur(gray, CV_GAUSSIAN_KERNEL, 0)
        edges = cv2.Canny(gray, CV_CANNY_LOW, CV_CANNY_HIGH)

        # 闭运算：先膨胀再腐蚀，连接钢球边缘的短小断裂。
        closed = cv2.dilate(edges, CV_MORPH_KERNEL, iterations=1)
        closed = cv2.erode(closed, CV_MORPH_KERNEL, iterations=1)

        contours, _ = cv2.findContours(
            closed,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE
        )
    except Exception as e:
        return None

    best = None
    best_score = -1000000.0

    yolo_local_cx = yolo_det["cx"] - rx
    yolo_local_cy = yolo_det["cy"] - ry
    yolo_size = max(yolo_det["w"], yolo_det["h"])
    dynamic_max_dist = max(
        CV_MAX_CENTER_DISTANCE_PX,
        int(yolo_size * 0.8)
    )

    for contour in contours:
        try:
            area = cv2.contourArea(contour)
            if area < CV_MIN_CONTOUR_AREA:
                continue

            perimeter = cv2.arcLength(contour, True)
            if perimeter <= 0:
                continue

            circularity = 4.0 * math.pi * area / (perimeter * perimeter)
            if circularity < CV_MIN_CIRCULARITY:
                continue

            center, radius = cv2.minEnclosingCircle(contour)
            local_cx = float(center[0])
            local_cy = float(center[1])
            radius = float(radius)

            if radius < CV_MIN_RADIUS_PX or radius > CV_MAX_RADIUS_PX:
                continue

            dx = local_cx - yolo_local_cx
            dy = local_cy - yolo_local_cy
            center_distance = math.sqrt(dx * dx + dy * dy)
            if center_distance > dynamic_max_dist:
                continue

            # 同时奖励圆度、面积和靠近 YOLO 中心，抑制水管边沿长轮廓。
            radius_error = abs(radius * 2.0 - yolo_size)
            candidate_score = (
                circularity * 120.0
                + min(area, 2000.0) * 0.02
                - center_distance * 1.5
                - radius_error * 0.5
            )

            if candidate_score > best_score:
                best_score = candidate_score
                best = {
                    "cx": int(round(rx + local_cx)),
                    "cy": int(round(ry + local_cy)),
                    "radius": int(round(radius)),
                    "circularity": circularity,
                    "refine_rect": refine_rect,
                }
        except Exception:
            continue

    return best


def update_fps(now_ms):
    global fps_value, fps_frame_count, fps_window_start_ms

    if fps_window_start_ms == 0:
        fps_window_start_ms = now_ms

    fps_frame_count += 1
    elapsed_ms = time.ticks_diff(now_ms, fps_window_start_ms)
    if elapsed_ms >= 1000:
        fps_value = fps_frame_count * 1000.0 / elapsed_ms
        fps_frame_count = 0
        fps_window_start_ms = now_ms


def draw_static_overlay(img):
    # 水管 ROI。
    img.draw_rectangle(
        PIPE_ROI,
        color=(255, 255, 0),
        thickness=2
    )

    # ROI 中心 O。
    img.draw_line(
        ROI_CENTER_X,
        ROI_Y,
        ROI_CENTER_X,
        ROI_BOTTOM,
        color=(0, 255, 255),
        thickness=2
    )

    # 三个标定位置。
    for x in (CALIB_LEFT_X, CALIB_CENTER_X, CALIB_RIGHT_X):
        img.draw_line(
            int(x),
            ROI_BOTTOM - 12,
            int(x),
            ROI_BOTTOM,
            color=(255, 0, 255),
            thickness=2
        )


def draw_detection_overlay(img, yolo_det, ball_result, source):
    if yolo_det is not None:
        img.draw_rectangle(
            yolo_det["rect"],
            color=(255, 255, 255),
            thickness=2
        )

    if ball_result is None:
        return

    cx = ball_result["cx"]
    cy = ball_result["cy"]
    radius = ball_result["radius"]

    if source == "YOLO+CV":
        color = (0, 255, 0)
    else:
        color = (255, 128, 0)

    if radius > 0:
        img.draw_circle(cx, cy, radius, color=color, thickness=3)
    img.draw_cross(cx, cy, color=color, size=12, thickness=2)

    # 从 ROI 中心到球心的水平偏移线。
    img.draw_line(
        ROI_CENTER_X,
        ROI_CENTER_Y,
        cx,
        ROI_CENTER_Y,
        color=(0, 255, 255),
        thickness=2
    )
    img.draw_line(
        cx,
        ROI_CENTER_Y,
        cx,
        cy,
        color=(0, 255, 255),
        thickness=2
    )


def draw_debug_overlay(
    img,
    valid,
    source,
    yolo_det,
    ball_result,
    raw_position_cm,
    position_cm,
    velocity_cm_s,
    offset_px,
    uart_payload
):
    # 左上角调试文字区域。
    line_x = 8
    line_y = 6
    line_h = 25
    text_size = 22

    draw_label(
        img, line_x, line_y,
        "{} FPS:{:.1f}".format(VERSION, fps_value),
        (255, 255, 0), text_size
    )
    line_y += line_h

    if valid:
        score = yolo_det["score"] if yolo_det is not None else 0.0
        radius = ball_result["radius"] if ball_result is not None else 0
        draw_label(
            img, line_x, line_y,
            "DET:{} CONF:{:.2f} R:{}".format(source, score, radius),
            (0, 255, 0), text_size
        )
        line_y += line_h

        draw_label(
            img, line_x, line_y,
            "RAW_X:{} OFFSET:{:+d}px".format(
                ball_result["cx"],
                int(offset_px)
            ),
            (255, 255, 255), text_size
        )
        line_y += line_h

        draw_label(
            img, line_x, line_y,
            "RAW:{:+.2f}cm POS:{:+.2f}cm".format(
                raw_position_cm,
                position_cm
            ),
            (255, 255, 255), text_size
        )
        line_y += line_h

        draw_label(
            img, line_x, line_y,
            "VEL:{:+.2f}cm/s".format(velocity_cm_s),
            (255, 255, 255), text_size
        )
        line_y += line_h

        draw_label(
            img, line_x, line_y,
            "UART SIGN:{} ROI_X:{} OFFSET:{:+d}".format(
                uart_payload[0],
                uart_payload[2],
                int(offset_px)
            ),
            (0, 255, 255), text_size
        )
    else:
        draw_label(
            img, line_x, line_y,
            "DET:LOST - SEND NONE/STOP",
            (255, 0, 0), text_size
        )
        line_y += line_h
        draw_label(
            img, line_x, line_y,
            "UART SIGN:{} X:{}".format(
                uart_payload[0],
                uart_payload[2]
            ),
            (255, 0, 0), text_size
        )


def validate_config():
    if ROI_X < 0 or ROI_Y < 0:
        raise ValueError("PIPE_ROI origin must be non-negative")
    if ROI_RIGHT > SENSOR_WIDTH or ROI_BOTTOM > SENSOR_HEIGHT:
        raise ValueError("PIPE_ROI exceeds sensor frame")
    if ROI_W <= 0 or ROI_H <= 0:
        raise ValueError("PIPE_ROI width/height must be positive")
    if not (CALIB_LEFT_X < CALIB_CENTER_X < CALIB_RIGHT_X):
        raise ValueError("Calibration pixels must satisfy LEFT < CENTER < RIGHT")
    if CALIB_CENTER_X != ROI_CENTER_X:
        print("WARNING: CALIB_CENTER_X is not equal to ROI_CENTER_X")
        print("UART pos_x zero still uses the ROI left edge")
    if not (CALIB_LEFT_X < TASK_POSITIVE_5CM_X < CALIB_CENTER_X <
            TASK_NEGATIVE_5CM_X < CALIB_RIGHT_X):
        raise ValueError("Image-X targets must satisfy +5cm < center < -5cm")


try:
    validate_config()

    # ===================== 相机初始化 =====================
    sensor = Sensor(id=sensor_id)
    sensor.reset()

    sensor.set_framesize(
        width=SENSOR_WIDTH,
        height=SENSOR_HEIGHT,
        chn=DISPLAY_CHN
    )
    sensor.set_pixformat(Sensor.YUV420SP, chn=DISPLAY_CHN)

    # K230 OpenCV 使用打包 RGB888，不使用 YOLO 的 RGBP888 ndarray。
    sensor.set_framesize(
        width=SENSOR_WIDTH,
        height=SENSOR_HEIGHT,
        chn=CV_CHN
    )
    sensor.set_pixformat(Sensor.RGB888, chn=CV_CHN)

    sensor.set_framesize(
        width=SENSOR_WIDTH,
        height=SENSOR_HEIGHT,
        chn=YOLO_CHN
    )
    sensor.set_pixformat(Sensor.RGBP888, chn=YOLO_CHN)

    bind_info = sensor.bind_info(x=0, y=0, chn=DISPLAY_CHN)
    Display.bind_layer(**bind_info, layer=Display.LAYER_VIDEO1)
    Display.init(
        Display.ST7701,
        width=SENSOR_WIDTH,
        height=SENSOR_HEIGHT,
        to_ide=True,
        osd_num=1
    )

    MediaManager.init()
    sensor.run()
    osd_img = image.Image(SENSOR_WIDTH, SENSOR_HEIGHT, image.ARGB8888)

    # ===================== YOLOv5 初始化 =====================
    yolo = YOLOv5(
        task_type="detect",
        mode="video",
        kmodel_path=KMODEL_PATH,
        labels=LABELS,
        rgb888p_size=RGB888P_SIZE,
        model_input_size=MODEL_INPUT_SIZE,
        display_size=DISPLAY_SIZE,
        conf_thresh=CONFIDENCE_THRESHOLD,
        nms_thresh=NMS_THRESHOLD,
        max_boxes_num=MAX_BOXES_NUM,
        debug_mode=0
    )
    yolo.config_preprocess()

    # ===================== UART 初始化 =====================
    UART_init()
    uart = UART(
        UART.UART2,
        baudrate=115200,
        bits=UART.EIGHTBITS,
        parity=UART.PARITY_NONE,
        stop=UART.STOPBITS_ONE,
        timeout=0
    )

    send_payload_if_needed(make_no_target_payload())

    print("system start... ({})".format(VERSION))
    print("KMODEL_PATH:", KMODEL_PATH)
    print("LABELS:", LABELS)
    print("PIPE_ROI:", PIPE_ROI)
    print(
        "CALIB_X: left={} center={} right={}".format(
            CALIB_LEFT_X,
            CALIB_CENTER_X,
            CALIB_RIGHT_X
        )
    )
    print(
        "UART TRACK decode: roi_x_px = pos_x, range 0..{}".format(
            VISION_POS_MAX
        )
    )
    print(
        "TASK targets (ROI X): +5cm={} center={} -5cm={}".format(
            TASK_POSITIVE_5CM_ROI_X,
            CALIB_CENTER_X - ROI_X,
            TASK_NEGATIVE_5CM_ROI_X
        )
    )

    while True:
        os.exitpoint()
        now_ms = time.ticks_ms()
        update_fps(now_ms)

        try:
            osd_img.clear()
        except Exception:
            pass

        # YOLO 与 OpenCV 分别使用正确的相机像素格式。
        yolo_img = sensor.snapshot(chn=YOLO_CHN)
        yolo_np = yolo_img.to_numpy_ref()
        yolo_res = yolo.run(yolo_np)

        cv_img = sensor.snapshot(chn=CV_CHN)
        cv_np = cv_img.to_numpy_ref()

        dets = parse_yolo_results(yolo_res)
        yolo_ball = select_yolo_ball(dets)

        valid = False
        source = "NONE"
        ball_result = None
        raw_position_cm = 0.0
        position_cm = 0.0
        velocity_cm_s = filtered_velocity_cm_s
        offset_px = 0
        roi_x_px = 0

        if yolo_ball is not None:
            cv_result = refine_ball_center_with_cv(cv_np, yolo_ball)

            if cv_result is not None:
                ball_result = cv_result
                source = "YOLO+CV"
            elif USE_YOLO_CENTER_FALLBACK:
                ball_result = {
                    "cx": yolo_ball["cx"],
                    "cy": yolo_ball["cy"],
                    "radius": int(
                        round(max(yolo_ball["w"], yolo_ball["h"]) / 2.0)
                    ),
                    "circularity": 0.0,
                    "refine_rect": None,
                }
                source = "YOLO"

        if ball_result is not None:
            ball_x = clamp(ball_result["cx"], ROI_X, ROI_RIGHT - 1)
            ball_y = clamp(ball_result["cy"], ROI_Y, ROI_BOTTOM - 1)
            ball_result["cx"] = ball_x
            ball_result["cy"] = ball_y

            roi_x_px = int(ball_x - ROI_X)
            offset_px = int(roi_x_px - ROI_W // 2)
            raw_position_cm = pixel_to_cm(ball_x)
            position_cm, velocity_cm_s = update_position_and_velocity(
                raw_position_cm,
                now_ms
            )

            last_target_x = ball_x
            lost_frame_count = 0
            uart_payload = make_track_payload(roi_x_px)
            valid = True
        else:
            lost_frame_count += 1
            if lost_frame_count >= LOST_RESET_FRAMES:
                reset_motion_filter()
            uart_payload = make_no_target_payload()

        send_payload_if_needed(uart_payload)

        draw_static_overlay(osd_img)
        draw_detection_overlay(
            osd_img,
            yolo_ball,
            ball_result,
            source
        )
        draw_debug_overlay(
            osd_img,
            valid,
            source,
            yolo_ball,
            ball_result,
            raw_position_cm,
            position_cm,
            velocity_cm_s,
            offset_px,
            uart_payload
        )

        Display.show_image(osd_img, 0, 0, Display.LAYER_OSD0)

        debug_print_count += 1
        if debug_print_count % 30 == 0:
            if valid:
                print(
                    "x={} offset={:+d}px raw={:+.2f}cm "
                    "pos={:+.2f}cm vel={:+.2f}cm/s uart_x={}".format(
                        ball_result["cx"],
                        offset_px,
                        raw_position_cm,
                        position_cm,
                        velocity_cm_s,
                        uart_payload[2]
                    )
                )
            else:
                print("ball lost, NONE/STOP")
            gc.collect()

        del cv_np
        del cv_img
        del yolo_np
        del yolo_img

        time.sleep_ms(5)

except Exception as e:
    print("Error:", e)

finally:
    try:
        if sensor is not None:
            sensor.stop()
    except Exception:
        pass

    try:
        if yolo is not None:
            yolo.deinit()
    except Exception:
        pass

    try:
        if uart is not None:
            uart.deinit()
    except Exception:
        pass

    try:
        Display.deinit()
    except Exception:
        pass

    try:
        MediaManager.deinit()
    except Exception:
        pass

    gc.collect()
