from maix import app, camera, display, image, nn, tensor, time,uart
import cv2
import numpy as np


MODEL = "/root/models/model_276071.mud"
LABELS = ["a4_rect"]
MODEL_DUAL_BUFF_MODE = True
RAW_CONF_TH = 0.25
TRACK_CONF_TH = 0.35
NEW_CONF_TH = 0.45
IOU_TH = 0.45
MIN_SIDE_PX = 28
MIN_AREA_RATIO = 0.012
MAX_SHAPE_RATIO = 2.20
QUAD_MIN_AREA_RATIO = 0.15
QUAD_MAX_AREA_RATIO = 1.05
QUAD_MAX_OUTSIDE_DET_PX = 2
QUAD_MAX_SIDE_RATIO = 5.0
QUAD_MIN_SIDE_PX = 12
QUAD_MAX_OPPOSITE_SIDE_RATIO = 2.8
QUAD_MIN_ANGLE_DEG = 55.0
QUAD_MAX_ANGLE_DEG = 95.0
PAPER_MIN_AREA_RATIO = 0.18
PAPER_MAX_AREA_RATIO = 1.15
PAPER_CENTER_DET_MAX_OFFSET_RATIO = 0.20
PAPER_CENTER_MOMENT_MAX_DELTA_RATIO = 0.08
QUAD_CENTER_MAX_DELTA_PX = 35
QUAD_BLEND_WEIGHT = 0.0
MATCH_IOU_TH = 0.30
MATCH_CENTER_RATIO = 0.10
CONFIRM_FRAMES = 2
SWITCH_CONFIRM_FRAMES = 3
KEEP_FRAMES = 3
CENTER_MAX_JUMP_RATIO = 0.08
SMOOTH_ALPHA = 0.65
INFO_SCALE = 2
LABEL_SCALE = 2
INFO_X = 4
INFO_Y = 4
INFO_W = 250
INFO_H = 48
BINARY_PREVIEW_X = 4
BINARY_PREVIEW_MARGIN = 4
BINARY_PREVIEW_W = 160
BINARY_PREVIEW_H = 120
BOX_PAD = 12
BINARY_ADAPTIVE_BLOCK_SIZE = 27
BINARY_ADAPTIVE_C = 0
BINARY_FLOOD_MARGIN = 3
BINARY_FLOOD_LO_DIFF = 100
BINARY_FLOOD_UP_DIFF = 100
BINARY_FLOOD_FILL_VALUE = 255
WHITE_MIN_V = 170
WHITE_MAX_S = 80
WHITE_CLOSE_KERNEL = 7
WHITE_OPEN_KERNEL = 3
WHITE_LOWER = np.array([0, 0, WHITE_MIN_V], dtype=np.uint8)
WHITE_UPPER = np.array([179, WHITE_MAX_S, 255], dtype=np.uint8)
WHITE_CLOSE_KERNEL_MAT = np.ones((WHITE_CLOSE_KERNEL, WHITE_CLOSE_KERNEL), np.uint8)
WHITE_OPEN_KERNEL_MAT = np.ones((WHITE_OPEN_KERNEL, WHITE_OPEN_KERNEL), np.uint8)
DRAW_CORNER_RADIUS = 8
DRAW_CORNER_LINE_THICKNESS = 4
DRAW_CENTER_HALF_SIZE = 4
DRAW_CENTER_LINE_THICKNESS = 3
DRAW_KALMAN_CENTER_RADIUS = 5
DROP_FRAME_BOX_THICKNESS = 3
KALMAN_PROCESS_NOISE = 1.0
KALMAN_MEASUREMENT_NOISE = 16.0
KALMAN_INITIAL_COVARIANCE = 100.0
device = "/dev/ttyS4"
serial0 = uart.UART(device, 921600)
UART_HEADER = 0xB3
MODEL_MISS_SEND_X = 305
MODEL_MISS_SEND_Y = 295



class KalmanAxisFilter:
    def __init__(self, process_noise, measurement_noise, initial_covariance):
        self.process_noise = float(process_noise)
        self.measurement_noise = float(measurement_noise)
        self.initial_covariance = float(initial_covariance)
        self.ready = False

    def reset(self):
        self.ready = False

    def update(self, measurement):
        measurement = float(measurement)
        if not self.ready:
            self.pos = measurement
            self.vel = 0.0
            self.p00 = self.initial_covariance
            self.p01 = 0.0
            self.p10 = 0.0
            self.p11 = self.initial_covariance
            self.ready = True
            return self.pos

        self.pos += self.vel

        p00 = self.p00 + self.p01 + self.p10 + self.p11 + self.process_noise
        p01 = self.p01 + self.p11
        p10 = self.p10 + self.p11
        p11 = self.p11 + self.process_noise

        residual = measurement - self.pos
        s = p00 + self.measurement_noise
        k0 = p00 / s
        k1 = p10 / s

        self.pos += k0 * residual
        self.vel += k1 * residual

        self.p00 = p00 - k0 * p00
        self.p01 = p01 - k0 * p01
        self.p10 = p10 - k1 * p00
        self.p11 = p11 - k1 * p01
        return self.pos


class KalmanCenterFilter:
    def __init__(self, process_noise, measurement_noise, initial_covariance):
        self.x_filter = KalmanAxisFilter(process_noise, measurement_noise, initial_covariance)
        self.y_filter = KalmanAxisFilter(process_noise, measurement_noise, initial_covariance)

    def reset(self):
        self.x_filter.reset()
        self.y_filter.reset()

    def update(self, x, y):
        filtered_x = self.x_filter.update(x)
        filtered_y = self.y_filter.update(y)
        return int(round(filtered_x)), int(round(filtered_y))


def sigmoid(x):
    return 1.0 / (1.0 + np.exp(-x))


def nms(boxes, scores, iou_th):
    if len(boxes) == 0:
        return []
    x1 = boxes[:, 0]
    y1 = boxes[:, 1]
    x2 = boxes[:, 2]
    y2 = boxes[:, 3]
    areas = np.maximum(0.0, x2 - x1) * np.maximum(0.0, y2 - y1)
    order = scores.argsort()[::-1]
    keep = []
    while order.size > 0:
        i = order[0]
        keep.append(i)
        if order.size == 1:
            break
        xx1 = np.maximum(x1[i], x1[order[1:]])
        yy1 = np.maximum(y1[i], y1[order[1:]])
        xx2 = np.minimum(x2[i], x2[order[1:]])
        yy2 = np.minimum(y2[i], y2[order[1:]])
        w = np.maximum(0.0, xx2 - xx1)
        h = np.maximum(0.0, yy2 - yy1)
        inter = w * h
        union = areas[i] + areas[order[1:]] - inter + 1e-6
        iou = inter / union
        order = order[1:][iou < iou_th]
    return keep


def det_width(det):
    return max(0, det["x2"] - det["x1"])


def det_height(det):
    return max(0, det["y2"] - det["y1"])


def det_area(det):
    return det_width(det) * det_height(det)


def det_center(det):
    return (
        0.5 * (det["x1"] + det["x2"]),
        0.5 * (det["y1"] + det["y2"]),
    )


def det_center_in_roi(det):
    return True


def det_iou(a, b):
    xx1 = max(a["x1"], b["x1"])
    yy1 = max(a["y1"], b["y1"])
    xx2 = min(a["x2"], b["x2"])
    yy2 = min(a["y2"], b["y2"])
    w = max(0.0, xx2 - xx1)
    h = max(0.0, yy2 - yy1)
    inter = w * h
    union = det_area(a) + det_area(b) - inter + 1e-6
    return inter / union


def same_target(a, b, input_w, input_h):
    if a is None or b is None:
        return False
    if det_iou(a, b) >= MATCH_IOU_TH:
        return True

    ax, ay = det_center(a)
    bx, by = det_center(b)
    diag = max(1.0, (input_w * input_w + input_h * input_h) ** 0.5)
    center_dist = ((ax - bx) ** 2 + (ay - by) ** 2) ** 0.5
    if center_dist > MATCH_CENTER_RATIO * diag:
        return False

    area_a = det_area(a)
    area_b = det_area(b)
    if min(area_a, area_b) <= 0:
        return False
    area_ratio = max(area_a, area_b) / min(area_a, area_b)
    return area_ratio <= 2.0


def smooth_det(prev_det, new_det):
    if prev_det is None:
        return dict(new_det)
    alpha = SMOOTH_ALPHA
    out = dict(new_det)
    for k in ("x1", "y1", "x2", "y2"):
        out[k] = int(round(alpha * new_det[k] + (1.0 - alpha) * prev_det[k]))
    out["score"] = float(max(new_det["score"], prev_det["score"] * 0.85))
    return out


def filter_candidates(dets, input_w, input_h, min_score):
    valid = []
    img_area = float(input_w * input_h)
    for det in dets:
        if det["score"] < min_score:
            continue
        if not det_center_in_roi(det):
            continue

        w = det_width(det)
        h = det_height(det)
        if w < MIN_SIDE_PX or h < MIN_SIDE_PX:
            continue

        area_ratio = (w * h) / img_area
        if area_ratio < MIN_AREA_RATIO:
            continue

        shape_ratio = max(w, h) / max(1.0, min(w, h))
        if shape_ratio > MAX_SHAPE_RATIO:
            continue

        valid.append(det)

    valid.sort(key=lambda x: x["score"], reverse=True)
    return valid


def decode_outputs(outs, input_w, input_h):
    cls = tensor.tensor_to_numpy_float32(outs["/model.23/Concat_1_output_0"], copy=True)
    box = tensor.tensor_to_numpy_float32(outs["/model.23/Concat_2_output_0"], copy=True)

    cls = np.asarray(cls, dtype=np.float32)
    box = np.asarray(box, dtype=np.float32)
    cls = cls.reshape((-1, cls.shape[-1]))
    box = box.reshape((-1, box.shape[-1]))

    s8 = (input_w // 8) * (input_h // 8)
    s16 = (input_w // 16) * (input_h // 16)
    s32 = (input_w // 32) * (input_h // 32)
    strides = np.concatenate([
        np.full((s8, 1), 8.0, dtype=np.float32),
        np.full((s16, 1), 16.0, dtype=np.float32),
        np.full((s32, 1), 32.0, dtype=np.float32),
    ], axis=0)

    if box.shape[0] != strides.shape[0]:
        raise RuntimeError(f"unexpected anchor count: box={box.shape}, strides={strides.shape}")

    box = box * strides
    cls = sigmoid(cls)

    if cls.shape[1] == 1:
        scores = cls[:, 0]
        class_ids = np.zeros((cls.shape[0],), dtype=np.int32)
    else:
        class_ids = np.argmax(cls, axis=1)
        scores = cls[np.arange(cls.shape[0]), class_ids]

    keep = scores >= RAW_CONF_TH
    if not np.any(keep):
        return []

    box = box[keep]
    scores = scores[keep]
    class_ids = class_ids[keep]

    cx = box[:, 0]
    cy = box[:, 1]
    w = box[:, 2]
    h = box[:, 3]
    x1 = np.clip(cx - w / 2, 0, input_w - 1)
    y1 = np.clip(cy - h / 2, 0, input_h - 1)
    x2 = np.clip(cx + w / 2, 0, input_w - 1)
    y2 = np.clip(cy + h / 2, 0, input_h - 1)
    boxes_xyxy = np.stack([x1, y1, x2, y2], axis=1)

    result = []
    for cls_id in np.unique(class_ids):
        idx = np.where(class_ids == cls_id)[0]
        keep_idx = nms(boxes_xyxy[idx], scores[idx], IOU_TH)
        for i in keep_idx:
            j = idx[i]
            result.append({
                "class_id": int(class_ids[j]),
                "score": float(scores[j]),
                "x1": int(boxes_xyxy[j][0]),
                "y1": int(boxes_xyxy[j][1]),
                "x2": int(boxes_xyxy[j][2]),
                "y2": int(boxes_xyxy[j][3]),
            })
    return result


def detect_yolov5_outputs(detector, img, frame_w, frame_h):
    detector_w = int(detector.input_width())
    detector_h = int(detector.input_height())
    if frame_w == detector_w and frame_h == detector_h:
        img_ai = img
        scale_x = 1.0
        scale_y = 1.0
    else:
        img_ai = img.resize(detector_w, detector_h)
        scale_x = float(frame_w) / max(1.0, float(detector_w))
        scale_y = float(frame_h) / max(1.0, float(detector_h))

    objs = detector.detect(img_ai, conf_th=RAW_CONF_TH, iou_th=IOU_TH)
    dets = []
    for obj in objs:
        x1 = int(round(float(obj.x) * scale_x))
        y1 = int(round(float(obj.y) * scale_y))
        x2 = int(round(float(obj.x + obj.w) * scale_x))
        y2 = int(round(float(obj.y + obj.h) * scale_y))
        x1 = max(0, min(frame_w - 1, x1))
        y1 = max(0, min(frame_h - 1, y1))
        x2 = max(0, min(frame_w - 1, x2))
        y2 = max(0, min(frame_h - 1, y2))
        if x2 <= x1 or y2 <= y1:
            continue
        dets.append({
            "class_id": int(obj.class_id),
            "score": float(obj.score),
            "x1": x1,
            "y1": y1,
            "x2": x2,
            "y2": y2,
        })
    return dets


def sort_corners(corners):
    corners = np.asarray(corners, dtype=np.float32)
    rect = np.zeros((4, 2), dtype=np.float32)
    s = corners.sum(axis=1)
    rect[0] = corners[np.argmin(s)]
    rect[2] = corners[np.argmax(s)]
    diff = np.diff(corners, axis=1)
    rect[1] = corners[np.argmin(diff)]
    rect[3] = corners[np.argmax(diff)]
    return rect.astype(np.int32)


def quad_area(corners):
    pts = np.asarray(corners, dtype=np.float32)
    area = 0.0
    for i in range(4):
        j = (i + 1) % 4
        area += float(pts[i][0] * pts[j][1] - pts[j][0] * pts[i][1])
    return abs(area) * 0.5


def point_cross(a, b, c):
    return float((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]))


def segments_cross(a, b, c, d):
    ab_c = point_cross(a, b, c)
    ab_d = point_cross(a, b, d)
    cd_a = point_cross(c, d, a)
    cd_b = point_cross(c, d, b)
    return (ab_c * ab_d < 0.0) and (cd_a * cd_b < 0.0)


def angle_degrees(prev_pt, curr_pt, next_pt):
    v1x = float(prev_pt[0] - curr_pt[0])
    v1y = float(prev_pt[1] - curr_pt[1])
    v2x = float(next_pt[0] - curr_pt[0])
    v2y = float(next_pt[1] - curr_pt[1])
    len1 = (v1x * v1x + v1y * v1y) ** 0.5
    len2 = (v2x * v2x + v2y * v2y) ** 0.5
    if len1 <= 1e-6 or len2 <= 1e-6:
        return 0.0

    cos_value = (v1x * v2x + v1y * v2y) / (len1 * len2)
    cos_value = max(-1.0, min(1.0, cos_value))
    return float(np.degrees(np.arccos(cos_value)))


def valid_quad_corners(corners, det):
    pts = np.asarray(corners, dtype=np.float32)
    side_lengths = []
    for i in range(4):
        j = (i + 1) % 4
        dx = float(pts[j][0] - pts[i][0])
        dy = float(pts[j][1] - pts[i][1])
        side_lengths.append((dx * dx + dy * dy) ** 0.5)

    min_side = min(side_lengths)
    max_side = max(side_lengths)
    if min_side < QUAD_MIN_SIDE_PX:
        return False
    if max_side / max(1.0, min_side) > QUAD_MAX_SIDE_RATIO:
        return False

    if segments_cross(pts[0], pts[1], pts[2], pts[3]):
        return False
    if segments_cross(pts[1], pts[2], pts[3], pts[0]):
        return False

    cross_values = [
        point_cross(pts[i], pts[(i + 1) % 4], pts[(i + 2) % 4])
        for i in range(4)
    ]
    if not (all(v > 0.0 for v in cross_values) or all(v < 0.0 for v in cross_values)):
        return False

    det_area_value = max(1.0, float((det["x2"] - det["x1"]) * (det["y2"] - det["y1"])))
    if quad_area(pts) < QUAD_MIN_AREA_RATIO * det_area_value:
        return False
    if quad_area(pts) > QUAD_MAX_AREA_RATIO * det_area_value:
        return False

    return True


def diagonal_intersection(corners):
    pts = np.asarray(corners, dtype=np.float32)
    p1 = pts[0]
    p2 = pts[2]
    p3 = pts[1]
    p4 = pts[3]

    x1, y1 = p1
    x2, y2 = p2
    x3, y3 = p3
    x4, y4 = p4
    denom = (x1 - x2) * (y3 - y4) - (y1 - y2) * (x3 - x4)
    if abs(float(denom)) < 1e-6:
        center = np.mean(pts, axis=0)
        return int(round(float(center[0]))), int(round(float(center[1])))

    det1 = x1 * y2 - y1 * x2
    det2 = x3 * y4 - y3 * x4
    px = (det1 * (x3 - x4) - (x1 - x2) * det2) / denom
    py = (det1 * (y3 - y4) - (y1 - y2) * det2) / denom
    return int(round(float(px))), int(round(float(py)))


def center_jump_too_large(x, y, last_x, last_y, input_w, input_h):
    if last_x < 0 or last_y < 0:
        return False

    dx = float(x - last_x)
    dy = float(y - last_y)
    dist = (dx * dx + dy * dy) ** 0.5
    diag = max(1.0, (input_w * input_w + input_h * input_h) ** 0.5)
    max_jump = max(45.0, CENTER_MAX_JUMP_RATIO * diag)
    return dist > max_jump


def center_distance_px(ax, ay, bx, by):
    dx = float(ax - bx)
    dy = float(ay - by)
    return (dx * dx + dy * dy) ** 0.5


def det_contains_point(det, x, y, margin):
    return (
        det["x1"] - margin <= x <= det["x2"] + margin
        and det["y1"] - margin <= y <= det["y2"] + margin
    )


def corners_near_det(corners, det, margin):
    pts = np.asarray(corners, dtype=np.float32)
    for p in pts:
        if not det_contains_point(det, float(p[0]), float(p[1]), margin):
            return False
    return True


def corners_inside_det(corners, det):
    pts = np.asarray(corners, dtype=np.float32)
    x_min = float(np.min(pts[:, 0]))
    y_min = float(np.min(pts[:, 1]))
    x_max = float(np.max(pts[:, 0]))
    y_max = float(np.max(pts[:, 1]))
    margin = QUAD_MAX_OUTSIDE_DET_PX
    return (
        x_min >= det["x1"] - margin
        and y_min >= det["y1"] - margin
        and x_max <= det["x2"] + margin
        and y_max <= det["y2"] + margin
    )


def contour_centroid(contour):
    moments = cv2.moments(contour)
    if abs(float(moments["m00"])) < 1e-6:
        return None
    return (
        float(moments["m10"]) / float(moments["m00"]),
        float(moments["m01"]) / float(moments["m00"]),
    )


def paper_measurement_from_mask(binary, crop_x1, crop_y1, det, source):
    contours, _ = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None

    largest_contour = max(contours, key=cv2.contourArea)
    contour_area = float(cv2.contourArea(largest_contour))
    det_area_value = max(1.0, float((det["x2"] - det["x1"]) * (det["y2"] - det["y1"])))
    if contour_area < PAPER_MIN_AREA_RATIO * det_area_value:
        return None
    if contour_area > PAPER_MAX_AREA_RATIO * det_area_value:
        return None

    hull = cv2.convexHull(largest_contour)
    rect = cv2.minAreaRect(hull)
    (rect_cx, rect_cy), (rect_w, rect_h), _ = rect
    hull_centroid = contour_centroid(hull)
    if hull_centroid is None:
        return None

    center_x = int(round(float(rect_cx) + crop_x1))
    center_y = int(round(float(rect_cy) + crop_y1))
    moment_center_x = int(round(float(hull_centroid[0]) + crop_x1))
    moment_center_y = int(round(float(hull_centroid[1]) + crop_y1))
    det_cx, det_cy = det_center(det)
    det_diag = max(1.0, (det_width(det) * det_width(det) + det_height(det) * det_height(det)) ** 0.5)
    if center_distance_px(center_x, center_y, moment_center_x, moment_center_y) > max(25.0, PAPER_CENTER_MOMENT_MAX_DELTA_RATIO * det_diag):
        return None
    if center_distance_px(center_x, center_y, det_cx, det_cy) > max(35.0, PAPER_CENTER_DET_MAX_OFFSET_RATIO * det_diag):
        return None
    if not det_contains_point(det, center_x, center_y, BOX_PAD):
        return None

    min_side = min(float(rect_w), float(rect_h))
    max_side = max(float(rect_w), float(rect_h))
    if min_side < QUAD_MIN_SIDE_PX:
        return None
    if max_side / max(1.0, min_side) > QUAD_MAX_SIDE_RATIO:
        return None

    epsilon = 0.02 * cv2.arcLength(hull, True)
    approx = cv2.approxPolyDP(hull, epsilon, True)
    if len(approx) == 4:
        corners = approx.reshape((4, 2))
    else:
        corners = cv2.boxPoints(rect)

    corners = sort_corners(corners)
    corners[:, 0] += crop_x1
    corners[:, 1] += crop_y1
    if not valid_quad_corners(corners, det) or not corners_inside_det(corners, det):
        return None

    return {
        "center_x": center_x,
        "center_y": center_y,
        "corners": corners,
        "area": contour_area,
        "source": source,
    }


def white_paper_mask(crop):
    hsv = cv2.cvtColor(crop, cv2.COLOR_RGB2HSV)
    mask = cv2.inRange(hsv, WHITE_LOWER, WHITE_UPPER)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, WHITE_CLOSE_KERNEL_MAT)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, WHITE_OPEN_KERNEL_MAT)
    return mask


def binary_paper_mask(crop):
    gray = cv2.cvtColor(crop, cv2.COLOR_RGB2GRAY)
    binary = cv2.adaptiveThreshold(
        gray,
        255,
        cv2.ADAPTIVE_THRESH_MEAN_C,
        cv2.THRESH_BINARY_INV,
        BINARY_ADAPTIVE_BLOCK_SIZE,
        BINARY_ADAPTIVE_C,
    )

    h, w = binary.shape[:2]
    mask = np.zeros((h + 2, w + 2), np.uint8)
    margin = BINARY_FLOOD_MARGIN
    seed_points = [
        (margin, margin),
        (w - margin, margin),
        (margin, h - margin),
        (w - margin, h - margin),
        (w // 2, margin),
        (w // 2, h - margin),
        (margin, h // 2),
        (w - margin, h // 2),
    ]
    flood_flags = 8 | cv2.FLOODFILL_FIXED_RANGE
    for seed_point in seed_points:
        cv2.floodFill(
            binary,
            mask,
            seed_point,
            BINARY_FLOOD_FILL_VALUE,
            loDiff=BINARY_FLOOD_LO_DIFF,
            upDiff=BINARY_FLOOD_UP_DIFF,
            flags=flood_flags,
        )

    binary = cv2.bitwise_not(binary)
    return binary


def draw_binary_preview(img, binary, input_h):
    preview_y = input_h - BINARY_PREVIEW_H - BINARY_PREVIEW_MARGIN
    img.draw_rect(
        BINARY_PREVIEW_X - 1,
        preview_y - 1,
        BINARY_PREVIEW_W + 2,
        BINARY_PREVIEW_H + 2,
        color=image.COLOR_WHITE,
        thickness=1,
    )

    if binary is None:
        img.draw_rect(
            BINARY_PREVIEW_X,
            preview_y,
            BINARY_PREVIEW_W,
            BINARY_PREVIEW_H,
            color=image.COLOR_BLACK,
            thickness=-1,
        )
        return

    preview = cv2.resize(binary, (BINARY_PREVIEW_W, BINARY_PREVIEW_H), interpolation=cv2.INTER_NEAREST)
    preview_rgb = cv2.cvtColor(preview, cv2.COLOR_GRAY2RGB)
    preview_img = image.cv2image(preview_rgb, bgr=False, copy=True)
    img.draw_image(BINARY_PREVIEW_X, preview_y, preview_img)


def find_a4_measurement_in_box(img_cv, det, img_w, img_h):
    crop_x1 = max(0, det["x1"] - BOX_PAD)
    crop_y1 = max(0, det["y1"] - BOX_PAD)
    crop_x2 = min(img_w, det["x2"] + BOX_PAD)
    crop_y2 = min(img_h, det["y2"] + BOX_PAD)

    if crop_x2 - crop_x1 < 24 or crop_y2 - crop_y1 < 24:
        return None, None

    crop = img_cv[crop_y1:crop_y2, crop_x1:crop_x2]
    if crop is None or crop.size == 0:
        return None, None

    binary = binary_paper_mask(crop)
    contours, _ = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None, binary

    largest_contour = max(contours, key=cv2.contourArea)
    contour_area = float(cv2.contourArea(largest_contour))
    if contour_area <= 0.0:
        return None, binary

    contour_perimeter = float(cv2.arcLength(largest_contour, True))
    epsilon = 0.02 * contour_perimeter
    approx = cv2.approxPolyDP(largest_contour, epsilon, True)
    if len(approx) == 4:
        corners = approx.reshape((4, 2))
    else:
        rect = cv2.minAreaRect(largest_contour)
        corners = cv2.boxPoints(rect)

    corners = sort_corners(corners)
    corners[:, 0] += crop_x1
    corners[:, 1] += crop_y1
    if not valid_quad_corners(corners, det) or not corners_inside_det(corners, det):
        return None, binary

    center_x, center_y = diagonal_intersection(corners)
    return {
        "center_x": center_x,
        "center_y": center_y,
        "corners": corners,
        "area": contour_area,
        "perimeter": contour_perimeter,
        "source": "corner",
    }, binary


detector = nn.YOLOv5(model=MODEL, dual_buff=MODEL_DUAL_BUFF_MODE)
print("YOLOv5 load ok")
print("detector input:", detector.input_width(), detector.input_height())

INPUT_W = int(detector.input_width())
INPUT_H = int(detector.input_height())
cam = camera.Camera(INPUT_W, INPUT_H, detector.input_format())
disp = display.Display()
last_ms = time.ticks_ms()
fps = 0.0
stable_det = None
pending_det = None
pending_hits = 0
miss_frames = 0
center_filter = KalmanCenterFilter(
    KALMAN_PROCESS_NOISE,
    KALMAN_MEASUREMENT_NOISE,
    KALMAN_INITIAL_COVARIANCE,
)
corner_drop_frames = 0
last_center_x = -1
last_center_y = -1
center_hold_frames = 0
frame_count = 0
last_fps_time = time.ticks_ms() 
current_fps=0
while not app.need_exit():
    frame_count += 1
    current_time = time.ticks_ms()
    if current_time - last_fps_time >= 1000:  # 每秒更新一次
        current_fps = frame_count
        frame_count = 0
        last_fps_time = current_time
        print(f"[FPS] {current_fps} fps")  # 打印帧率
    img = cam.read()
    dets = detect_yolov5_outputs(detector, img, INPUT_W, INPUT_H)
    show_det = None
    center_x = -1
    center_y = -1
    raw_center_x = -1
    raw_center_y = -1
    kalman_center_x = -1
    kalman_center_y = -1
    quad_center_x = -1
    quad_center_y = -1
    contour_area = -1.0
    contour_perimeter = -1.0
    center_valid = False
    center_held = False
    center_source = "none"
    center_done = False
    binary_preview = None

    tracked_candidates = filter_candidates(dets, INPUT_W, INPUT_H, TRACK_CONF_TH)
    new_candidates = filter_candidates(dets, INPUT_W, INPUT_H, NEW_CONF_TH)
    model_target_found = len(tracked_candidates) > 0

    matched_det = None
    if stable_det is not None:
        for det in tracked_candidates:
            if same_target(det, stable_det, INPUT_W, INPUT_H):
                matched_det = det
                break

    if matched_det is not None:
        stable_det = smooth_det(stable_det, matched_det)
        pending_det = None
        pending_hits = 0
        miss_frames = 0
        show_det = stable_det
    else:
        best_new = new_candidates[0] if len(new_candidates) > 0 else None
        if best_new is not None:
            if pending_det is not None and same_target(best_new, pending_det, INPUT_W, INPUT_H):
                pending_det = smooth_det(pending_det, best_new)
                pending_hits += 1
            else:
                pending_det = dict(best_new)
                pending_hits = 1
        else:
            pending_det = None
            pending_hits = 0

        required_hits = CONFIRM_FRAMES if stable_det is None else SWITCH_CONFIRM_FRAMES

        if pending_det is not None and pending_hits >= required_hits:
            stable_det = dict(pending_det)
            pending_det = None
            pending_hits = 0
            miss_frames = 0
            show_det = stable_det
        elif stable_det is not None:
            miss_frames += 1
            if miss_frames <= KEEP_FRAMES:
                show_det = stable_det
            else:
                stable_det = None


    if show_det is not None:
        img_cv = image.image2cv(img, False, False)
        measurement, binary_preview = find_a4_measurement_in_box(img_cv, show_det, INPUT_W, INPUT_H)
        corners = measurement["corners"] if measurement is not None else None
        cls_id = show_det["class_id"]
        score = show_det["score"]
        x1 = show_det["x1"]
        y1 = show_det["y1"]
        x2 = show_det["x2"]
        y2 = show_det["y2"]

        if measurement is not None:
            contour_area = measurement["area"]
            contour_perimeter = measurement["perimeter"]
            raw_center_x = measurement["center_x"]
            raw_center_y = measurement["center_y"]
            center_source = measurement["source"]
            if corners is not None:
                quad_center_x, quad_center_y = diagonal_intersection(corners)
                if (
                    QUAD_BLEND_WEIGHT > 0.0
                    and center_distance_px(quad_center_x, quad_center_y, raw_center_x, raw_center_y) <= QUAD_CENTER_MAX_DELTA_PX
                ):
                    raw_center_x = int(round((1.0 - QUAD_BLEND_WEIGHT) * raw_center_x + QUAD_BLEND_WEIGHT * quad_center_x))
                    raw_center_y = int(round((1.0 - QUAD_BLEND_WEIGHT) * raw_center_y + QUAD_BLEND_WEIGHT * quad_center_y))
                    center_source = "blend"
        else:
            center_filter.reset()
            if center_hold_frames < KEEP_FRAMES and last_center_x >= 0 and last_center_y >= 0:
                center_x, center_y = last_center_x, last_center_y
                kalman_center_x, kalman_center_y = center_x, center_y
                center_hold_frames += 1
                center_valid = True
                center_held = True
                center_source = "hold"
                center_done = True
            else:
                raw_center_x = (x1 + x2) // 2
                raw_center_y = (y1 + y2) // 2
                center_source = "yolo"

        if not center_done:
            candidate_kalman_x, candidate_kalman_y = center_filter.update(raw_center_x, raw_center_y)
            if (
                center_hold_frames < KEEP_FRAMES
                and center_jump_too_large(candidate_kalman_x, candidate_kalman_y, last_center_x, last_center_y, INPUT_W, INPUT_H)
            ):
                corner_drop_frames += 1
                print("corner_drop_frames:", corner_drop_frames)
                center_x, center_y = last_center_x, last_center_y
                kalman_center_x, kalman_center_y = center_x, center_y
                center_hold_frames += 1
                center_valid = center_x >= 0 and center_y >= 0
                center_held = center_valid
                center_source = "hold" if center_valid else center_source
                center_filter.reset()
            else:
                kalman_center_x, kalman_center_y = candidate_kalman_x, candidate_kalman_y
                center_x, center_y = kalman_center_x, kalman_center_y
                last_center_x, last_center_y = center_x, center_y
                center_hold_frames = 0
                center_valid = center_x >= 0 and center_y >= 0

        box_color = image.COLOR_RED if measurement is not None else image.COLOR_BLACK
        box_thickness = 2 if measurement is not None else DROP_FRAME_BOX_THICKNESS
        img.draw_rect(x1, y1, x2 - x1, y2 - y1, color=box_color, thickness=box_thickness)
        label = LABELS[cls_id] if cls_id < len(LABELS) else str(cls_id)
        msg = f"{label}: {score:.2f}"
        txt_y = y1 if y1 > 12 else y1 + 12
        img.draw_string(x1, txt_y, msg, color=image.COLOR_RED, scale=LABEL_SCALE)
        if center_valid:
            draw_raw_x = center_x if center_held or raw_center_x < 0 else raw_center_x
            draw_raw_y = center_y if center_held or raw_center_y < 0 else raw_center_y
            img.draw_rect(
                draw_raw_x - DRAW_CENTER_HALF_SIZE,
                draw_raw_y - DRAW_CENTER_HALF_SIZE,
                DRAW_CENTER_HALF_SIZE * 2 + 1,
                DRAW_CENTER_HALF_SIZE * 2 + 1,
                color=image.COLOR_GREEN,
                thickness=DRAW_CENTER_LINE_THICKNESS,
            )
            img.draw_circle(
                kalman_center_x,
                kalman_center_y,
                DRAW_KALMAN_CENTER_RADIUS,
                color=image.COLOR_BLUE,
                thickness=-1,
            )
            coord_y = center_y - 14 if center_y > 18 else center_y + 6
            img.draw_string(center_x + 6, coord_y, f"({center_x},{center_y})", color=image.COLOR_GREEN, scale=LABEL_SCALE)
        if corners is not None:
            for i in range(4):
                p1 = corners[i]
                p2 = corners[(i + 1) % 4]
                img.draw_line(
                    int(p1[0]),
                    int(p1[1]),
                    int(p2[0]),
                    int(p2[1]),
                    color=image.COLOR_GREEN,
                    thickness=DRAW_CORNER_LINE_THICKNESS,
                )
            for p in corners:
                img.draw_circle(
                    int(p[0]),
                    int(p[1]),
                    DRAW_CORNER_RADIUS,
                    color=image.COLOR_GREEN,
                    thickness=-1,
                )

    if show_det is None:
        center_filter.reset()
        if center_hold_frames < KEEP_FRAMES and last_center_x >= 0 and last_center_y >= 0:
            center_x, center_y = last_center_x, last_center_y
            center_hold_frames += 1
            center_valid = True
            center_held = True
            center_source = "hold"

    now_ms = time.ticks_ms()
    dt = time.ticks_diff(now_ms, last_ms)
    last_ms = now_ms
    if dt > 0:
        curr_fps = 1000.0 / dt
        fps = curr_fps if fps <= 0 else fps * 0.8 + curr_fps * 0.2
    shown = 1 if show_det is not None else 0
    if center_valid:
        center_msg = f"{center_source}: ({center_x},{center_y})"
    else:
        center_msg = "center: (-,-)"
    img.draw_rect(INFO_X, INFO_Y, INFO_W, INFO_H, color=image.COLOR_BLACK, thickness=-1)
    img.draw_string(INFO_X + 4, INFO_Y + 2, f"FPS: {fps:.1f} objs: {shown}", color=image.COLOR_WHITE, scale=INFO_SCALE)
    img.draw_string(INFO_X + 4, INFO_Y + 24, center_msg, color=image.COLOR_GREEN, scale=INFO_SCALE)
    draw_binary_preview(img, binary_preview, INPUT_H)
    flag=1
    send_center_x = kalman_center_x
    send_center_y = kalman_center_y
    if not model_target_found or show_det is None or measurement is None:
        send_center_x = MODEL_MISS_SEND_X
        send_center_y = MODEL_MISS_SEND_Y
    TEST_PACKET = bytes([0xb3, 0xb3, (send_center_x >> 8) & 0xFF, send_center_x & 0xFF, (send_center_y >> 8) & 0xFF, send_center_y & 0xFF, flag & 0xFF])
    serial0.write_str(TEST_PACKET)
    print(send_center_x, send_center_y, quad_center_x, quad_center_y, contour_area, contour_perimeter)
    disp.show(img)
