# -*- coding: utf-8 -*-
"""场地几何、小车帧、像素换算、下车台检测。不依赖 ROS。"""
from __future__ import annotations

import math
import struct

import cv2
import numpy as np


def wrap_angle(rad):
    return (rad + math.pi) % (2.0 * math.pi) - math.pi


def fall_time(height_m, g=9.81):
    if height_m <= 0.0:
        return 0.0
    return math.sqrt(2.0 * height_m / g)


def approach(src, dst, v_ff=(0.0, 0.0), kp=1.0, vmax=0.9):
    vx = kp * (dst[0] - src[0]) + v_ff[0]
    vy = kp * (dst[1] - src[1]) + v_ff[1]
    speed = math.hypot(vx, vy)
    if speed > vmax > 0.0:
        scale = vmax / speed
        vx *= scale
        vy *= scale
    return vx, vy


def yaw_rate_towards(yaw, target, kp=1.8, limit=1.2):
    rate = kp * wrap_angle(target - yaw)
    return max(-limit, min(limit, rate))


class Field(object):
    """场地左下角为原点，x 向东，y 向北。小车从 A 沿轨迹前进。

    尺寸和 s→坐标与小车组约定一致：直线 1.50 m，半圆半径 0.75 m。
    """

    def __init__(self, width_m=4.0, height_m=5.0, radius_m=0.75, straight_m=1.50,
                 left_m=1.50, bottom_m=1.25, h_x=0.75, h_y=0.75):
        self.width_m = float(width_m)
        self.height_m = float(height_m)
        self.radius_m = float(radius_m)
        self.straight_m = float(straight_m)
        self.left_m = float(left_m)
        self.bottom_m = float(bottom_m)
        self.h_x = float(h_x)
        self.h_y = float(h_y)

    @property
    def s_b(self):
        return self.straight_m

    @property
    def s_c(self):
        return self.straight_m + math.pi * self.radius_m

    @property
    def s_d(self):
        return self.s_c + self.straight_m

    @property
    def perimeter(self):
        return self.s_d + math.pi * self.radius_m

    def reached_b(self, s):
        return s >= self.s_b - 1e-9

    def reached_d(self, s):
        return s >= self.s_d - 1e-9

    def pose(self, s):
        """返回 (x, y, heading, segment)。超出一圈停在终点 A。"""
        s = max(0.0, min(float(s), self.perimeter))
        radius = self.radius_m
        straight = self.straight_m
        x0 = self.left_m
        y0 = self.bottom_m
        if s <= straight:
            return (x0, y0 + s, math.pi / 2, 'AB')
        arc = math.pi * radius
        if s <= straight + arc:
            theta = math.pi * (1.0 - (s - straight) / arc)
            cx, cy = x0 + radius, y0 + straight
            x = cx + radius * math.cos(theta)
            y = cy + radius * math.sin(theta)
            heading = math.atan2(-math.cos(theta), math.sin(theta))
            return (x, y, heading, 'BC')
        if s <= 2 * straight + arc:
            travelled = s - (straight + arc)
            return (x0 + 2 * radius, y0 + straight - travelled, -math.pi / 2, 'CD')
        theta = -math.pi * (s - (2 * straight + arc)) / arc
        cx, cy = x0 + radius, y0
        x = cx + radius * math.cos(theta)
        y = cy + radius * math.sin(theta)
        heading = math.atan2(-math.cos(theta), math.sin(theta))
        return (x, y, heading, 'DA')

    def polyline(self, n=80):
        pts = []
        for i in range(n + 1):
            x, y, _heading, _seg = self.pose(self.perimeter * i / n)
            pts.append((x, y))
        return pts


def field_to_odom(field_x, field_y, home_x, home_y, h_x, h_y, align):
    dx = field_x - h_x
    dy = field_y - h_y
    c, s = math.cos(align), math.sin(align)
    return home_x + c * dx - s * dy, home_y + s * dx + c * dy


def odom_to_field(odom_x, odom_y, home_x, home_y, h_x, h_y, align):
    dx = odom_x - home_x
    dy = odom_y - home_y
    c, s = math.cos(align), math.sin(align)
    return h_x + c * dx + s * dy, h_y - s * dx + c * dy


def rotate_xy(x, y, align):
    c, s = math.cos(align), math.sin(align)
    return c * x - s * y, s * x + c * y


class Camera(object):
    def __init__(self, width=640, height=480, fx=320.0, fy=320.0, cx=320.0, cy=240.0):
        self.width = int(width)
        self.height = int(height)
        self.fx = float(fx)
        self.fy = float(fy)
        self.cx = float(cx)
        self.cy = float(cy)

    @staticmethod
    def from_fov(width, height, fov_deg):
        fx = (width / 2.0) / math.tan(math.radians(fov_deg) / 2.0)
        return Camera(width, height, fx, fx, width / 2.0, height / 2.0)


def pixels_to_body(u, v, cam, range_m):
    """画面上方是机头。返回机体前向米、右向米。"""
    forward = -(v - cam.cy) / cam.fy * range_m
    right = (u - cam.cx) / cam.fx * range_m
    return forward, right


def body_to_field(forward, right, yaw):
    """航向 0 朝东。右向在朝东时朝南。"""
    east = forward * math.cos(yaw) + right * math.sin(yaw)
    north = forward * math.sin(yaw) - right * math.cos(yaw)
    return east, north


SYNC = b'\xAA\x55'
MSG_CAR = 0x01
MSG_HINT = 0x02
SEG_ID = {'AB': 1, 'BC': 2, 'CD': 3, 'DA': 4}
ID_SEG = {value: key for key, value in SEG_ID.items()}
FLAG_RUNNING = 0x01
FLAG_COMPANION = 0x01
FLAG_DROPPED = 0x02
FLAG_ON_CAR = 0x04
PHASE_ID = {
    '等待': 0,
    '起飞': 1,
    '悬停': 2,
    '会合': 3,
    '伴飞': 4,
    '抛投': 5,
    '寻车': 6,
    '降落': 7,
    '停留': 8,
    '返航': 9,
    '完成': 10,
    '失败': 11,
}


def crc16_modbus(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


def frame(msg_id, payload):
    body = bytes((msg_id & 0xFF, len(payload) & 0xFF)) + payload
    crc = crc16_modbus(body)
    return SYNC + body + struct.pack('<H', crc)


def pack_hint(phase_id, flags, v_mm_s):
    payload = struct.pack('<BBBh', int(phase_id) & 0xFF, int(flags) & 0xFF, 0, int(v_mm_s))
    return frame(MSG_HINT, payload)


class Parser(object):
    def __init__(self):
        self.buf = bytearray()
        self.frames = 0
        self.rejected = 0

    def feed(self, data):
        self.buf.extend(data)
        out = []
        while True:
            start = self.buf.find(SYNC)
            if start < 0:
                if len(self.buf) > 1:
                    del self.buf[:-1]
                break
            if start > 0:
                del self.buf[:start]
            if len(self.buf) < 4:
                break
            length = self.buf[3]
            total = 4 + length + 2
            if length > 64:
                del self.buf[:2]
                continue
            if len(self.buf) < total:
                break
            body = bytes(self.buf[2:4 + length])
            got = self.buf[4 + length] | (self.buf[5 + length] << 8)
            msg_id = self.buf[2]
            del self.buf[:total]
            if crc16_modbus(body) != got:
                self.rejected += 1
                continue
            parsed = self._decode(msg_id, body[2:])
            if parsed is not None:
                self.frames += 1
                out.append(parsed)
        return out

    def _decode(self, msg_id, payload):
        if msg_id == MSG_CAR and len(payload) == 13:
            t_ms, mission, seg, speed, heading, s_mm, flags = struct.unpack('<IBBhhHB', payload)
            return {
                'type': 'car',
                't_ms': t_ms,
                'mission': mission,
                'segment': ID_SEG.get(seg, '?'),
                'speed_mm_s': speed,
                'heading_cdeg': heading,
                's_mm': s_mm,
                'flags': flags,
            }
        return None


def _contours(binary):
    found = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if len(found) == 2:
        return found[0]
    return found[1]


def _arm_score(binary, cx, cy, dx, dy, radius):
    height, width = binary.shape
    hits = 0
    count = 0
    for step in np.linspace(0.12 * radius, 0.42 * radius, 12):
        x = int(round(cx + dx * step))
        y = int(round(cy + dy * step))
        if 0 <= x < width and 0 <= y < height:
            count += 1
            if binary[y, x] > 0:
                hits += 1
    if count == 0:
        return 0.0
    return hits / float(count)


def _cross(binary, cx, cy, radius):
    best = None
    for deg in range(0, 90, 3):
        ang = math.radians(deg)
        dx, dy = math.cos(ang), math.sin(ang)
        px, py = -dy, dx
        horizontal = 0.5 * (
            _arm_score(binary, cx, cy, dx, dy, radius) +
            _arm_score(binary, cx, cy, -dx, -dy, radius))
        vertical = 0.5 * (
            _arm_score(binary, cx, cy, px, py, radius) +
            _arm_score(binary, cx, cy, -px, -py, radius))
        diag = ang + math.pi / 4.0
        ddx, ddy = math.cos(diag), math.sin(diag)
        diagonal = 0.5 * (
            _arm_score(binary, cx, cy, ddx, ddy, radius) +
            _arm_score(binary, cx, cy, -ddx, -ddy, radius))
        if horizontal > 0.55 and vertical > 0.55 and diagonal < 0.45:
            score = horizontal + vertical - diagonal
            if best is None or score > best[0]:
                best = (score, deg)
    if best is None:
        return None
    return float(best[1])


def _ring_fraction(binary, cx, cy, radius):
    height, width = binary.shape
    hits = 0
    count = 0
    for deg in range(0, 360, 6):
        ang = math.radians(deg)
        x = int(round(cx + radius * math.cos(ang)))
        y = int(round(cy + radius * math.sin(ang)))
        if 0 <= x < width and 0 <= y < height:
            count += 1
            if binary[y, x] > 0:
                hits += 1
    if count == 0:
        return 0.0
    return hits / float(count)


def binarize(image):
    gray = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    binary = cv2.adaptiveThreshold(
        gray, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C, cv2.THRESH_BINARY_INV, 41, 7)
    return cv2.morphologyEx(binary, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))


def detect_pads(image):
    """外轮廓拟合外圆，并用 30:50 和十字确认。十字和圆环是连在一起的。"""
    binary = binarize(image)
    pads = []
    for contour in _contours(binary):
        if len(contour) < 50:
            continue
        area = float(cv2.contourArea(contour))
        if area < 500.0:
            continue
        peri = float(cv2.arcLength(contour, True))
        circularity = 4.0 * math.pi * area / (peri * peri + 1e-6)
        if circularity < 0.72:
            continue
        try:
            (x, y), (axis_w, axis_h), _ang = cv2.fitEllipse(contour)
        except cv2.error:
            continue
        minor = min(axis_w, axis_h)
        major = max(axis_w, axis_h)
        if minor < 16.0 or major / max(minor, 1e-6) > 1.5:
            continue
        radius = (axis_w + axis_h) / 4.0
        outer = _ring_fraction(binary, x, y, radius * 0.92)
        inner = _ring_fraction(binary, x, y, radius * 30.0 / 50.0)
        if outer < 0.35 or inner < 0.25:
            continue
        yaw = _cross(binary, x, y, radius)
        kind = 'car' if yaw is not None else 'ring'
        score = circularity + outer + inner + (0.5 if yaw is not None else 0.0)
        pads.append({
            'kind': kind,
            'u': float(x),
            'v': float(y),
            'r_px': float(radius),
            'yaw_deg': None if yaw is None else float(yaw),
            'score': float(score),
        })
    pads.sort(key=lambda pad: pad['score'], reverse=True)
    return pads


def draw_sample(center=(320, 240), scale=1.0, rot_deg=0.0):
    height, width = 480, 640
    image = np.full((height, width, 3), 210, np.uint8)
    radius_out = max(8, int(53 * scale))
    radius_in = max(5, int(32 * scale))
    arm = max(6, int(40 * scale))
    thick = max(2, int(round(4 * scale)))
    cv2.circle(image, center, radius_out, (0, 0, 0), thick)
    cv2.circle(image, center, radius_in, (0, 0, 0), thick)
    ang = math.radians(rot_deg)
    for offset in (0.0, math.pi / 2.0):
        a = ang + offset
        p1 = (int(center[0] + arm * math.cos(a)), int(center[1] + arm * math.sin(a)))
        p2 = (int(center[0] - arm * math.cos(a)), int(center[1] - arm * math.sin(a)))
        cv2.line(image, p1, p2, (0, 0, 0), thick)
    cv2.line(image, (10, 450), (630, 462), (0, 0, 0), 3)
    return image
