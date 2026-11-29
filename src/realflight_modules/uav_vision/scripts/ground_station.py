#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""场地地面站：画出飞机和小车，并用中文显示起飞、伴飞、抛投、降落。"""
from __future__ import annotations

import json
import os
import sys

import cv2
import numpy as np
import rospy
from sensor_msgs.msg import Image
from std_msgs.msg import String

try:
    from cv_bridge import CvBridge
except ImportError:
    CvBridge = None

try:
    from PIL import Image, ImageDraw, ImageFont
except ImportError:
    Image = None

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from contest_math import Field

FONT_PATH = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'


class FieldStation(object):
    def __init__(self):
        self.bridge = CvBridge() if CvBridge else None
        self.status = None
        self.frame = None
        self.font = None
        if Image is not None and os.path.isfile(FONT_PATH):
            self.font = ImageFont.truetype(FONT_PATH, 28)
            self.small = ImageFont.truetype(FONT_PATH, 18)
        else:
            self.small = None
        rospy.Subscriber('/mission/status', String, self.status_cb, queue_size=1)
        rospy.Subscriber('/vision/overlay/image_raw', Image, self.image_cb, queue_size=1)
        rospy.Timer(rospy.Duration(0.05), self.draw)

    def status_cb(self, msg):
        try:
            self.status = json.loads(msg.data)
        except ValueError:
            return

    def image_cb(self, msg):
        if self.bridge is None:
            return
        try:
            self.frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception:
            return

    def canvas(self):
        data = self.status or {}
        field = Field(
            width_m=data.get('field_w', 4.0),
            height_m=data.get('field_h', 5.0),
            radius_m=data.get('radius_m', 0.75),
            straight_m=data.get('straight_m', 1.50),
            left_m=data.get('left_m', 1.50),
            bottom_m=data.get('bottom_m', 1.25),
            h_x=data.get('h_x', 0.75),
            h_y=data.get('h_y', 0.75),
        )
        scale = 90.0
        margin = 36
        width = int(field.width_m * scale) + margin * 2
        height = int(field.height_m * scale) + margin * 2 + 64
        image = np.full((height, width, 3), 245, np.uint8)

        def xy(x, y):
            return (int(margin + x * scale), int(margin + (field.height_m - y) * scale))

        cv2.rectangle(image, xy(0, field.height_m), xy(field.width_m, 0), (180, 180, 180), 1)
        pts = np.array([xy(x, y) for x, y in field.polyline()], np.int32)
        cv2.polylines(image, [pts], False, (40, 40, 40), 2)
        for s, name in ((0.0, 'A'), (field.s_b, 'B'), (field.s_d, 'D')):
            point = xy(*field.pose(s)[:2])
            cv2.circle(image, point, 5, (0, 0, 0), -1)
            cv2.putText(image, name, (point[0] + 6, point[1] - 6),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1)
        h_point = xy(field.h_x, field.h_y)
        cv2.circle(image, h_point, 6, (0, 140, 0), 2)
        cv2.putText(image, 'H', (h_point[0] + 8, h_point[1]),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 120, 0), 1)
        if data:
            cv2.circle(image, xy(data.get('x', field.h_x), data.get('y', field.h_y)), 7, (200, 40, 40), -1)
            if data.get('started'):
                cv2.circle(image, xy(data.get('car_x', 0), data.get('car_y', 0)), 7, (0, 80, 220), -1)
        return image, data

    def put_text(self, image, data):
        phase = data.get('phase', '等待')
        detail = data.get('detail', '')
        line = '%s  第%s题  t=%.1fs  %s' % (
            phase, data.get('mission', '-'), float(data.get('t', 0.0)), detail)
        if data.get('fail'):
            line = data['fail']
        if self.font is None:
            cv2.putText(image, line, (16, image.shape[0] - 24),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (20, 20, 20), 1)
            return image
        rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        sheet = Image.fromarray(rgb)
        draw = ImageDraw.Draw(sheet)
        draw.text((16, image.shape[0] - 48), line, font=self.font, fill=(20, 20, 20))
        return cv2.cvtColor(np.array(sheet), cv2.COLOR_RGB2BGR)

    def draw(self, _event):
        field, data = self.canvas()
        field = self.put_text(field, data)
        if self.frame is not None:
            thumb = cv2.resize(self.frame, (240, 180))
            h, w = thumb.shape[:2]
            field[8:8 + h, field.shape[1] - w - 8:field.shape[1] - 8] = thumb
        try:
            cv2.imshow('land-air ground station', field)
            cv2.waitKey(1)
        except Exception as err:
            rospy.logwarn_throttle(5.0, 'ground station: %s', err)


if __name__ == '__main__':
    rospy.init_node('uav_vision_ground_station')
    FieldStation()
    rospy.spin()
    cv2.destroyAllWindows()
