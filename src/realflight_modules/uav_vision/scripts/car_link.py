#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""小车数传：收 19 字节状态，回 5 字节提示。没有串口时只转发 ROS 话题。"""
from __future__ import annotations

import json
import os
import sys

import rospy
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from contest_math import PHASE_ID, Parser, pack_hint


class CarLink(object):
    def __init__(self):
        env_port = os.environ.get('UAV_CAR_PORT', '').strip()
        self.port = env_port or str(rospy.get_param('~car_port', '') or '')
        self.baud = int(rospy.get_param('~car_baud', 57600))
        self.pub = rospy.Publisher('/car/telemetry', String, queue_size=5)
        self.parser = Parser()
        self.ser = None
        rospy.Subscriber('/mission/hint', String, self.hint_cb, queue_size=1)
        if self.port:
            self.open_serial()
        else:
            rospy.logwarn('car_link: 未配置串口。用 rostopic pub /mission/start 做地面试验。')
        self.timer = rospy.Timer(rospy.Duration(0.02), self.poll)

    def open_serial(self):
        try:
            import serial
        except ImportError:
            rospy.logerr('car_link: 没有 pyserial，执行 pip3 install pyserial')
            return
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0)
            rospy.loginfo('car_link: %s @ %d', self.port, self.baud)
        except Exception as err:
            self.ser = None
            rospy.logwarn_throttle(2.0, 'car_link: 打不开 %s (%s)', self.port, err)

    def poll(self, _event):
        if not self.port:
            return
        if self.ser is None:
            self.open_serial()
            return
        try:
            data = self.ser.read(256)
        except Exception as err:
            rospy.logwarn('car_link: 读失败 %s', err)
            self.ser = None
            return
        if not data:
            return
        for msg in self.parser.feed(data):
            self.pub.publish(String(data=json.dumps(msg)))

    def hint_cb(self, msg):
        if self.ser is None:
            return
        parts = msg.data.split()
        if len(parts) != 3:
            return
        try:
            phase_id, flags, speed = [int(float(item)) for item in parts]
        except ValueError:
            phase_id = PHASE_ID.get(parts[0], 0)
            flags = int(parts[1])
            speed = int(float(parts[2]))
        try:
            self.ser.write(pack_hint(phase_id, flags, speed))
        except Exception as err:
            rospy.logwarn('car_link: 写失败 %s', err)
            self.ser = None


if __name__ == '__main__':
    rospy.init_node('car_link')
    CarLink()
    rospy.spin()
