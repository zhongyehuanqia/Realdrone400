#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""小车数传：收 19 字节状态帧，回 11 字节提示帧。没有串口时只转发 ROS 话题。"""
from __future__ import annotations

import json
import os
import sys

import rospy
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from contest_math import PHASE_ID, Parser, pack_hint

PARITY = {'N': 'N', 'E': 'E', 'O': 'O'}


class CarLink(object):
    def __init__(self):
        env_port = os.environ.get('UAV_CAR_PORT', '').strip()
        self.port = env_port or str(rospy.get_param('~car_port', '') or '')
        self.baud = int(rospy.get_param('~car_baud', 115200))
        self.parity = str(rospy.get_param('~car_parity', 'N')).upper()[:1]
        self.pub = rospy.Publisher('/car/telemetry', String, queue_size=5)
        self.parser = Parser()
        self.ser = None
        self.raw_bytes = 0
        self.last_report = None
        rospy.Subscriber('/mission/hint', String, self.hint_cb, queue_size=1)
        if self.port:
            self.open_serial()
        else:
            rospy.logwarn('car_link: 未配置串口（car_port 为空）。整车位置不会到达 /car/telemetry；'
                          '地面试验可用 rostopic pub /mission/start std_msgs/Empty "{}"。')
        self.timer = rospy.Timer(rospy.Duration(0.02), self.poll)

    def open_serial(self):
        try:
            import serial
        except ImportError:
            rospy.logerr('car_link: 没有 pyserial，执行 pip3 install pyserial')
            return
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0,
                                     parity=PARITY.get(self.parity, 'N'))
            rospy.loginfo('car_link: %s @ %d %s', self.port, self.baud,
                          PARITY.get(self.parity, 'N'))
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
            self.report([])
            return
        self.raw_bytes += len(data)
        got = self.parser.feed(data)
        self.report(got)
        for msg in got:
            self.pub.publish(String(data=json.dumps(msg)))

    def report(self, got):
        """区分“一个字节都没有”和“有字节但凑不成帧”，两者指向完全不同的硬件层。"""
        now = rospy.Time.now()
        if self.last_report is not None and (now - self.last_report).to_sec() < 5.0:
            return
        self.last_report = now
        if self.raw_bytes == 0:
            rospy.logwarn('car_link: %s 上 5 秒内 0 字节。查模块是否真在发、TX/RX 是否交叉、'
                          '该口是否被别的进程占用。', self.port)
        elif not got and self.parser.frames == 0:
            rospy.logwarn('car_link: 已收 %d 字节但 0 个完整帧（CRC 失败 %d 次）。'
                          '优先怀疑波特率/校验/电平，而不是接线。',
                          self.raw_bytes, self.parser.rejected)
        else:
            rospy.loginfo('car_link: 累计 %d 字节，%d 帧，CRC 失败 %d 次。',
                          self.raw_bytes, self.parser.frames, self.parser.rejected)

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
