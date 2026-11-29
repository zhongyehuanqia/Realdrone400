#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""抛投舵机。pwm_chip < 0 时只打印，避免没接线时误动作。"""
from __future__ import annotations

import os

import rospy
from std_msgs.msg import Bool


class DropServo(object):
    def __init__(self):
        self.chip = int(rospy.get_param('~pwm_chip', -1))
        self.channel = int(rospy.get_param('~pwm_channel', 0))
        self.period = int(rospy.get_param('~period_ns', 20000000))
        self.closed = int(rospy.get_param('~closed_ns', 1100000))
        self.open_ns = int(rospy.get_param('~open_ns', 1900000))
        self.ready = False
        self.high = False
        if self.chip >= 0:
            self.ready = self.setup()
        else:
            rospy.loginfo('drop_servo: 未接 PWM，抛投信号只记录')
        rospy.Subscriber('/mission/drop', Bool, self.cb, queue_size=1)

    def pwm_dir(self):
        return '/sys/class/pwm/pwmchip%d/pwm%d' % (self.chip, self.channel)

    def write(self, path, text):
        with open(path, 'w') as handle:
            handle.write(str(text))

    def setup(self):
        base = '/sys/class/pwm/pwmchip%d' % self.chip
        node = self.pwm_dir()
        try:
            if not os.path.isdir(node):
                self.write(os.path.join(base, 'export'), self.channel)
            self.write(os.path.join(node, 'period'), self.period)
            self.write(os.path.join(node, 'duty_cycle'), self.closed)
            self.write(os.path.join(node, 'enable'), 1)
            rospy.loginfo('drop_servo: pwmchip%d channel %d', self.chip, self.channel)
            return True
        except Exception as err:
            rospy.logerr('drop_servo: PWM 初始化失败 %s', err)
            return False

    def duty(self, ns):
        if not self.ready:
            return
        try:
            self.write(os.path.join(self.pwm_dir(), 'duty_cycle'), int(ns))
        except Exception as err:
            rospy.logerr('drop_servo: 写脉宽失败 %s', err)

    def cb(self, msg):
        high = bool(msg.data)
        if high == self.high:
            return
        self.high = high
        if high:
            rospy.loginfo('drop_servo: 打开抛投')
            self.duty(self.open_ns)
        else:
            rospy.loginfo('drop_servo: 舵机收回')
            self.duty(self.closed)


if __name__ == '__main__':
    rospy.init_node('drop_servo')
    DropServo()
    rospy.spin()
