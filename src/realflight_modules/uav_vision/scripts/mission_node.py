#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把两道赛题接到这架飞机的 /Odom_high_freq 和 /position_cmd。

起飞和最后在 H 点上锁仍交给 px4ctrl。车台降落、停留和离台爬升只发位置指令，
避免 px4ctrl 的 AUTO_LAND 在车上上锁。不要和 ego-planner 同时开。
"""
from __future__ import annotations

import json
import math
import os
import sys

import rospy
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand, TakeoffLand
from std_msgs.msg import Bool, Empty, String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from contest_fsm import MissionRunner, Obs, Phase, VehicleCfg
from contest_math import (
    FLAG_COMPANION, FLAG_DROPPED, FLAG_ON_CAR, PHASE_ID, Camera,
    body_to_field, odom_to_field, pixels_to_body, rotate_xy, wrap_angle, Field,
)


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.x * q.y + q.w * q.z),
                      q.w * q.w + q.x * q.x - q.y * q.y - q.z * q.z)


VISION_STATE = {
    Phase.WAIT: 'IDLE',
    Phase.CLIMB: 'IDLE',
    Phase.HOVER: 'IDLE',
    Phase.INTERCEPT: 'SEARCH',
    Phase.SEEK: 'SEARCH',
    Phase.COMPANION: 'FOLLOW',
    Phase.DROP: 'DROP',
    Phase.DESCEND: 'FOLLOW',
    Phase.DWELL: 'FOLLOW',
    Phase.TAKEOFF: 'FOLLOW',
    Phase.RETURN: 'FOLLOW',
    Phase.LAND: 'LAND',
    Phase.DONE: 'LAND',
    Phase.FAIL: 'IDLE',
}

SILENT = (Phase.WAIT, Phase.CLIMB, Phase.HOVER)


class MissionNode(object):
    def __init__(self):
        self.mission_id = int(rospy.get_param('~mission', 1))
        self.field = Field(
            width_m=rospy.get_param('~field/width_m', 4.0),
            height_m=rospy.get_param('~field/height_m', 5.0),
            radius_m=rospy.get_param('~field/radius_m', 0.75),
            straight_m=rospy.get_param('~field/straight_m', 1.50),
            left_m=rospy.get_param('~field/left_m', 1.50),
            bottom_m=rospy.get_param('~field/bottom_m', 1.25),
            h_x=rospy.get_param('~field/h_x', 0.75),
            h_y=rospy.get_param('~field/h_y', 0.75),
        )
        self.vehicle = VehicleCfg(
            cruise_alt_m=rospy.get_param('~cruise_alt_m', 1.50),
            alt_tol_m=rospy.get_param('~alt_tol_m', 0.10),
            platform_h_m=rospy.get_param('~platform_h_m', 0.20),
            hover_hold_s=rospy.get_param('~hover_hold_s', 3.0),
            dwell_s=rospy.get_param('~dwell_s', 5.0),
            lap_limit_s=rospy.get_param('~lap_limit_s', 90.0),
            climb_vz=rospy.get_param('~climb_vz', 0.65),
            descend_vz=rospy.get_param('~descend_vz', 0.28),
        )
        self.runner = MissionRunner(self.field, self.mission_id, self.vehicle)
        fov = float(rospy.get_param('~camera/fov_deg', 90.0))
        width = int(rospy.get_param('~camera/width', 640))
        height = int(rospy.get_param('~camera/height', 480))
        fx = float(rospy.get_param('~camera/fx', 0.0))
        fy = float(rospy.get_param('~camera/fy', 0.0))
        if fx > 1.0 and fy > 1.0:
            cx = float(rospy.get_param('~camera/cx', width / 2.0))
            cy = float(rospy.get_param('~camera/cy', height / 2.0))
            self.camera = Camera(width, height, fx, fy, cx, cy)
        else:
            self.camera = Camera.from_fov(width, height, fov)
        self.align = math.radians(float(rospy.get_param('~field_east_yaw_deg', 0.0)))
        self.lookahead = float(rospy.get_param('~lookahead_s', 0.30))
        self.max_leash = float(rospy.get_param('~max_leash', 0.55))
        self.speed_scale = float(rospy.get_param('~speed_scale', 1.0))
        self.cmd_stop = float(rospy.get_param('~cmd_stop_sec', 0.7))
        self.vision_timeout = float(rospy.get_param('~vision_timeout', 0.30))
        self.car_timeout = float(rospy.get_param('~car_timeout', 0.50))
        self.v_ab = float(rospy.get_param('~v_ab', 0.113))
        self.v_track = float(rospy.get_param('~v_track', 0.18))
        self.v_after = float(rospy.get_param('~v_after', 0.36))

        self.odom = None
        self.home = None
        self.home_stable = None
        self.started = False
        self.t0 = None
        self.takeoff_sent = False
        self.final_land = False
        self.final_land_time = None
        self.land_sent = False
        self.car = None
        self.car_stamp = None
        self.vision = None
        self.vision_stamp = None
        self.last_phase = None
        self.pad_xy = None
        self.pad_stamp = None

        self.cmd_pub = rospy.Publisher(
            rospy.get_param('~cmd_topic', '/position_cmd'), PositionCommand, queue_size=1)
        self.land_pub = rospy.Publisher(
            rospy.get_param('~takeoff_land_topic', '/px4ctrl/takeoff_land'),
            TakeoffLand, queue_size=1)
        self.state_pub = rospy.Publisher(
            rospy.get_param('~mission_topic', '/mission/state'), String, queue_size=1)
        self.status_pub = rospy.Publisher('/mission/status', String, queue_size=1)
        self.hint_pub = rospy.Publisher('/mission/hint', String, queue_size=1)
        self.drop_pub = rospy.Publisher('/mission/drop', Bool, queue_size=1)

        rospy.Subscriber(rospy.get_param('~odom_topic', '/Odom_high_freq'),
                         Odometry, self.odom_cb, queue_size=1)
        rospy.Subscriber('/vision/target_info', String, self.vision_cb, queue_size=1)
        rospy.Subscriber('/car/telemetry', String, self.car_cb, queue_size=1)
        rospy.Subscriber('/mission/start', Empty, self.start_cb, queue_size=1)
        rospy.Subscriber('/vision/target_error', PointStamped, lambda _m: None, queue_size=1)

        rate = float(rospy.get_param('~publish_rate', 20.0))
        self.timer = rospy.Timer(rospy.Duration(1.0 / rate), self.tick)
        rospy.loginfo('mission_node: 第 %d 题，巡航 %.2f m。飞机停在 H、定位稳定后再等发车。',
                      self.mission_id, self.vehicle.cruise_alt_m)

    def odom_cb(self, msg):
        self.odom = msg

    def start_cb(self, _msg):
        if not self.started:
            rospy.loginfo('mission_node: 收到手动发车')
        self.started = True

    def car_cb(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        self.car = data
        self.car_stamp = rospy.Time.now()
        if int(data.get('flags', 0)) & 0x01:
            if not self.started:
                rospy.loginfo('mission_node: 小车已发车')
            self.started = True
        mission = int(data.get('mission', 0))
        if mission in (1, 2) and self.runner.phase == Phase.WAIT:
            self.mission_id = mission
            self.runner.mission = mission

    def vision_cb(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        self.vision = data
        self.vision_stamp = rospy.Time.now()

    def latch_home(self, now):
        if self.home is not None or self.odom is None:
            return
        p = self.odom.pose.pose.position
        speed = math.hypot(self.odom.twist.twist.linear.x, self.odom.twist.twist.linear.y)
        if self.started and p.z > 0.8:
            self.home = (p.x, p.y, p.z - self.vehicle.cruise_alt_m)
            rospy.logwarn('mission_node: 启动时飞机已离地，把当前水平位置当作 H，地面高度记为 %.2f',
                          self.home[2])
            return
        if p.z > 0.35 or speed > 0.15:
            self.home_stable = None
            return
        if self.home_stable is None:
            self.home_stable = now
            return
        if (now - self.home_stable).to_sec() < 0.4:
            return
        self.home = (p.x, p.y, p.z)
        rospy.loginfo('mission_node: 记下起飞点 odom (%.2f, %.2f, %.2f)，对应场地 H (%.2f, %.2f)',
                      p.x, p.y, p.z, self.field.h_x, self.field.h_y)

    def fresh(self, stamp, timeout, now):
        return stamp is not None and (now - stamp).to_sec() <= timeout

    def observation(self, now):
        p = self.odom.pose.pose.position
        q = self.odom.pose.pose.orientation
        v = self.odom.twist.twist.linear
        yaw_o = yaw_from_quat(q)
        hx, hy, hz = self.home
        fx, fy = odom_to_field(p.x, p.y, hx, hy, self.field.h_x, self.field.h_y, self.align)
        c, s = math.cos(self.align), math.sin(self.align)
        vx_f = c * v.x + s * v.y
        vy_f = -s * v.x + c * v.y
        z = p.z - hz
        yaw = wrap_angle(yaw_o - self.align)
        if not self.started:
            t = 0.0
        else:
            if self.t0 is None:
                self.t0 = now
            t = (now - self.t0).to_sec()

        car_x, car_y = fx, fy
        car_vx = car_vy = 0.0
        car_yaw = yaw
        car_s = 0.0
        segment = 'AB'
        car_age = 10.0
        if self.car is not None and self.car_stamp is not None:
            car_age = (now - self.car_stamp).to_sec()
            car_s = float(self.car.get('s_mm', 0)) / 1000.0
            pose_x, pose_y, model_yaw, segment = self.field.pose(car_s)
            packet_seg = self.car.get('segment')
            if packet_seg in ('AB', 'BC', 'CD', 'DA'):
                segment = packet_seg
            if 'heading_cdeg' in self.car:
                heading = math.radians(float(self.car.get('heading_cdeg', 0)) * 0.01)
            else:
                heading = model_yaw
            speed = float(self.car.get('speed_mm_s', 0)) / 1000.0
            car_yaw = heading
            car_vx = speed * math.cos(heading)
            car_vy = speed * math.sin(heading)
            if car_age < 1.5:
                car_x, car_y = pose_x, pose_y

        see = False
        if self.fresh(self.vision_stamp, self.vision_timeout, now) and self.vision and self.vision.get('valid'):
            center = self.vision.get('center_px') or [None, None]
            if center[0] is not None:
                above = max(0.15, z - self.vehicle.platform_h_m)
                forward, right = pixels_to_body(center[0], center[1], self.camera, above)
                east, north = body_to_field(forward, right, yaw)
                car_x = fx + east
                car_y = fy + north
                see = True
            if car_age > self.car_timeout:
                car_vx = car_vy = 0.0
                car_age = 0.05
                if self.pad_xy is not None and self.pad_stamp is not None:
                    dt = max(1e-3, (now - self.pad_stamp).to_sec())
                    car_vx = max(-0.8, min(0.8, (car_x - self.pad_xy[0]) / dt))
                    car_vy = max(-0.8, min(0.8, (car_y - self.pad_xy[1]) / dt))
                self.pad_xy = (car_x, car_y)
                self.pad_stamp = now

        return Obs(t, fx, fy, z, vx_f, vy_f, v.z, yaw, car_x, car_y, car_vx, car_vy,
                   car_yaw, car_s, segment, self.started, see, car_age)

    def send_takeoff(self):
        if self.takeoff_sent or self.odom is None:
            return
        if self.odom.pose.pose.position.z - self.home[2] > 0.45:
            self.takeoff_sent = True
            rospy.loginfo('mission_node: 已经在空中，不再重复起飞')
            return
        cmd = TakeoffLand()
        cmd.takeoff_land_cmd = TakeoffLand.TAKEOFF
        self.land_pub.publish(cmd)
        self.takeoff_sent = True
        rospy.loginfo('mission_node: 发给 px4ctrl 起飞，目标高度 %.2f m', self.vehicle.cruise_alt_m)

    def send_final_land(self, now):
        if self.land_sent:
            return
        if self.final_land_time is None:
            self.final_land = True
            self.final_land_time = now
            rospy.loginfo('mission_node: 停位置指令，%.2f s 后在 H 点降落', self.cmd_stop)
            return
        if (now - self.final_land_time).to_sec() < self.cmd_stop:
            return
        cmd = TakeoffLand()
        cmd.takeoff_land_cmd = TakeoffLand.LAND
        self.land_pub.publish(cmd)
        self.land_sent = True
        rospy.loginfo('mission_node: 发给 px4ctrl 在 H 点降落')

    def publish_motion(self, cmd, obs, now):
        p = self.odom.pose.pose.position
        yaw_o = yaw_from_quat(self.odom.pose.pose.orientation)
        scale = self.speed_scale
        vx, vy = rotate_xy(cmd.vx * scale, cmd.vy * scale, self.align)
        vz = cmd.vz * scale
        cruise_z = self.home[2] + self.vehicle.cruise_alt_m
        deck_z = self.home[2] + self.vehicle.platform_h_m
        phase = self.runner.phase
        if phase == Phase.DWELL:
            z_target = deck_z
            vz = max(-0.25, min(0.25, (deck_z - p.z) * 1.2))
        elif phase == Phase.TAKEOFF:
            z_target = min(cruise_z, p.z + max(vz, 0.2) * self.lookahead)
            vz = max(0.2, min(0.7, self.vehicle.climb_vz))
        elif phase == Phase.DESCEND and vz < -0.05:
            z_target = p.z + vz * self.lookahead
        elif phase == Phase.DESCEND and abs(vz) <= 0.05:
            z_target = p.z
        elif phase == Phase.LAND:
            z_target = max(self.home[2] + 0.02, p.z + vz * self.lookahead)
        else:
            z_target = cruise_z
            vz = max(-0.45, min(0.7, 1.5 * (cruise_z - p.z)))

        tx = p.x + vx * self.lookahead
        ty = p.y + vy * self.lookahead
        dx, dy = tx - p.x, ty - p.y
        dist = math.hypot(dx, dy)
        if dist > self.max_leash and dist > 1e-6:
            scale_l = self.max_leash / dist
            tx = p.x + dx * scale_l
            ty = p.y + dy * scale_l
        out = PositionCommand()
        out.header.stamp = now
        out.header.frame_id = 'world'
        out.trajectory_flag = PositionCommand.TRAJECTORY_STATUS_READY
        out.position.x = tx
        out.position.y = ty
        out.position.z = z_target
        out.velocity.x = vx
        out.velocity.y = vy
        out.velocity.z = vz
        out.yaw = wrap_angle(yaw_o + cmd.yaw_rate * self.lookahead)
        out.yaw_dot = cmd.yaw_rate
        self.cmd_pub.publish(out)

    def publish_hold(self, now):
        p = self.odom.pose.pose.position
        yaw_o = yaw_from_quat(self.odom.pose.pose.orientation)
        out = PositionCommand()
        out.header.stamp = now
        out.header.frame_id = 'world'
        out.trajectory_flag = PositionCommand.TRAJECTORY_STATUS_READY
        out.position.x = p.x
        out.position.y = p.y
        out.position.z = p.z
        out.yaw = yaw_o
        self.cmd_pub.publish(out)

    def hint(self, obs, cmd):
        phase_id = PHASE_ID.get(cmd.phase, 0)
        flags = 0
        if self.runner.phase in (Phase.COMPANION, Phase.DROP):
            flags |= FLAG_COMPANION
        if self.runner._dropped:
            flags |= FLAG_DROPPED
        if self.runner.phase == Phase.DWELL:
            flags |= FLAG_ON_CAR
        if obs.car_segment == 'AB':
            speed = self.v_ab
        elif self.runner._dropped:
            speed = self.v_after
        else:
            speed = self.v_track
        self.hint_pub.publish(String(data='%d %d %d' % (phase_id, flags, int(speed * 1000))))

    def status(self, obs, cmd):
        payload = {
            'phase': cmd.phase,
            'detail': cmd.detail,
            'raw_phase': self.runner.phase,
            'mission': self.mission_id,
            't': round(obs.t, 3),
            'x': obs.x, 'y': obs.y, 'z': obs.z, 'yaw': obs.yaw,
            'car_x': obs.car_x, 'car_y': obs.car_y, 'car_yaw': obs.car_yaw,
            'car_s': obs.car_s, 'see_car': obs.see_car,
            'dropped': self.runner._dropped,
            'fail': self.runner.fail,
            'field_w': self.field.width_m, 'field_h': self.field.height_m,
            'radius_m': self.field.radius_m, 'straight_m': self.field.straight_m,
            'left_m': self.field.left_m, 'bottom_m': self.field.bottom_m,
            'h_x': self.field.h_x, 'h_y': self.field.h_y,
            'started': self.started,
        }
        self.status_pub.publish(String(data=json.dumps(payload)))

    def tick(self, _event):
        now = rospy.Time.now()
        self.latch_home(now)
        if self.odom is None or self.home is None:
            self.state_pub.publish(String(data='IDLE'))
            return
        if self.final_land:
            self.state_pub.publish(String(data='LAND'))
            self.send_final_land(now)
            return

        obs = self.observation(now)
        cmd = self.runner.step(obs)
        if self.runner.phase != self.last_phase:
            rospy.loginfo('mission_node: %s %s', cmd.phase, cmd.detail)
            self.last_phase = self.runner.phase
        self.state_pub.publish(String(data=VISION_STATE.get(self.runner.phase, 'IDLE')))
        self.drop_pub.publish(Bool(data=bool(cmd.drop)))
        self.hint(obs, cmd)
        self.status(obs, cmd)

        if self.runner.phase == Phase.CLIMB:
            self.send_takeoff()
        if self.runner.phase == Phase.FAIL:
            self.publish_hold(now)
            return
        dist_h = math.hypot(obs.x - self.field.h_x, obs.y - self.field.h_y)
        if self.runner.phase in (Phase.LAND, Phase.DONE) and obs.z < 0.35 and dist_h < 0.25:
            self.final_land = True
            self.final_land_time = now
            rospy.loginfo('mission_node: 停位置指令，%.2f s 后在 H 点降落', self.cmd_stop)
            return
        if self.runner.phase in SILENT or self.runner.phase == Phase.DONE:
            return
        self.publish_motion(cmd, obs, now)


if __name__ == '__main__':
    rospy.init_node('mission_node')
    MissionNode()
    rospy.spin()
