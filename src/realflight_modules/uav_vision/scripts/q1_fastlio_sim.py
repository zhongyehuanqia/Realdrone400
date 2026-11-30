#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""赛题回放：按当前任务逻辑飞，同时给 FAST-LIO 发仿真雷达和 IMU。

第 1 题抛投，第 2 题在小车上降落停留后再起飞。launch 参数 mission:=2 切换。
"""
from __future__ import annotations

import math
import os
import sys

import numpy as np
import rospy
from geometry_msgs.msg import Point
from livox_ros_driver.msg import CustomMsg, CustomPoint
from nav_msgs.msg import Path
from sensor_msgs.msg import Imu
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import PoseStamped

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import contest_fsm as fsm
import contest_math as geom
import contest_sim as sim

G = 9.81
SCAN_DT = 0.1
IMU_HZ = 200.0
N_AZ = 96
ELEVATIONS = (-0.75, -0.38, 0.02, 0.42)


def wrap(rad):
    return (rad + math.pi) % (2.0 * math.pi) - math.pi


def yaw_rot(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=float)


def attitude(yaw, ax, ay, az):
    """机体 z 轴顺着比力，航向尽量贴着 yaw。返回机体到世界的旋转。"""
    fx, fy, fz = ax, ay, az + G
    norm = math.sqrt(fx * fx + fy * fy + fz * fz)
    zx, zy, zz = fx / norm, fy / norm, fz / norm
    hx, hy = math.cos(yaw), math.sin(yaw)
    dot = hx * zx + hy * zy
    xx, xy, xz = hx - zx * dot, hy - zy * dot, -zz * dot
    xn = math.sqrt(xx * xx + xy * xy + xz * xz)
    if xn < 1e-6:
        xx, xy, xz, xn = 1.0, 0.0, 0.0, 1.0
    xx, xy, xz = xx / xn, xy / xn, xz / xn
    yx = zy * xz - zz * xy
    yy = zz * xx - zx * xz
    yz = zx * xy - zy * xx
    return np.array([[xx, yx, zx], [xy, yy, zy], [xz, yz, zz]], dtype=float)


def quat_from_yaw(yaw):
    return 0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5)


def quat_from_R(rot):
    trace = rot[0, 0] + rot[1, 1] + rot[2, 2]
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * scale
        x = (rot[2, 1] - rot[1, 2]) / scale
        y = (rot[0, 2] - rot[2, 0]) / scale
        z = (rot[1, 0] - rot[0, 1]) / scale
    elif rot[0, 0] > rot[1, 1] and rot[0, 0] > rot[2, 2]:
        scale = math.sqrt(1.0 + rot[0, 0] - rot[1, 1] - rot[2, 2]) * 2.0
        w = (rot[2, 1] - rot[1, 2]) / scale
        x = 0.25 * scale
        y = (rot[0, 1] + rot[1, 0]) / scale
        z = (rot[0, 2] + rot[2, 0]) / scale
    elif rot[1, 1] > rot[2, 2]:
        scale = math.sqrt(1.0 + rot[1, 1] - rot[0, 0] - rot[2, 2]) * 2.0
        w = (rot[0, 2] - rot[2, 0]) / scale
        x = (rot[0, 1] + rot[1, 0]) / scale
        y = 0.25 * scale
        z = (rot[1, 2] + rot[2, 1]) / scale
    else:
        scale = math.sqrt(1.0 + rot[2, 2] - rot[0, 0] - rot[1, 1]) * 2.0
        w = (rot[1, 0] - rot[0, 1]) / scale
        x = (rot[0, 2] + rot[2, 0]) / scale
        y = (rot[1, 2] + rot[2, 1]) / scale
        z = 0.25 * scale
    return x, y, z, w


def build_episode(mission):
    """和 contest_sim 的实机模型一致：怠速 3 秒，再按 PX4_CLIMB 爬升。"""
    field = geom.Field()
    vehicle = fsm.VehicleCfg()
    runner = fsm.MissionRunner(field, mission, vehicle)
    x, y, z = field.h_x, field.h_y, 0.0
    vx = vy = vz = 0.0
    yaw = 0.0
    along = 0.0
    payload = None
    stuck = None
    rows = []
    t = 0.0
    while t <= 95.0:
        speed = 0.0 if along >= field.perimeter - 1e-9 else sim.car_speed(along, field, runner._dropped)
        cx, cy, cyaw, seg = field.pose(min(along, field.perimeter))
        see = sim.visible(z, x, y, yaw, cx, cy)
        obs = fsm.Obs(
            t, x, y, z, vx, vy, vz, yaw,
            cx, cy, speed * math.cos(cyaw), speed * math.sin(cyaw),
            cyaw, along, seg, True, see, 0.0)
        cmd = runner.step(obs)
        if runner.phase in (fsm.Phase.CLIMB, fsm.Phase.HOVER):
            if t < sim.SPIN_S:
                vx = vy = vz = 0.0
            elif z < vehicle.cruise_alt_m - 0.02:
                vx, vy, vz = 0.0, 0.0, sim.PX4_CLIMB
            else:
                z = vehicle.cruise_alt_m
                vx = vy = vz = 0.0
            x += vx * sim.DT
            y += vy * sim.DT
            z += vz * sim.DT
        elif runner.phase == fsm.Phase.DWELL and z <= vehicle.platform_h_m + 0.05:
            vx = sim.lag(vx, cmd.vx, sim.DT)
            vy = sim.lag(vy, cmd.vy, sim.DT)
            vz = 0.0
            x += vx * sim.DT
            y += vy * sim.DT
            z = vehicle.platform_h_m
            yaw = wrap(yaw + cmd.yaw_rate * sim.DT)
        else:
            vx = sim.lag(vx, cmd.vx, sim.DT)
            vy = sim.lag(vy, cmd.vy, sim.DT)
            vz = sim.lag(vz, cmd.vz, sim.DT, tau=0.12, amax=3.0)
            x += vx * sim.DT
            y += vy * sim.DT
            z += vz * sim.DT
            if z < 0.0:
                z = 0.0
                vz = 0.0
            yaw = wrap(yaw + cmd.yaw_rate * sim.DT)

        if cmd.drop and payload is None and stuck is None:
            payload = [x, y, z, vx, vy, 0.0]
        if payload is not None:
            payload[5] -= G * sim.DT
            payload[0] += payload[3] * sim.DT
            payload[1] += payload[4] * sim.DT
            payload[2] += payload[5] * sim.DT
            if payload[2] <= vehicle.platform_h_m:
                c_yaw, s_yaw = math.cos(cyaw), math.sin(cyaw)
                dx, dy = payload[0] - cx, payload[1] - cy
                stuck = (c_yaw * dx + s_yaw * dy, s_yaw * dx - c_yaw * dy, payload[0], payload[1])
                payload = None
        if stuck is not None:
            c_yaw, s_yaw = math.cos(cyaw), math.sin(cyaw)
            ox = cx + c_yaw * stuck[0] + s_yaw * stuck[1]
            oy = cy + s_yaw * stuck[0] - c_yaw * stuck[1]
            oz = vehicle.platform_h_m
        elif payload is not None:
            ox, oy, oz = payload[0], payload[1], payload[2]
        else:
            ox, oy, oz = x, y, z

        rows.append((t, x, y, z, yaw, vx, vy, vz, cx, cy, cyaw, along,
                     runner.phase, runner.fail, ox, oy, oz, payload is not None, stuck is not None))
        along = min(field.perimeter, along + speed * sim.DT)
        if runner.phase in (fsm.Phase.DONE, fsm.Phase.FAIL):
            break
        t += sim.DT
    return field, vehicle, rows


class Scene(object):
    def __init__(self, field):
        width, height = field.width_m, field.height_m
        thick = 0.15
        top = 2.6
        self.boxes = [
            (-1.0, -1.0, 0.0, -1.0 + thick, height + 1.0, top),
            (width + 1.0 - thick, -1.0, 0.0, width + 1.0, height + 1.0, top),
            (-1.0, -1.0, 0.0, width + 1.0, -1.0 + thick, top),
            (-1.0, height + 1.0 - thick, 0.0, width + 1.0, height + 1.0, top),
        ]
        self.pole_refl = 160
        for station in (0.0, field.s_b, field.s_c, field.s_d):
            px, py, _heading, _seg = field.pose(station)
            self.boxes.append((px - 0.06, py - 0.06, 0.0, px + 0.06, py + 0.06, 1.35))
        az = np.linspace(0.0, 2.0 * math.pi, N_AZ, endpoint=False)
        el = np.asarray(ELEVATIONS, dtype=float)
        az_grid, el_grid = np.meshgrid(az, el, indexing='ij')
        az_flat = az_grid.ravel()
        el_flat = el_grid.ravel()
        horiz = np.cos(el_flat)
        self.dirs = np.stack(
            (horiz * np.cos(az_flat), horiz * np.sin(az_flat), np.sin(el_flat)), axis=1)
        self.lines = np.tile(np.arange(len(el), dtype=np.uint8), N_AZ)

    def rays(self, origin, rot, car_center, car_yaw, use_car=True):
        world_dirs = self.dirs @ rot.T
        best = np.full(len(self.dirs), np.inf)
        refl = np.zeros(len(self.dirs), dtype=np.uint8)
        ground = self._plane(origin, world_dirs)
        take = ground < best
        best[take] = ground[take]
        refl[take] = 40
        for box in self.boxes:
            dist = self._aabb(origin, world_dirs, box)
            take = dist < best
            best[take] = dist[take]
            refl[take] = 100
        if use_car:
            dist = self._car(origin, world_dirs, car_center, car_yaw)
            take = dist < best
            best[take] = dist[take]
            refl[take] = 230
        hit = best < 30.0
        if not np.any(hit):
            return np.zeros((0, 3)), np.zeros(0, dtype=np.uint8), np.zeros(0, dtype=np.uint8)
        points = world_dirs[hit] * best[hit, None]
        body = points @ rot
        body += np.random.normal(0.0, 0.004, body.shape)
        return body.astype(np.float32), refl[hit], self.lines[hit]

    @staticmethod
    def _plane(origin, dirs):
        dz = dirs[:, 2]
        dist = np.full(len(dirs), np.inf)
        down = dz < -1e-4
        dist[down] = -origin[2] / dz[down]
        dist[dist < 0.05] = np.inf
        return dist

    @staticmethod
    def _aabb(origin, dirs, box):
        bmin = np.asarray(box[:3], dtype=float)
        bmax = np.asarray(box[3:], dtype=float)
        tmin = np.zeros(len(dirs))
        tmax = np.full(len(dirs), np.inf)
        valid = np.ones(len(dirs), dtype=bool)
        for axis in range(3):
            delta = dirs[:, axis]
            parallel = np.abs(delta) < 1e-8
            outside = parallel & ((origin[axis] < bmin[axis]) | (origin[axis] > bmax[axis]))
            valid &= ~outside
            safe = np.where(parallel, 1.0, delta)
            t1 = (bmin[axis] - origin[axis]) / safe
            t2 = (bmax[axis] - origin[axis]) / safe
            near = np.minimum(t1, t2)
            far = np.maximum(t1, t2)
            near = np.where(parallel, -np.inf, near)
            far = np.where(parallel, np.inf, far)
            tmin = np.maximum(tmin, near)
            tmax = np.minimum(tmax, far)
        hit = valid & (tmax >= np.maximum(tmin, 0.0)) & (tmax > 0.05)
        dist = np.where(tmin > 0.05, tmin, tmax)
        return np.where(hit, dist, np.inf)

    def _car(self, origin, dirs, center, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        delta = origin - np.asarray(center, dtype=float)
        local_origin = np.array([c * delta[0] + s * delta[1], -s * delta[0] + c * delta[1], delta[2]])
        local_dirs = np.column_stack((
            c * dirs[:, 0] + s * dirs[:, 1],
            -s * dirs[:, 0] + c * dirs[:, 1],
            dirs[:, 2],
        ))
        half = 0.16
        return self._aabb(local_origin, local_dirs, (-0.24, -half, -0.10, 0.24, half, 0.10))


def color_msg(marker, red, green, blue, alpha=1.0):
    marker.color.r = red
    marker.color.g = green
    marker.color.b = blue
    marker.color.a = alpha


def stamp_marker(marker, stamp, marker_id, kind):
    marker.header.frame_id = 'camera_init'
    marker.header.stamp = stamp
    marker.ns = 'q1'
    marker.id = marker_id
    marker.type = kind
    marker.action = Marker.ADD
    marker.pose.orientation.w = 1.0


class Player(object):
    def __init__(self, field, vehicle, rows, mission):
        self.field = field
        self.vehicle = vehicle
        self.rows = rows
        self.mission = int(mission)
        self.dt = sim.DT
        self.t_end = rows[-1][0]
        self.hx = field.h_x
        self.hy = field.h_y
        self.scene = Scene(field)
        self.fail = rows[-1][13]
        self.phase_end = rows[-1][12]
        cols = list(zip(*rows))
        self.times = np.asarray(cols[0], dtype=float)
        self.x = np.asarray(cols[1], dtype=float)
        self.y = np.asarray(cols[2], dtype=float)
        self.z = np.asarray(cols[3], dtype=float)
        self.yaw = np.unwrap(np.asarray(cols[4], dtype=float))
        self.vx = np.asarray(cols[5], dtype=float)
        self.vy = np.asarray(cols[6], dtype=float)
        self.vz = np.asarray(cols[7], dtype=float)
        self.pub_cloud = rospy.Publisher('/livox/lidar', CustomMsg, queue_size=5)
        self.pub_imu = rospy.Publisher('/livox/imu', Imu, queue_size=400)
        self.pub_markers = rospy.Publisher('/q1/markers', MarkerArray, queue_size=2)
        self.pub_path = rospy.Publisher('/q1/gt_path', Path, queue_size=2)
        self.path = Path()
        self.path.header.frame_id = 'camera_init'
        self.prev_rot = None
        self.prev_stamp = None
        self.next_scan = SCAN_DT
        self.next_marker = 0.0
        self.wall_start = None

    def sample(self, traj_t):
        traj_t = min(max(traj_t, 0.0), self.t_end)
        index = int(traj_t / self.dt)
        if index >= len(self.rows) - 1:
            index = len(self.rows) - 2
            alpha = 1.0
        else:
            alpha = (traj_t - self.times[index]) / self.dt
        mix = lambda arr: (1.0 - alpha) * arr[index] + alpha * arr[index + 1]
        row = self.rows[index]
        ax = (self.vx[index + 1] - self.vx[index]) / self.dt if index + 1 < len(self.vx) else 0.0
        ay = (self.vy[index + 1] - self.vy[index]) / self.dt if index + 1 < len(self.vy) else 0.0
        az = (self.vz[index + 1] - self.vz[index]) / self.dt if index + 1 < len(self.vz) else 0.0
        wz = wrap(self.yaw[index + 1] - self.yaw[index]) / self.dt if index + 1 < len(self.yaw) else 0.0
        if traj_t >= self.t_end - self.dt:
            ax = ay = az = wz = 0.0
        return {
            't': traj_t,
            'x': mix(self.x), 'y': mix(self.y), 'z': mix(self.z),
            'yaw': mix(self.yaw),
            'vx': mix(self.vx), 'vy': mix(self.vy), 'vz': mix(self.vz),
            'ax': ax, 'ay': ay, 'az': az, 'wz': wz,
            'cx': row[8], 'cy': row[9], 'cyaw': row[10], 'along': row[11],
            'phase': row[12], 'fail': row[13],
            'ox': row[14], 'oy': row[15], 'oz': row[16],
            'payload': row[17], 'landed': row[18],
        }

    def cam(self, x, y, z):
        return x - self.hx, y - self.hy, z

    def publish_imu(self, stamp, state):
        # 机体保持水平，比力和航向角速度与运动一致，避免重力泄漏把里程计积飞。
        still = state['t'] < 2.0
        yaw = state['yaw']
        c, s = math.cos(yaw), math.sin(yaw)
        if still:
            fx = fy = wz = 0.0
            fz = 1.0
        else:
            fx = (c * state['ax'] + s * state['ay']) / G
            fy = (-s * state['ax'] + c * state['ay']) / G
            fz = (state['az'] + G) / G
            wz = state['wz']
        msg = Imu()
        msg.header.stamp = stamp
        msg.header.frame_id = 'body'
        msg.angular_velocity.z = wz
        msg.linear_acceleration.x = fx
        msg.linear_acceleration.y = fy
        msg.linear_acceleration.z = fz
        self.pub_imu.publish(msg)

    def make_cloud(self, begin_t):
        state = self.sample(begin_t)
        rot = yaw_rot(state['yaw'])
        origin = np.array([state['x'], state['y'], max(state['z'], 0.05)])
        car = np.array([state['cx'], state['cy'], 0.10])
        body, refl, line = self.scene.rays(
            origin, rot, car, state['cyaw'], use_car=(self.mission == 1))
        if len(body) == 0:
            return None
        offset = np.linspace(0, 8.0e6, len(body), dtype=np.uint32)
        return body, refl, line, offset

    def publish_cloud(self, stamp, packed):
        body, refl, line, offset = packed
        msg = CustomMsg()
        msg.header.stamp = stamp
        msg.header.frame_id = 'livox_frame'
        msg.timebase = stamp.to_nsec()
        msg.lidar_id = 0
        points = []
        for i in range(len(body)):
            point = CustomPoint()
            point.offset_time = int(offset[i])
            point.x = float(body[i, 0])
            point.y = float(body[i, 1])
            point.z = float(body[i, 2])
            point.reflectivity = int(refl[i])
            point.tag = 0x10
            point.line = int(line[i])
            points.append(point)
        msg.point_num = len(points)
        msg.points = points
        self.pub_cloud.publish(msg)

    def publish_markers(self, stamp, state):
        array = MarkerArray()
        array.markers.append(self._track(stamp))
        array.markers.append(self._field(stamp))
        array.markers.append(self._pad(stamp))
        for marker_id, (sx, sy, name) in enumerate(self._stations(), start=10):
            array.markers.append(self._label(stamp, marker_id, sx, sy, name))
        array.markers.append(self._car(stamp, state))
        array.markers.append(self._ring(stamp, state))
        array.markers.append(self._drone(stamp, state))
        if state['payload'] or state['landed']:
            array.markers.append(self._ball(stamp, state))
        array.markers.append(self._status(stamp, state))
        self.pub_markers.publish(array)

        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = 'camera_init'
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = self.cam(
            state['x'], state['y'], state['z'])
        qx, qy, qz, qw = quat_from_yaw(state['yaw'])
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        self.path.header.stamp = stamp
        if state['t'] < self.t_end - self.dt or not self.path.poses:
            self.path.poses.append(pose)
        self.pub_path.publish(self.path)

    def _stations(self):
        field = self.field
        return (
            (field.h_x, field.h_y, 'H 起降点'),
            field.pose(0.0)[:2] + ('A',),
            field.pose(field.s_b)[:2] + ('B',),
            field.pose(field.s_c)[:2] + ('C',),
            field.pose(field.s_d)[:2] + ('D',),
        )

    def _line(self, stamp, marker_id, pts, red, green, blue, width=0.04):
        marker = Marker()
        stamp_marker(marker, stamp, marker_id, Marker.LINE_STRIP)
        marker.scale.x = width
        color_msg(marker, red, green, blue)
        for x, y, z in pts:
            marker.points.append(Point(*self.cam(x, y, z)))
        return marker

    def _field(self, stamp):
        w, h = self.field.width_m, self.field.height_m
        pts = [(0, 0, 0.02), (w, 0, 0.02), (w, h, 0.02), (0, h, 0.02), (0, 0, 0.02)]
        return self._line(stamp, 1, pts, 0.2, 0.85, 0.35, 0.05)

    def _track(self, stamp):
        pts = [(x, y, 0.04) for x, y in self.field.polyline(120)]
        return self._line(stamp, 2, pts, 1.0, 0.85, 0.15, 0.04)

    def _pad(self, stamp):
        marker = Marker()
        stamp_marker(marker, stamp, 3, Marker.CYLINDER)
        marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = self.cam(
            self.hx, self.hy, 0.01)
        marker.scale.x = marker.scale.y = 0.55
        marker.scale.z = 0.02
        color_msg(marker, 0.1, 0.9, 0.4, 0.85)
        return marker

    def _label(self, stamp, marker_id, x, y, text):
        marker = Marker()
        stamp_marker(marker, stamp, marker_id, Marker.TEXT_VIEW_FACING)
        marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = self.cam(x, y, 0.35)
        marker.scale.z = 0.22
        marker.text = text
        color_msg(marker, 1.0, 1.0, 1.0)
        return marker

    def _car(self, stamp, state):
        marker = Marker()
        stamp_marker(marker, stamp, 4, Marker.CUBE)
        marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = self.cam(
            state['cx'], state['cy'], 0.10)
        qx, qy, qz, qw = quat_from_yaw(state['cyaw'])
        marker.pose.orientation.x = qx
        marker.pose.orientation.y = qy
        marker.pose.orientation.z = qz
        marker.pose.orientation.w = qw
        marker.scale.x, marker.scale.y, marker.scale.z = 0.48, 0.32, 0.20
        color_msg(marker, 0.95, 0.45, 0.05)
        return marker

    def _ring(self, stamp, state):
        marker = Marker()
        stamp_marker(marker, stamp, 5, Marker.CYLINDER)
        marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = self.cam(
            state['cx'], state['cy'], 0.22)
        marker.scale.x = marker.scale.y = 0.50
        marker.scale.z = 0.02
        color_msg(marker, 0.95, 0.15, 0.15, 0.45)
        return marker

    def _drone(self, stamp, state):
        marker = Marker()
        stamp_marker(marker, stamp, 6, Marker.ARROW)
        marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = self.cam(
            state['x'], state['y'], state['z'])
        rot = attitude(state['yaw'], 0.0, 0.0, 0.0)
        qx, qy, qz, qw = quat_from_R(rot)
        marker.pose.orientation.x = qx
        marker.pose.orientation.y = qy
        marker.pose.orientation.z = qz
        marker.pose.orientation.w = qw
        marker.scale.x, marker.scale.y, marker.scale.z = 0.55, 0.08, 0.08
        if state['phase'] == fsm.Phase.FAIL:
            color_msg(marker, 0.95, 0.15, 0.15)
        else:
            color_msg(marker, 0.2, 0.55, 1.0)
        return marker

    def _ball(self, stamp, state):
        marker = Marker()
        stamp_marker(marker, stamp, 7, Marker.SPHERE)
        marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = self.cam(
            state['ox'], state['oy'], state['oz'])
        marker.scale.x = marker.scale.y = marker.scale.z = 0.08
        color_msg(marker, 0.95, 0.1, 0.1)
        return marker

    def _status(self, stamp, state):
        marker = Marker()
        stamp_marker(marker, stamp, 8, Marker.TEXT_VIEW_FACING)
        marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = self.cam(
            state['x'], state['y'], state['z'] + 0.55)
        marker.scale.z = 0.18
        if state['fail']:
            outcome = '失败：' + state['fail']
        elif state['t'] >= self.t_end - self.dt:
            outcome = '完成'
        else:
            outcome = state['phase']
        gate = self.field.s_b if self.mission == 1 else self.field.s_d
        marker.text = '第%d题  %s\n高度 %.2f m   小车 %.2f / %.2f m' % (
            self.mission, outcome, state['z'], state['along'], gate)
        color_msg(marker, 1.0, 1.0, 0.85)
        return marker

    def spin(self):
        clouds = []
        t = 0.0
        while t <= self.t_end:
            packed = self.make_cloud(t)
            if packed is not None:
                clouds.append((t, packed))
            t += SCAN_DT
        hold = clouds[-1][1]
        rospy.loginfo('预先生成 %d 帧雷达，开始回放第 %d 题', len(clouds), self.mission)
        rate = rospy.Rate(IMU_HZ)
        self.wall_start = rospy.Time.now()
        scan_i = 0
        while not rospy.is_shutdown():
            now = rospy.Time.now()
            elapsed = (now - self.wall_start).to_sec()
            state = self.sample(elapsed)
            self.publish_imu(now, state)
            while scan_i < len(clouds) and elapsed + 1e-4 >= clouds[scan_i][0] + SCAN_DT:
                begin, packed = clouds[scan_i]
                self.publish_cloud(self.wall_start + rospy.Duration.from_sec(begin), packed)
                scan_i += 1
            if scan_i >= len(clouds) and elapsed + 1e-4 >= self.next_scan:
                self.publish_cloud(now, hold)
                self.next_scan = elapsed + SCAN_DT
            if elapsed + 1e-6 >= self.next_marker:
                self.publish_markers(now, state)
                self.next_marker += 0.1
            rate.sleep()


def main():
    rospy.init_node('q1_fastlio_sim')
    mission = int(rospy.get_param('~mission', 1))
    field, _vehicle, rows = build_episode(mission)
    end = rows[-1]
    rospy.loginfo(
        '第%d题回放 %.1f 秒，结束阶段=%s，爬升 %.2f m/s。%s',
        mission, end[0], end[12], sim.PX4_CLIMB, end[13] or '没有失败')
    Player(field, _vehicle, rows, mission).spin()


if __name__ == '__main__':
    main()
