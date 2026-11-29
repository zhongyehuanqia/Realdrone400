# -*- coding: utf-8 -*-
"""两道赛题的状态机。输入场地坐标观测，输出场地系速度，不访问硬件。"""
from __future__ import annotations

import math

from contest_math import approach, fall_time, yaw_rate_towards


class Phase(object):
    WAIT = '等待'
    CLIMB = '起飞爬升'
    HOVER = '悬停'
    INTERCEPT = '会合'
    COMPANION = '伴飞'
    DROP = '抛投'
    SEEK = '寻车'
    DESCEND = '车台降落'
    DWELL = '停留'
    TAKEOFF = '离台爬升'
    RETURN = '返航'
    LAND = '原点降落'
    DONE = '完成'
    FAIL = '失败'


LABEL = {
    Phase.CLIMB: '起飞',
    Phase.TAKEOFF: '起飞',
    Phase.HOVER: '悬停',
    Phase.INTERCEPT: '会合',
    Phase.COMPANION: '伴飞',
    Phase.DROP: '抛投',
    Phase.SEEK: '寻车',
    Phase.DESCEND: '降落',
    Phase.LAND: '降落',
    Phase.DWELL: '停留',
    Phase.RETURN: '返航',
    Phase.DONE: '完成',
    Phase.FAIL: '失败',
    Phase.WAIT: '等待',
}


class VehicleCfg(object):
    def __init__(self, cruise_alt_m=1.50, alt_tol_m=0.10, platform_h_m=0.20,
                 hover_hold_s=3.0, dwell_s=5.0, lap_limit_s=90.0,
                 climb_vz=0.65, descend_vz=0.28):
        self.cruise_alt_m = float(cruise_alt_m)
        self.alt_tol_m = float(alt_tol_m)
        self.platform_h_m = float(platform_h_m)
        self.hover_hold_s = float(hover_hold_s)
        self.dwell_s = float(dwell_s)
        self.lap_limit_s = float(lap_limit_s)
        self.climb_vz = float(climb_vz)
        self.descend_vz = float(descend_vz)


class Obs(object):
    def __init__(self, t, x, y, z, vx=0.0, vy=0.0, vz=0.0, yaw=0.0,
                 car_x=0.0, car_y=0.0, car_vx=0.0, car_vy=0.0, car_yaw=0.0,
                 car_s=0.0, car_segment='AB', started=False, see_car=False,
                 car_age=0.0):
        self.t = t
        self.x = x
        self.y = y
        self.z = z
        self.vx = vx
        self.vy = vy
        self.vz = vz
        self.yaw = yaw
        self.car_x = car_x
        self.car_y = car_y
        self.car_vx = car_vx
        self.car_vy = car_vy
        self.car_yaw = car_yaw
        self.car_s = car_s
        self.car_segment = car_segment
        self.started = started
        self.see_car = see_car
        self.car_age = car_age


class Command(object):
    def __init__(self, vx=0.0, vy=0.0, vz=0.0, yaw_rate=0.0, drop=False,
                 phase='等待', detail=''):
        self.vx = vx
        self.vy = vy
        self.vz = vz
        self.yaw_rate = yaw_rate
        self.drop = drop
        self.phase = phase
        self.detail = detail


class MissionRunner(object):
    def __init__(self, field, mission, vehicle=None):
        self.field = field
        self.mission = int(mission)
        self.vehicle = vehicle or VehicleCfg()
        self.phase = Phase.WAIT
        self.fail = ''
        self.hover_acc = 0.0
        self.dwell_acc = 0.0
        self.companion_s = None
        self.drop_s = None
        self.land_car_s = None
        self._t = None
        self.dt = 0.0
        self._stable = 0.0
        self._hover_bad = 0.0
        self._drop_until = -1.0
        self._dropped = False

    def _enter(self, phase, now):
        self.phase = phase
        self._stable = 0.0
        self._hover_bad = 0.0

    def _advance(self, obs):
        if self._t is None:
            self.dt = 0.0
        else:
            self.dt = max(0.0, obs.t - self._t)
        self._t = obs.t

    def _alt(self, obs, target):
        return max(-0.45, min(0.7, 1.5 * (target - obs.z)))

    def _cmd(self, obs, vx=0.0, vy=0.0, vz=0.0, yaw_target=None, drop=False, detail=''):
        yaw = 0.0 if yaw_target is None else yaw_rate_towards(obs.yaw, yaw_target)
        text = detail or LABEL.get(self.phase, self.phase)
        if self.phase == Phase.DESCEND:
            text = '降落到小车'
        elif self.phase == Phase.LAND:
            text = '降落到起降点'
        elif self.phase == Phase.TAKEOFF:
            text = '从小车起飞'
        return Command(vx, vy, vz, yaw, drop, LABEL.get(self.phase, self.phase), text)

    def _fail(self, obs, reason):
        self.fail = reason
        self._enter(Phase.FAIL, obs.t)
        return self._cmd(obs, detail=reason)

    def _track(self, obs, aim, kp, vmax):
        if obs.car_age > 0.30:
            feed = (0.0, 0.0)
        else:
            feed = (obs.car_vx, obs.car_vy)
        return approach((obs.x, obs.y), aim, feed, kp=kp, vmax=vmax)

    def step(self, obs):
        self._advance(obs)
        if self.phase in (Phase.DONE, Phase.FAIL):
            return self._cmd(obs)
        if obs.t > self.vehicle.lap_limit_s:
            return self._fail(obs, '超过90秒')
        if not obs.started:
            self.phase = Phase.WAIT
            return self._cmd(obs, detail='等小车启动')
        if self.phase == Phase.WAIT:
            self._enter(Phase.CLIMB, obs.t)

        cruise = self.vehicle.cruise_alt_m
        if self.phase == Phase.CLIMB:
            if obs.z >= cruise - 0.02 and abs(obs.vz) < 0.25:
                self._enter(Phase.HOVER if self.mission == 1 else Phase.SEEK, obs.t)
            else:
                vz = self.vehicle.climb_vz if obs.z < cruise else 0.0
                return self._cmd(obs, vz=vz, detail='爬升到150厘米')

        if self.phase == Phase.HOVER:
            in_band = (abs(obs.z - cruise) <= self.vehicle.alt_tol_m and
                       math.hypot(obs.vx, obs.vy) < 0.08 and abs(obs.vz) < 0.12)
            if in_band:
                self._hover_bad = 0.0
                self.hover_acc += self.dt
            else:
                self._hover_bad += self.dt
                if self._hover_bad > 0.25:
                    self.hover_acc = 0.0
            if self.hover_acc >= self.vehicle.hover_hold_s:
                self._enter(Phase.INTERCEPT, obs.t)
            else:
                return self._cmd(obs, vz=self._alt(obs, cruise), detail='稳定悬停')

        if self.phase == Phase.INTERCEPT:
            if self.field.reached_b(obs.car_s) and self.companion_s is None:
                return self._fail(obs, '到B点仍未形成伴飞')
            vx, vy = self._track(obs, (obs.car_x, obs.car_y), 1.05, 0.95)
            dist = math.hypot(obs.x - obs.car_x, obs.y - obs.car_y)
            rel = math.hypot(obs.vx - obs.car_vx, obs.vy - obs.car_vy)
            if obs.see_car and dist < 0.20 and rel < 0.28:
                self._stable += self.dt
            else:
                self._stable = 0.0
            if self._stable >= 0.30 and obs.car_s < self.field.s_b - 0.01:
                self.companion_s = obs.car_s
                self._enter(Phase.COMPANION, obs.t)
            else:
                return self._cmd(obs, vx, vy, self._alt(obs, cruise), obs.car_yaw)

        if self.phase in (Phase.COMPANION, Phase.DROP):
            if self.field.reached_d(obs.car_s) and not self._dropped:
                return self._fail(obs, '到D点仍未抛投')
            height = max(0.05, obs.z - self.vehicle.platform_h_m)
            lead = 0.0 if obs.car_age > 0.30 else fall_time(height)
            aim = (obs.car_x + obs.car_vx * lead, obs.car_y + obs.car_vy * lead)
            vx, vy = self._track(obs, aim, 1.2, 0.8)
            err = math.hypot(obs.x - aim[0], obs.y - aim[1])
            rel = math.hypot(obs.vx - obs.car_vx, obs.vy - obs.car_vy)
            good = err < 0.08 and rel < 0.12 and abs(obs.z - cruise) < 0.12
            if self.phase == Phase.COMPANION and good:
                self._stable += self.dt
            elif self.phase == Phase.COMPANION:
                self._stable = 0.0
            if self.phase == Phase.COMPANION and self._stable >= 0.20:
                self.drop_s = obs.car_s
                self._dropped = True
                self._enter(Phase.DROP, obs.t)
                self._drop_until = obs.t + 0.40
                return self._cmd(obs, vx, vy, self._alt(obs, cruise), obs.car_yaw, drop=True)
            if self.phase == Phase.DROP and obs.t >= self._drop_until:
                self._enter(Phase.RETURN, obs.t)
            else:
                drop_now = self.phase == Phase.DROP and obs.t <= self._drop_until
                return self._cmd(obs, vx, vy, self._alt(obs, cruise), obs.car_yaw, drop=drop_now)

        if self.phase == Phase.SEEK:
            vx, vy = self._track(obs, (obs.car_x, obs.car_y), 1.1, 1.0)
            dist = math.hypot(obs.x - obs.car_x, obs.y - obs.car_y)
            rel = math.hypot(obs.vx - obs.car_vx, obs.vy - obs.car_vy)
            if obs.see_car and dist < 0.16 and rel < 0.30:
                self._stable += self.dt
            else:
                self._stable = 0.0
            if self._stable >= 0.20:
                self._enter(Phase.DESCEND, obs.t)
            else:
                return self._cmd(obs, vx, vy, self._alt(obs, cruise), obs.car_yaw, detail='巡航找车')

        if self.phase == Phase.DESCEND:
            if self.field.reached_d(obs.car_s):
                return self._fail(obs, '到D点仍未降落')
            vx, vy = self._track(obs, (obs.car_x, obs.car_y), 1.35, 0.65)
            dist = math.hypot(obs.x - obs.car_x, obs.y - obs.car_y)
            if obs.see_car and dist < 0.11:
                vz = -self.vehicle.descend_vz
            elif dist < 0.18:
                vz = 0.0
            else:
                vz = self._alt(obs, cruise)
            deck = self.vehicle.platform_h_m
            if obs.z <= deck + 0.04 and dist < 0.15:
                self.land_car_s = obs.car_s
                self._enter(Phase.DWELL, obs.t)
            else:
                return self._cmd(obs, vx, vy, vz, obs.car_yaw)

        if self.phase == Phase.DWELL:
            self.dwell_acc += self.dt
            vx, vy = approach((obs.x, obs.y), (obs.car_x, obs.car_y),
                              (obs.car_vx, obs.car_vy), kp=0.8, vmax=0.5)
            if self.dwell_acc >= self.vehicle.dwell_s:
                self._enter(Phase.TAKEOFF, obs.t)
            else:
                return self._cmd(obs, vx, vy, 0.0, obs.car_yaw, detail='车台停留')

        if self.phase == Phase.TAKEOFF:
            if obs.z >= cruise - 0.02:
                self._enter(Phase.RETURN, obs.t)
            else:
                return self._cmd(obs, vz=self.vehicle.climb_vz, detail='从小车起飞')

        if self.phase == Phase.RETURN:
            hx, hy = self.field.h_x, self.field.h_y
            dist = math.hypot(obs.x - hx, obs.y - hy)
            vx, vy = approach((obs.x, obs.y), (hx, hy), kp=1.05, vmax=0.95)
            if dist < 0.18:
                self._enter(Phase.LAND, obs.t)
            else:
                return self._cmd(obs, vx, vy, self._alt(obs, cruise))

        if self.phase == Phase.LAND:
            hx, hy = self.field.h_x, self.field.h_y
            dist = math.hypot(obs.x - hx, obs.y - hy)
            vx, vy = approach((obs.x, obs.y), (hx, hy), kp=1.1, vmax=0.40)
            vz = -0.22 if obs.z > 0.12 else -0.08
            if obs.z < 0.08 and dist < 0.22:
                self._enter(Phase.DONE, obs.t)
                return self._cmd(obs, detail='已降落')
            return self._cmd(obs, vx, vy, vz)

        return self._cmd(obs)
