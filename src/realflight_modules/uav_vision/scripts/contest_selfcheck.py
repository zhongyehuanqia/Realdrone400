# -*- coding: utf-8 -*-
"""离线检查场地换算、图案检测和两道题的状态机。不启动 ROS。"""
import math
import struct
import sys

import numpy as np

import contest_fsm as fsm
import contest_math as geom


def check_geometry():
    field = geom.Field()
    align = math.radians(20.0)
    home_x, home_y = 1.2, -0.4
    for along in (0.0, field.s_b * 0.5, field.s_c, field.s_d, field.perimeter * 0.9):
        x, y, heading, _seg = field.pose(along)
        ox, oy = geom.field_to_odom(x, y, home_x, home_y, field.h_x, field.h_y, align)
        back_x, back_y = geom.odom_to_field(ox, oy, home_x, home_y, field.h_x, field.h_y, align)
        if abs(back_x - x) > 1e-9 or abs(back_y - y) > 1e-9:
            raise AssertionError('field roundtrip')
        vx, vy = math.cos(heading), math.sin(heading)
        oxv, oyv = geom.rotate_xy(vx, vy, align)
        c, s = math.cos(align), math.sin(align)
        ivx = c * oxv + s * oyv
        ivy = -s * oxv + c * oyv
        if abs(ivx - vx) > 1e-9 or abs(ivy - vy) > 1e-9:
            raise AssertionError('velocity roundtrip')


def check_protocol():
    payload = struct.pack('<IBBhhHB', 1000, 1, 1, 113, 9000, 500, 1)
    blob = geom.frame(geom.MSG_CAR, payload) + geom.pack_hint(4, 1, 113)
    got = geom.Parser().feed(blob)
    if len(got) != 1 or got[0]['s_mm'] != 500 or got[0]['segment'] != 'AB':
        raise AssertionError(got)


def check_vision():
    pad = geom.detect_pads(geom.draw_sample())
    if not pad or pad[0]['kind'] != 'car':
        raise AssertionError(pad)
    if abs(pad[0]['u'] - 320) > 8 or abs(pad[0]['v'] - 240) > 8:
        raise AssertionError(pad[0])
    moved = geom.detect_pads(geom.draw_sample(center=(180, 300), scale=0.7, rot_deg=20))
    if not moved or moved[0]['kind'] != 'car':
        raise AssertionError(moved)
    blank = geom.detect_pads(np.full((480, 640, 3), 200, np.uint8))
    if blank:
        raise AssertionError(blank)


def _lag(current, command, dt, tau=0.10, amax=3.0):
    delta = max(-amax, min(amax, (command - current) / tau))
    return current + delta * dt


def simulate(mission):
    field = geom.Field()
    runner = fsm.MissionRunner(field, mission, fsm.VehicleCfg())
    x, y, z = field.h_x, field.h_y, 0.0
    vx = vy = vz = 0.0
    yaw = math.pi / 2.0
    along = 0.0
    dt = 0.02
    dropped = False
    phases = []
    for step in range(int(90.0 / dt)):
        t = step * dt
        if along < field.s_b:
            speed = 0.113
        elif not dropped:
            speed = 0.18
        else:
            speed = 0.36
        cx, cy, cyaw, seg = field.pose(along)
        half = z
        see = z >= 0.20 and abs(x - cx) < half and abs(y - cy) < half
        obs = fsm.Obs(
            t, x, y, z, vx, vy, vz, yaw, cx, cy,
            speed * math.cos(cyaw), speed * math.sin(cyaw), cyaw, along, seg,
            True, see, 0.0)
        cmd = runner.step(obs)
        if not phases or phases[-1] != runner.phase:
            phases.append(runner.phase)
        if runner.phase == fsm.Phase.DWELL:
            x, y, z = cx, cy, 0.20
            vx = speed * math.cos(cyaw)
            vy = speed * math.sin(cyaw)
            vz = 0.0
        else:
            vx = _lag(vx, cmd.vx, dt)
            vy = _lag(vy, cmd.vy, dt)
            vz = _lag(vz, cmd.vz, dt, 0.08, 4.0)
            x += vx * dt
            y += vy * dt
            z += vz * dt
            if z < 0.0:
                z = 0.0
        yaw = geom.wrap_angle(yaw + cmd.yaw_rate * dt)
        if cmd.drop:
            dropped = True
        along = min(field.perimeter, along + speed * dt)
        if runner.phase == fsm.Phase.DONE:
            return True, phases, t, '', dropped
        if runner.phase == fsm.Phase.FAIL:
            return False, phases, t, runner.fail, dropped
    return False, phases, 90.0, runner.fail or runner.phase, dropped


def main():
    check_geometry()
    check_protocol()
    check_vision()
    for mission in (1, 2):
        ok, phases, t, fail, dropped = simulate(mission)
        print('mission', mission, 'ok', ok, 't', round(t, 2), 'fail', fail, 'drop', dropped)
        print(' phases', ' -> '.join(phases))
        if not ok:
            return 1
        if mission == 1 and not dropped:
            print('mission 1 did not drop')
            return 1
    print('selfcheck passed')
    return 0


if __name__ == '__main__':
    sys.exit(main())
