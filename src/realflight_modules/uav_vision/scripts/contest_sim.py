# -*- coding: utf-8 -*-
"""按 D 题条文检查当前任务逻辑能不能跟上小车。

两套模型：
- 实机：px4ctrl 先怠速 3 秒，再以 0.3 m/s 爬到 1.50 m，此后才执行状态机速度。
- 逻辑：爬升直接用状态机的 0.65 m/s，用来区分是任务算法不行，还是起飞太慢。
"""
from __future__ import annotations

import json
import math
import os
import sys

import contest_fsm as fsm
import contest_math as geom

SPIN_S = 3.0
PX4_CLIMB = 0.60
DT = 0.02
G = 9.81


def lag(current, command, dt, tau=0.15, amax=2.0):
    delta = (command - current) / tau
    delta = max(-amax, min(amax, delta))
    return current + delta * dt


def visible(z, x, y, yaw, cx, cy):
    """90 度水平视场、640x480 下视。目标要落在画面里才算看见。"""
    if z < 0.25:
        return False
    dx, dy = cx - x, cy - y
    c, s = math.cos(yaw), math.sin(yaw)
    forward = c * dx + s * dy
    right = s * dx - c * dy
    half_w = z * math.tan(math.radians(45.0))
    half_h = half_w * (480.0 / 640.0)
    return abs(right) < half_w and abs(forward) < half_h


def car_speed(along, field, dropped):
    if along < field.s_b:
        return 0.113
    if dropped:
        return 0.36
    if along < field.s_d:
        return 0.18
    return 0.36


def run(mission, px4_takeoff, climb=PX4_CLIMB):
    field = geom.Field()
    vehicle = fsm.VehicleCfg()
    runner = fsm.MissionRunner(field, mission, vehicle)
    x, y, z = field.h_x, field.h_y, 0.0
    vx = vy = vz = 0.0
    yaw = 0.0
    along = 0.0
    payload = None
    miss = None
    drop_t = None
    stuck = None
    track = []
    hover_xy = 0.0
    hover_z_bad = 0.0
    phases = []
    samples = []
    impact = None
    next_sample = 0.0
    t = 0.0
    limit = 95.0
    while t <= limit:
        speed = 0.0 if along >= field.perimeter - 1e-9 else car_speed(along, field, runner._dropped)
        cx, cy, cyaw, seg = field.pose(min(along, field.perimeter))
        see = visible(z, x, y, yaw, cx, cy)
        obs = fsm.Obs(
            t, x, y, z, vx, vy, vz, yaw,
            cx, cy, speed * math.cos(cyaw), speed * math.sin(cyaw),
            cyaw, along, seg, True, see, 0.0)
        cmd = runner.step(obs)
        if not phases or phases[-1][0] != runner.phase:
            phases.append((runner.phase, round(t, 2), round(along, 2)))

        if runner.phase in (fsm.Phase.CLIMB, fsm.Phase.HOVER) and px4_takeoff:
            if t < SPIN_S:
                vx = vy = vz = 0.0
            elif z < vehicle.cruise_alt_m - 0.02:
                vx, vy, vz = 0.0, 0.0, climb
            else:
                z = vehicle.cruise_alt_m
                vx = vy = vz = 0.0
            x += vx * DT
            y += vy * DT
            z += vz * DT
        elif runner.phase == fsm.Phase.DWELL and z <= vehicle.platform_h_m + 0.05:
            vx = lag(vx, cmd.vx, DT)
            vy = lag(vy, cmd.vy, DT)
            vz = 0.0
            x += vx * DT
            y += vy * DT
            z = vehicle.platform_h_m
            yaw = geom.wrap_angle(yaw + cmd.yaw_rate * DT)
        else:
            vx = lag(vx, cmd.vx, DT)
            vy = lag(vy, cmd.vy, DT)
            vz = lag(vz, cmd.vz, DT, tau=0.12, amax=3.0)
            x += vx * DT
            y += vy * DT
            z += vz * DT
            if z < 0.0:
                z = 0.0
                vz = 0.0
            yaw = geom.wrap_angle(yaw + cmd.yaw_rate * DT)

        if runner.phase == fsm.Phase.HOVER:
            hover_xy += math.hypot(vx, vy) * DT
            if abs(z - vehicle.cruise_alt_m) > 0.10:
                hover_z_bad += DT
        if runner.phase in (fsm.Phase.INTERCEPT, fsm.Phase.SEEK,
                            fsm.Phase.COMPANION, fsm.Phase.DESCEND):
            track.append((
                math.hypot(x - cx, y - cy),
                math.hypot(vx - speed * math.cos(cyaw), vy - speed * math.sin(cyaw)),
                abs(geom.wrap_angle(yaw - cyaw)),
                z,
            ))

        if cmd.drop and payload is None and stuck is None:
            payload = [x, y, z, vx, vy, 0.0]
            drop_t = t
        if payload is not None and miss is None:
            payload[5] -= G * DT
            payload[0] += payload[3] * DT
            payload[1] += payload[4] * DT
            payload[2] += payload[5] * DT
            if payload[2] <= vehicle.platform_h_m:
                miss = math.hypot(payload[0] - cx, payload[1] - cy)
                impact = (payload[0], payload[1])
                c_yaw, s_yaw = math.cos(cyaw), math.sin(cyaw)
                dx, dy = payload[0] - cx, payload[1] - cy
                stuck = (c_yaw * dx + s_yaw * dy, s_yaw * dx - c_yaw * dy)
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

        if t + 1e-9 >= next_sample:
            samples.append((
                round(t, 2), round(x, 3), round(y, 3), round(z, 3), round(yaw, 3),
                round(cx, 3), round(cy, 3), round(cyaw, 3), runner.phase,
                round(ox, 3), round(oy, 3), round(oz, 3),
            ))
            next_sample += 0.1

        along = min(field.perimeter, along + speed * DT)
        if runner.phase in (fsm.Phase.DONE, fsm.Phase.FAIL):
            break
        t += DT

    land_err = None
    if runner.phase == fsm.Phase.DONE:
        land_err = math.hypot(x - field.h_x, y - field.h_y)
    return {
        'mission': mission,
        'px4': px4_takeoff,
        'climb': climb if px4_takeoff else 0.65,
        't': t,
        'phase': runner.phase,
        'fail': runner.fail,
        'hover_s': runner.hover_acc,
        'hover_xy': hover_xy,
        'hover_z_bad': hover_z_bad,
        'companion_s': runner.companion_s,
        'drop_s': runner.drop_s,
        'drop_t': drop_t,
        'miss': miss,
        'land_car_s': runner.land_car_s,
        'dwell_s': runner.dwell_acc,
        'land_err': land_err,
        'car_s': along,
        'car_done': along >= field.perimeter - 1e-3,
        't_b': None if along < field.s_b and runner.phase != fsm.Phase.DONE else _time_at(phases, field),
        'phases': phases,
        'track': track,
        'field': field,
        'z': z,
        'samples': samples,
        'impact': impact,
    }


def _time_at(phases, field):
    return None


def fmt_track(rows):
    if not rows:
        return '没有进入伴飞'
    dist = [row[0] for row in rows]
    rel = [row[1] for row in rows]
    yaw = [row[2] for row in rows]
    alt = [row[3] for row in rows]
    return ('水平误差均值 %.1f cm、最大 %.1f cm；相对速度均值 %.2f m/s；'
            '航向差均值 %.0f 度；高度 %.2f–%.2f m' % (
                100 * sum(dist) / len(dist), 100 * max(dist),
                sum(rel) / len(rel),
                math.degrees(sum(yaw) / len(yaw)),
                min(alt), max(alt)))


def report(result):
    field = result['field']
    name = 'px4 怠速 3 s，爬升 %.2f m/s' % result.get('climb', PX4_CLIMB) if result['px4'] else '爬升按状态机 0.65 m/s'
    title = '第 %d 题 / %s' % (result['mission'], name)
    print('\n%s' % title)
    print('结束 %.1f s，状态 %s %s' % (result['t'], result['phase'], result['fail']))
    print('过程 ' + ' → '.join('%s@%.1fs' % (phase, when) for phase, when, _s in result['phases']))
    rows = []

    def add(ok, text):
        rows.append((ok, text))
        print(('通过  ' if ok else '未通过') + text)

    if result['mission'] == 1:
        add(result['hover_s'] >= 2.95 and result['hover_xy'] < 0.05 and result['hover_z_bad'] < 0.05,
            '升到 150±10 cm 后原地悬停 %.2f s，平移 %.2f m' % (result['hover_s'], result['hover_xy']))
        before_b = result['companion_s'] is not None and result['companion_s'] < field.s_b - 1e-6
        where = '未形成' if result['companion_s'] is None else '沿程 %.2f m，B 点 %.2f m' % (
            result['companion_s'], field.s_b)
        add(before_b, 'B 点前伴飞（%s）' % where)
        add(before_b, '跟踪小车：' + fmt_track(result['track']))
        before_d = result['drop_s'] is not None and result['drop_s'] < field.s_d
        where = '未抛' if result['drop_s'] is None else '沿程 %.2f m，D 点 %.2f m' % (result['drop_s'], field.s_d)
        add(before_d, 'D 点前抛投（%s）' % where)
        hit = result['miss'] is not None and result['miss'] <= 0.25
        where = '无落点' if result['miss'] is None else '偏差 %.1f cm' % (result['miss'] * 100)
        add(hit, '落在 50 cm 圈内（%s）' % where)
        back = result['land_err'] is not None and result['land_err'] <= 0.25
        where = '未落地' if result['land_err'] is None else '偏差 %.1f cm' % (result['land_err'] * 100)
        add(back, '返回 H 降落（%s）' % where)
        done = result['phase'] == fsm.Phase.DONE and result['t'] <= 90.0
        add(done, '发车后 90 s 内整题飞完（停在 %.1f s，%s）' % (
            result['t'], '已落回 H' if done else result['fail'] or '未完成'))
    else:
        # B 点时刻由车速直接算出，与飞机无关。
        t_b = field.s_b / 0.113
        add(t_b <= 15.0, '小车 %.1f s 到达 B 点' % t_b)
        landed = result['land_car_s'] is not None and result['land_car_s'] < field.s_d
        where = '未落到车台' if result['land_car_s'] is None else '沿程 %.2f m，D 点 %.2f m' % (
            result['land_car_s'], field.s_d)
        add(landed, 'D 点前落到车台（%s）' % where)
        touch = next((when for phase, when, _s in result['phases'] if phase == fsm.Phase.DWELL), None)
        add(landed, '跟踪小车：' + fmt_track(result['track']))
        add(touch is not None, '启动到落上小车 %s' % ('未完成' if touch is None else '%.1f s' % touch))
        add(result['dwell_s'] >= 4.95, '车台停留 %.2f s' % result['dwell_s'])
        back = result['land_err'] is not None and result['land_err'] <= 0.25
        where = '未落地' if result['land_err'] is None else '偏差 %.1f cm' % (result['land_err'] * 100)
        add(back, '再从车台起飞并落回 H（%s）' % where)
        add(result['t'] <= 90.0 and result['phase'] == fsm.Phase.DONE, '飞机 %.1f s 内完成' % result['t'])
    return all(ok for ok, _text in rows)


def export_replay(path=None):
    field = geom.Field()
    cases = (
        ('第1题 抛投', 1, True, PX4_CLIMB),
        ('第2题 上车', 2, True, PX4_CLIMB),
    )
    payload = {
        'field': {
            'w': field.width_m, 'h': field.height_m,
            'hx': field.h_x, 'hy': field.h_y,
            'track': [[round(x, 3), round(y, 3)] for x, y in field.polyline(160)],
            'marks': {
                'A': [round(v, 3) for v in field.pose(0)[:2]],
                'B': [round(v, 3) for v in field.pose(field.s_b)[:2]],
                'D': [round(v, 3) for v in field.pose(field.s_d)[:2]],
                'H': [field.h_x, field.h_y],
            },
        },
        'runs': [],
    }
    for title, mission, px4, climb in cases:
        result = run(mission, px4, climb)
        payload['runs'].append({
            'title': title,
            'ok': result['phase'] == fsm.Phase.DONE,
            'fail': result['fail'],
            'miss_cm': None if result['miss'] is None else round(result['miss'] * 100, 1),
            'impact': None if result['impact'] is None else [round(result['impact'][0], 3), round(result['impact'][1], 3)],
            'samples': result['samples'],
        })
    if path is None:
        path = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'replay.html')
    path = os.path.abspath(path)
    with open(path, 'w', encoding='utf-8') as handle:
        handle.write(REPLAY_HTML.replace('/*DATA*/', json.dumps(payload, ensure_ascii=False)))
    return path


REPLAY_HTML = r'''<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8"/>
<title>陆空协同仿真</title>
<style>
  body { margin: 0; background: #f4f1ea; color: #1c1c1c; font-family: "Noto Sans CJK SC", "Source Han Sans SC", sans-serif; }
  header { display: flex; gap: 12px; align-items: center; padding: 12px 16px; }
  button, select { font: inherit; padding: 6px 10px; }
  #status { font-size: 20px; margin-left: 8px; }
  canvas { background: #fff; border: 1px solid #ccc; margin-left: 16px; }
</style>
</head>
<body>
<header>
  <select id="run"></select>
  <button id="play" type="button">暂停</button>
  <span id="status"></span>
</header>
<canvas id="view" width="760" height="860"></canvas>
<script>
const DATA = /*DATA*/;
const canvas = document.getElementById('view');
const ctx = canvas.getContext('2d');
const select = document.getElementById('run');
const status = document.getElementById('status');
DATA.runs.forEach((run, i) => {
  const opt = document.createElement('option');
  opt.value = i;
  opt.textContent = run.title + (run.ok ? '  完成' : '  失败');
  select.appendChild(opt);
});
let runIndex = 0;
let frame = 0;
let playing = true;
const scale = 140;
const ox = 70;
const oy = 70;
function xy(x, y) {
  return [ox + x * scale, canvas.height - oy - y * scale];
}
function draw() {
  const run = DATA.runs[runIndex];
  const sample = run.samples[Math.min(frame, run.samples.length - 1)];
  const [t, dx, dy, dz, dyaw, cx, cy, cyaw, phase, ox, oy, oz] = sample;
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  ctx.fillStyle = '#f7f4ee';
  ctx.fillRect(0, 0, canvas.width, canvas.height);
  const field = DATA.field;
  ctx.strokeStyle = '#b9b3a7';
  ctx.strokeRect(...xy(0, field.h), field.w * scale, field.h * scale);
  ctx.beginPath();
  field.track.forEach((p, i) => {
    const q = xy(p[0], p[1]);
    if (i === 0) ctx.moveTo(q[0], q[1]); else ctx.lineTo(q[0], q[1]);
  });
  ctx.strokeStyle = '#222';
  ctx.lineWidth = 3;
  ctx.stroke();
  ctx.font = '16px sans-serif';
  ctx.fillStyle = '#222';
  Object.keys(field.marks).forEach((name) => {
    const p = xy(field.marks[name][0], field.marks[name][1]);
    ctx.beginPath();
    ctx.arc(p[0], p[1], name === 'H' ? 7 : 5, 0, Math.PI * 2);
    ctx.fill();
    ctx.fillText(name, p[0] + 8, p[1] - 8);
  });
  ctx.strokeStyle = 'rgba(180,40,40,0.35)';
  ctx.lineWidth = 2;
  ctx.beginPath();
  for (let i = 0; i <= frame; i += 2) {
    const s = run.samples[i];
    const p = xy(s[1], s[2]);
    if (i === 0) ctx.moveTo(p[0], p[1]); else ctx.lineTo(p[0], p[1]);
  }
  ctx.stroke();
  const car = xy(cx, cy);
  ctx.save();
  ctx.translate(car[0], car[1]);
  ctx.rotate(-cyaw);
  ctx.strokeStyle = '#222';
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.arc(0, 0, 0.25 * scale, 0, Math.PI * 2);
  ctx.stroke();
  ctx.beginPath();
  ctx.arc(0, 0, 0.15 * scale, 0, Math.PI * 2);
  ctx.stroke();
  ctx.fillStyle = '#e07a1f';
  ctx.fillRect(-18, -12, 36, 24);
  ctx.restore();
  const drone = xy(dx, dy);
  ctx.save();
  ctx.translate(drone[0], drone[1]);
  ctx.rotate(-dyaw);
  ctx.fillStyle = '#1d4e89';
  ctx.beginPath();
  ctx.moveTo(16, 0);
  ctx.lineTo(-12, 9);
  ctx.lineTo(-12, -9);
  ctx.closePath();
  ctx.fill();
  ctx.restore();
  const ball = xy(ox, oy);
  const released = Math.hypot(ox - dx, oy - dy) > 0.04 || Math.abs(oz - dz) > 0.05;
  ctx.fillStyle = '#111';
  ctx.beginPath();
  ctx.arc(ball[0], ball[1], released ? 7 : 4, 0, Math.PI * 2);
  ctx.fill();
  if (released) ctx.fillText('抛投物 ' + oz.toFixed(2) + ' m', ball[0] + 10, ball[1]);
  const end = run.samples[run.samples.length - 1][0];
  const late = t > end - 0.15;
  status.textContent = phase + '   t=' + t.toFixed(1) + 's / ' + end.toFixed(1) + 's   高度 ' + dz.toFixed(2) + ' m'
    + (late && run.fail ? '   ' + run.fail : '')
    + (run.miss_cm != null && t > 8 ? '   落点偏差 ' + run.miss_cm + ' cm' : '');
}
window.sim = {
  setRun(i) { runIndex = i; frame = 0; select.value = String(i); draw(); },
  setFrame(i) { frame = i; draw(); },
  play(on) { playing = on; }
};
select.onchange = () => { runIndex = Number(select.value); frame = 0; draw(); };
document.getElementById('play').onclick = () => {
  playing = !playing;
  document.getElementById('play').textContent = playing ? '暂停' : '播放';
};
setInterval(() => {
  if (!playing) return;
  const n = DATA.runs[runIndex].samples.length;
  frame = (frame + 1) % n;
  draw();
}, 50);
draw();
</script>
</body>
</html>
'''


def main():
    print('场地 4 m × 5 m，直线 %.2f m，B=%.2f m，D=%.2f m' % (
        geom.Field().straight_m, geom.Field().s_b, geom.Field().s_d))
    print('小车 A→B 为 0.113 m/s，约 %.1f s 到 B。' % (geom.Field().s_b / 0.113))
    failed = False
    cases = (
        (1, True, PX4_CLIMB),
        (2, True, PX4_CLIMB),
    )
    for mission, px4, climb in cases:
        if not report(run(mission, px4, climb)):
            failed = True
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
