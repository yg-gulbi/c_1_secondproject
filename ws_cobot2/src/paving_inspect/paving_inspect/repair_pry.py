"""깊이 박혀 집다가 빠진 세로 블록을 그리퍼로 흔들어 올린다 (12-29 사용자 "그리퍼를 벌려서 기울인 다음에 옆으로 밀어서 빼자"). ROS 없음. 길이 mm.

벌린 그리퍼를 조금 기울여 한 손가락만 블록 끝 면에 대고, 반대쪽 경계석 쪽으로 밀어붙인 채 들어 올려 그 끝을 띄운다. 끝나면 놓고 올라오며,
빠졌는지는 다시 찍은 사진으로 본다. 손가락은 경계석 윗면 아래로 못 가므로 블록 윗면이 그보다 pry.reach_mm 넘게 높을 때만 할 수 있다.
"""
import math

import numpy as np

from .repair_lift import LiftAbort
from .repair_scrap import PushAbort
from .rg2 import tip_rise

SIDES = {'안쪽(도로)': -1, '바깥쪽': 1}


def lean_tool(ori, deg):
    """두산 자세 (ZYZ, 도) 를 BASE X 축으로 deg 만큼 돌린 자세. +deg: +Y 쪽 손가락이 올라감. RZ 는 원래와 가까운 값."""
    a, b, c, t = (math.radians(q) for q in (*ori, deg))

    def rz(q):
        return np.array([[math.cos(q), -math.sin(q), 0], [math.sin(q), math.cos(q), 0], [0, 0, 1]])
    ry = np.array([[math.cos(b), 0, math.sin(b)], [0, 1, 0], [-math.sin(b), 0, math.cos(b)]])
    rx = np.array([[1, 0, 0], [0, math.cos(t), -math.sin(t)], [0, math.sin(t), math.cos(t)]])
    r = rx @ rz(a) @ ry @ rz(c)
    out = [math.degrees(q) for q in (math.atan2(r[1, 2], r[0, 2]), math.acos(max(-1.0, min(1.0, r[2, 2]))), math.atan2(r[2, 1], -r[2, 0]))]
    out[2] = ori[2] + (out[2] - ori[2] + 180.0) % 360.0 - 180.0
    return out


def plan_pry(plan, name, cfg):
    """name 쪽 끝을 미는 계획. 손끝이 블록 옆에 안 닿으면 None. 높이는 이웃 윗면이 0."""
    c, f, s = cfg['pry'], cfg['finger'], SIDES[name]
    t, side = math.radians(c['tilt_deg']), plan['sides'][name]
    if plan['kind'] != 'V' or side['tip_above_mm'] is None or side.get('assumed'):
        return None
    dev = plan['dev_mm'][plan['touch_cell']]
    tip = side['tip_above_mm'] - f['clear_mm'] + c['clear_mm'] + f['thick_mm'] * math.sin(t)      # 바깥 모서리가 더 낮으므로 그만큼 위
    tip = max(tip, dev - cfg['grip']['bite_mm'])
    if dev - tip < c['reach_mm']:
        return None
    # 벌린 손가락 안쪽 모서리: TCP 에서 바깥으로 a, 위로 r. 기울이면 바깥으로 a cos + r sin, 위로 r cos - a sin
    a, r = c['open_mm'] / 2, tip_rise(c['open_mm'])
    out, up = a * math.cos(t) + r * math.sin(t), r * math.cos(t) - a * math.sin(t)
    x, y = plan['xy']
    return {'side': name, 'reach_mm': round(dev - tip, 2), 'xy': [x, round(y + s * (cfg['grip']['width_mm'] / 2 + c['gap_mm'] - out), 2)],
            'z': round(plan['touch_expect_z'] + tip - dev - up, 2), 'push_y': -s * (c['gap_mm'] + c['push_mm']),
            'orient': [round(q, 3) for q in lean_tool(plan['orient'], -s * c['tilt_deg'])]}


def run_pry(robot, hand, force, p, cfg, log):
    """민 결과 dict. 길이 막히면 LiftAbort (손은 비어 있음)."""
    c, m, o, (x, y) = cfg['pry'], cfg['move'], p['orient'], p['xy']
    fast, slow = (m['vel'], m['acc']), (m['slow_vel'], m['slow_acc'])
    cur = robot.current_pos()
    if cur[2] < m['travel_z'] - 1.0:
        robot.movel([*cur[:2], m['travel_z'], *cur[3:6]], *fast)
    hand.open(c['open_mm'])
    robot.movel([x, y, m['travel_z'], *o], *fast)           # 높은 곳에서 기울임
    q = robot.probe_z(x, y, p['z'] + m['lift_mm'], p['z'], o, cfg['check'])
    if q.ok and q.z is not None and q.z - p['z'] > c['block_mm'] or not q.ok and q.reason != 'below_limit':
        robot.movel([x, y, m['travel_z'], *o], *fast)
        raise LiftAbort(f"{p['side']} 끝을 밀러 내려가다 막힘 ({q.reason})")
    z = p['z'] if q.z is None else max(q.z, p['z'])
    out = {'side': p['side'], 'z': round(z, 2)}

    def go(pose, limit, what):
        """힘이 limit 를 넘어 멈췄으면 True, 끝까지 갔으면 False."""
        try:
            force.move(pose, c['vel'], rest, limit, what)
        except PushAbort as e:
            if force.peak <= limit:
                raise LiftAbort(str(e)) from None
            return True
        return False
    robot.movel([x, y, z, *o], *slow)
    rest = force.rest()
    try:
        out['touched'] = go([x, y + p['push_y'], z, *o], c['push_n'], f"{p['side']} 끝을 옆으로 밀기")
        if out['touched']:                                  # 민 힘이 걸린 자리에서 그대로 올림
            at = robot.current_pos()
            out['pushed_mm'] = round(abs(at[1] - y), 1)
            out['stuck'] = go([at[0], at[1], z + c['raise_mm'], *o], c['raise_n'], '민 채 들어 올리기')
    finally:                                                # 블록에서 떨어진 뒤 위로
        at = robot.current_pos()
        robot.movel([at[0], y, at[2], *o], *slow)
        robot.movel([at[0], y, m['travel_z'], *o], *slow)
    log.info(f"밀기 끝: {out}")
    return out
