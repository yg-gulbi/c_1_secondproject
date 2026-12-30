"""07-2 블록 회수 시험의 계산과 동작 순서. ROS 없음 (로봇·그리퍼는 넘겨받는다). 길이 mm.

경계석이 블록 윗면보다 낮아서 인도 폭 방향으로 드러나는 블록 양 끝을 문다. 가로는 붙어 있는 3장, 세로는 한 장이다.
plan_lift 가 깊이 영상으로 손가락 자리가 비었는지 보고 무는 높이를 정하고, run_lift 가 잡아서 들었다가 제자리에 놓는다.
높이는 이웃 블록 윗면(depth_step.find_level 의 기준면)이 0 이고, 로봇 높이는 다문 손끝을 윗면에 한 번 대서 맞춘다.
"""
import math
import time

import numpy as np

from .pattern_cells import cell_size
from .repair_lean import lean
from .repair_place import PlaceError, put_on_road
from .repair_scrap import PushAbort, height_map
from .rg2 import tip_rise
from .soft_lift import Stuck, close_and_lift


class LiftAbort(RuntimeError):
    """시험 중단. holding 이면 블록을 쥔 채 멈춘 것."""

    def __init__(self, msg, holding=False, look=None, missed=False):
        super().__init__(msg)
        self.missed = missed        # 손은 비었고 블록은 자리에 남음
        self.holding = holding
        self.look = look            # 깊이가 안 보인 손가락 자리의 BASE [x, y]. 카메라를 그 위로 옮겨 다시 찍을 때 씀


def unit_cells(cells, cell_id, block):
    """함께 뺄 칸들. 세로는 그 칸만, 가로는 같은 줄의 칸 모두(폭 방향 순서)."""
    one = next((c for c in cells if c.cell_id == cell_id), None)
    if one is None:
        raise ValueError(f'없는 칸 번호: {cell_id}')
    lu, lv = cell_size(one, block)
    if lv > lu:
        return 'V', [one]
    row = [c for c in cells if cell_size(c, block)[0] > cell_size(c, block)[1] and abs(c.center_uv[0] - one.center_uv[0]) < lu / 2]
    return 'H', sorted(row, key=lambda c: c.center_uv[1])


def units_along(cells, block):
    """칸들을 놓는 단위(세로 1장, 가로 3장 묶음)로 묶어 인도 길이 방향(u) 순서로. 반환 [(kind, [칸...]), ...]."""
    out, seen = [], set()
    for c in sorted(cells, key=lambda c: c.center_uv[0]):
        if c.cell_id not in seen:
            kind, group = unit_cells(cells, c.cell_id, block)
            seen |= {g.cell_id for g in group}
            out.append((kind, group))
    return out


def unit_span(units, block):
    """묶음들이 차지하는 길이 방향 (시작 u, 끝 u). 블록 사이 틈은 안쪽만 들어간다."""
    from .pattern_cells import cell_size
    cs = [c for _, g in units for c in g]
    return (min(c.center_uv[0] - cell_size(c, block)[0] / 2 for c in cs), max(c.center_uv[0] + cell_size(c, block)[0] / 2 for c in cs))


def lift_units(cells, cell_id, block, need_mm):
    """함께 뺄 묶음들. 스크래퍼 날과 다짐판이 들어가려면 빈 자리 길이가 need_mm 이상이어야 한다.
    세로 한 장(24 mm)은 모자라서 이웃 묶음을 같이 뺀다 (12-28 사용자 "세로 칸도 스크래퍼랑 다짐판이 들어갈 수 있게").
    고른 칸이 든 이어진 묶음들 중 길이가 need_mm 이상인 것에서 블록이 가장 적고, 짧고, 고른 칸이 가운데에 가까운 것.
    반환 [(kind, [칸...]), ...] (길이 방향 순서). 가로 묶음 하나(75 mm)는 그것만 돌려준다."""
    unit_cells(cells, cell_id, block)                       # 없는 칸이면 ValueError
    us = units_along(cells, block)
    k = next(i for i, (_, g) in enumerate(us) if any(c.cell_id == cell_id for c in g))
    mid = float(np.mean([c.center_uv[0] for c in us[k][1]]))
    best = None
    for i in range(k + 1):
        for j in range(k, len(us)):
            a, b = unit_span(us[i:j + 1], block)
            if b - a < need_mm:
                continue
            key = (sum(len(g) for _, g in us[i:j + 1]), round(b - a, 1), abs((a + b) / 2 - mid))
            if best is None or key < best[0]:
                best = (key, us[i:j + 1])
            break                                           # 더 늘리면 블록만 많아짐
    if best is None:
        raise ValueError(f'{cell_id}번 칸 둘레를 모두 빼도 빈 자리가 {need_mm:.0f} mm 가 안 됨')
    return best[1]


def lift_level(level, cfg):
    """depth_step 의 기준면 설정에서 폭 방향 기울기 한계만 회수용으로 바꾼 것."""
    return {**level, 'slope_tol': [level['slope_tol'][0], cfg['level']['slope_tol_y']]}


def finger_room(z, origin, u, v_end, side, width, open_width, f):
    """손가락 하나가 지나갈 자리. 높이 지도 z(1 mm 격자)에서 블록 끝 v_end 의 바깥(side ±1)을 본다.
    반환 (손끝을 이보다 위에 둬야 하는 높이, 깊이가 없는 비율). 벌린 폭에서 물 폭까지 손끝이 호를 그리며 내려오는 것을 따른다."""
    a, b = (int(round(u + k * f['half_u_mm'] - origin[0])) for k in (-1, 1))
    need, empty = -math.inf, 0.0
    for s in np.arange(0.0, (open_width - width) / 2 + 0.5, 1.0):
        lo, hi = max(s, f['edge_skip_mm']), s + f['thick_mm']
        p, q = sorted(v_end + side * k - origin[1] for k in (lo, hi))
        p, q = int(math.floor(p)), int(math.ceil(q))
        if a < 0 or b > z.shape[0] or p < 0 or q > z.shape[1]:
            return math.inf, 1.0
        h = z[a:b, p:q]
        seen = h[np.isfinite(h)]
        empty = max(empty, 1.0 - len(seen) / h.size)
        if len(seen):
            up = tip_rise(min(width + 2 * s, open_width)) - tip_rise(width)      # 이만큼 벌어졌을 때 손끝이 더 높다
            need = max(need, float(np.percentile(seen, 98)) + f['clear_mm'] - up)
    return need, empty


def tool_rz(rx, yaw_deg, near):
    """손가락이 인도 폭 방향(BASE X 에서 90 + yaw)으로 벌어지는 RZ. 반 바퀴 중 near 에 가까운 쪽."""
    rz = rx - (90.0 + yaw_deg)
    rz += 180.0 * round((near - rz) / 180.0)
    return (rz + 180.0) % 360.0 - 180.0


def plan_lift(depths, K, T, cells, res, frame, block, cell_id, cfg, unseen_ok=False, extra=()):
    """잡을 자리와 높이. cells, res: depth_step.measure_aligned 의 결과 (자리를 맞춘 칸, 높이). 못 하면 LiftAbort.
    unseen_ok: 깊이가 안 찍히는 경계석을 사람이 눈으로 확인했음. 그쪽은 finger.unseen_tip_mm 까지만 내려간다.
    extra: 손가락 자리 위로 카메라를 옮겨 더 찍은 (depths, K, T) 들. 첫 사진에서 빈 곳만 이것으로 채운다 (높이 기준은 첫 사진의 이웃 블록 윗면).
    손가락 자리 깊이가 안 보이면 LiftAbort 의 look 에 그 자리 BASE [x, y] 를 담는다."""
    if res['level']['status'] != 'OK':
        raise LiftAbort(f"블록 윗면 기준을 못 찾음 ({res['level']['reason']})")
    kind, group = unit_cells(cells, cell_id, block)
    info = {c['cell_id']: c for c in res['cells']}
    ref, tilt = np.array(res['level']['coef']), None
    if kind == 'V' and info[group[0].cell_id]['status'] != 'OK' and info[group[0].cell_id]['reason'] in ('blocked', 'not_flat') and cfg['grip'].get('lean_bite_mm'):
        tilt = find_lean(depths, K, T, group[0], frame, ref, block, cfg)      # 기운 블록 (12-29)
    for c in group:
        if info[c.cell_id]['status'] != 'OK' and not tilt:
            raise LiftAbort(f"{c.cell_id}번 칸을 볼 수 없거나 비어 있음 ({info[c.cell_id]['status']}, {info[c.cell_id]['reason']})")
    if kind == 'H' and len(group) != 3:
        raise LiftAbort(f'가로 줄이 3장이 아님 ({len(group)}장)')
    g, f = cfg['grip'], cfg['finger']
    u, v = (float(np.mean([c.center_uv[i] for c in group])) for i in (0, 1))
    if tilt:
        u = tilt['u']
    half = g['width_mm'] / 2
    reach = half + (g['open_mm'] - g['width_mm']) / 2 + f['thick_mm'] + 2
    rect = (math.floor(u - f['half_u_mm'] - 2), math.ceil(u + f['half_u_mm'] + 2), math.floor(v - reach), math.ceil(v + reach))
    z = height_map(depths, K, T, frame, ref, rect, 0.0)
    if z is None:
        raise LiftAbort('손가락이 내려갈 자리가 화면 밖')
    for shot in extra:
        z2 = height_map(*shot, frame, ref, rect, 0.0)
        if z2 is not None:
            z = np.where(np.isfinite(z), z, z2)
    if tilt:                                                # 눕혔을 때 바닥 높이가 같은 평평한 블록으로 친다. 무는 높이는 기운 블록의 가운데 위에서
        dev, low, want = {group[0].cell_id: round(tilt['low'] + cfg['place']['block_mm'], 2)}, tilt['top'], g['lean_bite_mm']
    else:
        dev, want = {c.cell_id: info[c.cell_id]['dev_mm'] for c in group}, g['bite_mm']
        low = min(dev[group[0].cell_id], dev[group[-1].cell_id])         # 손끝이 직접 닿는 블록 중 낮은 쪽
    tip, sides = low - want, {}
    for name, side in (('안쪽(도로)', -1), ('바깥쪽', 1)):
        need, empty = finger_room(z, (rect[0], rect[2]), u, v + side * half, side, g['width_mm'], g['open_mm'], f)
        sides[name] = {'tip_above_mm': None if not math.isfinite(need) else round(need, 2), 'empty': round(empty, 2)}
        if need == math.inf:
            raise LiftAbort(f'{name} 손가락 자리가 화면 밖')
        if empty > f['max_empty']:
            if not unseen_ok:
                far = half + (g['open_mm'] - g['width_mm']) / 4 + f['thick_mm'] / 2     # 손가락이 지나갈 자리의 가운데
                raise LiftAbort(f'{name} 손가락 자리의 깊이가 안 보임 (빈 곳 {empty:.0%}). 경계석 위에 물건이 없는 것을 눈으로 보았으면 -p unseen_ok:=true',
                                look=[round(q, 1) for q in frame.to_base(u, v + side * far)])
            need = max(need, f['unseen_tip_mm'])
            sides[name].update(tip_above_mm=round(need, 2), assumed=True)
        tip = max(tip, need)
    bite = low - tip
    shallow = not tilt and g.get('try_bite_mm', 99) <= bite < g['min_bite_mm']      # 깊이 박힘: 얕게라도 한 번 집어 본다 (12-29)
    if bite < g['min_bite_mm'] and not shallow:
        raise LiftAbort(f"경계석이나 물건이 높아 {bite:.1f} mm 밖에 못 묾 (최소 {g['min_bite_mm']} mm): {sides}")
    touch = group[len(group) // 2]
    p, (ox, oy) = cfg['pose'], cfg['pose']['offset_xy']
    (x, y), (tx, ty) = frame.to_base(u, v), frame.to_base(*((u, v) if tilt else touch.center_uv))
    rx, ry = p['orient_xy']
    seen_top = float(ref[0] * tx + ref[1] * ty + ref[2]) + dev[touch.cell_id]       # 카메라로 잰 그 블록 윗면 BASE Z
    return {'kind': kind, 'cells': [c.cell_id for c in group], 'xy': [round(x + ox, 2), round(y + oy, 2)],
            'touch_cell': touch.cell_id, 'touch_xy': [round(tx + ox, 2), round(ty + oy, 2)], 'dev_mm': dev,
            'touch_expect_z': round(seen_top + cfg['touch']['cam_offset_mm'], 2),     # 닿을 TCP Z 예상 (접촉 측정 시작 높이를 정함)
            'tip_mm': round(tip, 2), 'bite_mm': round(bite, 2), 'sides': sides,
            'tcp_from_touch_mm': round(tip - dev[touch.cell_id] - tip_rise(g['width_mm']), 2),      # 닿은 TCP Z + 이 값 = 무는 TCP Z
            'orient': [rx, ry, round(tool_rz(rx, p['yaw_deg'] + frame.yaw_deg, p['rz_near']), 2)],
            'cell_xy': [round(q + d, 2) for q, d in zip(frame.to_base(*[float(np.mean([c.center_uv[i] for c in group])) for i in (0, 1)]), (ox, oy))],      # 다시 깔 자리 (기운 블록은 xy 와 다름)
            **({'tilt_deg': tilt['deg']} if tilt else {}), **({'shallow': True} if shallow else {}),
            # 판에 평평하게 놓인 뒤에는 보통 깊이로 다시 잡도록 낮출 양 (기운 블록과 얕게 문 블록)
            **({'regrip_mm': round(min(0.0, dev[touch.cell_id] - g['bite_mm'] - tip), 2)} if tilt or shallow else {})}


def find_lean(depths, K, T, cell, frame, ref, block, cfg):
    """기운 세로 블록이면 repair_lean.lean 의 결과, 아니면 None."""
    (u, v), (w, long) = cell.center_uv, cell_size(cell, block)
    half = long / 2 - cfg['finger']['edge_skip_mm']
    rect = (math.floor(u - w), math.ceil(u + w), math.floor(v - half), math.ceil(v + half))
    z = height_map(depths, K, T, frame, ref, rect, 0.0)
    return None if z is None else lean(z, rect[0], w, cfg['place']['block_mm'])


def plan_line(plan):
    what = f"가로 {plan['cells']}번 3장" if plan['kind'] == 'H' else f"세로 {plan['cells'][0]}번 1장"
    return (f"{what}: 가운데 X {plan['xy'][0]:.1f}, Y {plan['xy'][1]:.1f}, 무는 깊이 {plan['bite_mm']:.1f} mm "
            f"(손끝 높이 {plan['tip_mm']:+.1f}), 손끝을 둘 수 있는 가장 낮은 높이 "
            + ', '.join(f"{k} {v['tip_above_mm']:+.1f}" + ('(안 보여서 가정)' if v.get('assumed') else '') for k, v in plan['sides'].items()))


def quick(cfg):
    """부분 보수에서 쓰는 설정: repair_lift.yaml 의 quick 을 덮어씀 (다른 프로그램은 원래 값 그대로)."""
    return {k: {**v, **cfg.get('quick', {}).get(k, {})} if isinstance(v, dict) else v for k, v in cfg.items()}


def rise(m):
    """블록을 조금 든 뒤 옮길 높이까지 올라가는 (속도, 가속도)."""
    return m.get('lift_vel', m['slow_vel']), m.get('lift_acc', m['slow_acc'])


def descend_check(robot, x, y, z, o, cfg, log, what):
    """무는 높이 z 바로 위까지 힘을 보며 내려가 본다 (끝나면 z + lift_mm 로 돌아옴. check.stay_free 면 안 막혔을 때 그대로 있음). 반환 (막힌 이유 또는 None, 닿은 높이 - z 또는 None)."""
    c = cfg['check']
    q = robot.probe_z(x, y, z + cfg['move']['lift_mm'], z + c['stop_above_mm'], o, c)
    log.info(f"{what} 확인 하강: {q.reason}" + (f", Z {q.z:.2f}" if q.z is not None else ''))
    if not q.ok and q.reason == 'below_limit':
        return None, None
    if q.z is None:
        return q.reason, None
    return f'{q.reason}, 목표보다 {q.z - z:.1f} mm 위', q.z - z


def put_down(robot, hand, x, y, z, o, cfg, log):
    """쥔 블록을 원래 높이 z 에 내려놓고 위로 빠진다. 바닥에 먼저 닿으면 더 누르지 않고 그 높이에서 놓는다. 반환 놓은 뒤 폭과 높이 차."""
    m = cfg['move']
    fast, slow = (m['vel'], m['acc']), (m['slow_vel'], m['slow_acc'])
    why, over = descend_check(robot, x, y, z, o, cfg, log, '블록을 든 채')
    if why and (over is None or over > cfg['check']['seat_mm']):
        raise LiftAbort(f'제자리에 안 들어감 ({why})', holding=True)
    over = max(0.0, over or 0.0)
    robot.movel([x, y, z + over, *o], *slow)
    w = hand.open(cfg['grip']['open_mm'])
    robot.movel([x, y, z + m['lift_mm'], *o], *slow)
    robot.movel([x, y, m['travel_z'], *o], *fast)
    return {'release_width': round(w, 1), 'seat_over_mm': round(over, 2), 'done': True}


def run_put_back(robot, hand, plan, cfg, log):
    """든 뒤에 멈춘 시험을 이어서 제자리에 놓는다. 든 채 멈춘 높이는 늘 무는 높이 + lift_mm 이다. 자리가 다르면 움직이지 않는다."""
    cur, (x, y), t = robot.current_pos(), plan['xy'], cfg['touch']
    w, (lo, hi) = hand.width(), cfg['grip']['held_mm']
    if not lo <= w <= hi:
        raise LiftAbort(f'블록을 쥐고 있지 않음 (폭 {w:.1f} mm)')
    z = cur[2] - cfg['move']['lift_mm']
    if math.hypot(cur[0] - x, cur[1] - y) > 2.0 or abs(z - t['expect_z'] - plan['tcp_from_touch_mm']) > t['tol_mm']:
        raise LiftAbort(f'든 자리에서 벗어나 있음 (지금 X {cur[0]:.1f}, Y {cur[1]:.1f}, Z {cur[2]:.1f}, 든 자리 X {x:.1f}, Y {y:.1f})', holding=True)
    return {'grip_width': round(w, 1), 'grip_z': round(z, 2), **put_down(robot, hand, x, y, z, plan['orient'], cfg, log)}


def run_lift(robot, hand, plan, cfg, probe, log, dry_run=False, sleep=time.sleep, out=None, spot=None):
    """잡아서 들었다가 제자리에 놓는다. probe: inspect.yaml 의 probe (윗면에 대기). 반환 결과 dict, 실패하면 LiftAbort.
    spot: repair_place.plan_place 결과. 있으면 제자리 대신 도로에 놓고, 도로에 못 놓으면 제자리에 되돌린다.
        spot['orient'] 가 있으면 도로에서는 그 자세로 돌려 놓는다 (적재대 묶음은 비스듬할 수 있음. paving_task/take_three.py).
    out: 결과를 채울 dict. 중단돼도 거기까지의 값이 남는다."""
    g, m, t, o = cfg['grip'], cfg['move'], cfg['touch'], plan['orient']
    (x, y), (tx, ty) = plan['xy'], plan['touch_xy']
    fast, slow = (m['vel'], m['acc']), (m['slow_vel'], m['slow_acc'])
    out = {} if out is None else out
    out['dry_run'] = dry_run
    cur = robot.current_pos()
    if cur[2] < m['travel_z'] - 1.0:                      # 옆으로 가기 전에 제자리에서 위로
        robot.movel([*cur[:2], m['travel_z'], *cur[3:6]], *fast)
    w = hand.close()
    if w > 10.0:
        raise LiftAbort(f'그리퍼가 다 안 닫힘 ({w:.1f} mm): 무언가 쥐고 있는지 확인')
    robot.movel([tx, ty, m['travel_z'], *o], *fast)
    if dry_run:
        robot.movel([tx, ty, plan.get('touch_expect_z', t['expect_z']) + m['hover_mm'], *o], *slow)
        log.info(f"{plan['touch_cell']}번 블록 {m['hover_mm']:.0f} mm 위. 손끝이 블록 가운데 위인지, 손가락이 벌어질 방향이 맞는지 볼 것")
        sleep(m['hover_s'])
        robot.movel([tx, ty, m['travel_z'], *o], *fast)
        if spot:
            o = spot.get('orient', o)
            (px, py), pz = spot['xy'], plan.get('touch_expect_z', t['expect_z']) + spot['road_from_top_mm'] + m['hover_mm']
            robot.movel([px, py, m['travel_z'], *o], *fast)
            robot.movel([px, py, pz, *o], *slow)
            log.info(f"도로에 놓을 자리 {m['hover_mm']:.0f} mm 위. 손끝 둘레 앞뒤·양옆이 비어 있는지 볼 것")
            sleep(m['hover_s'])
            robot.movel([px, py, m['travel_z'], *o], *fast)
        return out

    e = plan.get('touch_expect_z')
    if e is None:                                         # 카메라 예상이 없는 옛 계획
        e, up, down, tol, pr = t['expect_z'], t['above_mm'], t['below_mm'], t['tol_mm'], probe
    else:
        up, down, tol, pr = t['cam_above_mm'], t['cam_below_mm'], t['cam_tol_mm'], dict(probe, probe_vel=t['vel'])
    if t.get('skip') and plan.get('touch_expect_z') is not None:      # 누르지 않고 카메라 높이로 (12-29)
        z = e + plan['tcp_from_touch_mm']
        log.info(f'카메라 높이로 잡음: 윗면 TCP Z {e:.2f} → 무는 TCP Z {z:.2f}')
        hand.open(g['open_mm'])
        robot.movel([x, y, m['travel_z'], *o], *fast)
        why, _ = descend_check(robot, x, y, z, o, cfg, log, '빈손')
        if not why:
            return _grab(robot, hand, plan, z, cfg, log, sleep, out, spot)
        robot.movel([x, y, m['travel_z'], *o], *fast)
        if plan.get('tilt_deg') or plan.get('shallow'):     # 기울거나 깊이 박힌 블록은 누르면 더 나빠짐
            raise LiftAbort(f'내려가는 길이 막힘 ({why}): 손가락이 경계석이나 옆 블록에 닿음')
        log.warn(f'손가락이 막힘 ({why}) → 윗면을 눌러 높이를 다시 잼')
        hand.close()
        robot.movel([tx, ty, m['travel_z'], *o], *fast)
    r = robot.probe_z(tx, ty, e + up, e - down, o, pr)
    top = r.z_contact if r.z_contact is not None else r.z
    if not r.ok or top is None or abs(top - e) > tol:
        robot.movel([tx, ty, m['travel_z'], *o], *fast)
        raise LiftAbort(f"윗면에 닿은 높이가 이상함: {r.reason}, Z {top} (예상 {e} ± {tol})")
    z = top + plan['tcp_from_touch_mm']
    out.update(touch_z=round(top, 2), grip_z=round(z, 2))
    log.info(f"윗면 TCP Z {top:.2f} → 무는 TCP Z {z:.2f}")
    robot.movel([tx, ty, m['travel_z'], *o], *fast)
    hand.open(g['open_mm'])
    robot.movel([x, y, m['travel_z'], *o], *fast)

    why, _ = descend_check(robot, x, y, z, o, cfg, log, '빈손')
    if why:
        robot.movel([x, y, m['travel_z'], *o], *fast)
        raise LiftAbort(f'내려가는 길이 막힘 ({why}): 손가락이 경계석이나 옆 블록에 닿음')
    return _grab(robot, hand, plan, z, cfg, log, sleep, out, spot)


def _soft(robot, hand, plan, z, cfg, log, sleep, out):
    """soft_lift 로 물고 든다. 걸리면 놓고, 경계석에서 조금 떨어지게 덜 깊이 물어 한 번 더. 반환 (폭, 실제로 문 높이, 걸린 이유 또는 None)."""
    g, m, c, o, (x, y) = cfg['grip'], cfg['move'], cfg['soft'], plan['orient'], plan['xy']
    fast = (m['vel'], m['acc'])
    for again in (False, True):
        try:
            w, held, why = close_and_lift(robot, hand, [x, y, z, *o], c, g, m['lift_mm'], log, sleep)
        except Stuck as e:                                  # 닫기 전: 처짐이 크거나 내려가다 막힘
            robot.movel([x, y, m['travel_z'], *o], m['slow_vel'], m['slow_acc'])
            raise LiftAbort(f'물러 내려가다 멈춤: {e}. 블록은 제자리') from None
        if not why:
            return w, held, None
        out.setdefault('stuck', []).append({'z': round(held, 2), 'why': why})
        robot.movel([x, y, z + m['lift_mm'], *o], m['slow_vel'], m['slow_acc'])
        if again:
            break
        z += max(0.0, min(c['retry_up_mm'], plan['bite_mm'] - g['min_bite_mm']))
        log.info(f'덜 깊이 물어 한 번 더: 무는 TCP Z {z:.2f}')
        blocked, _ = descend_check(robot, x, y, z, o, cfg, log, '다시 물러 빈손')
        if blocked:
            why = f'{why} / 다시 내려가는 길이 막힘: {blocked}'
            break
        robot.movel([x, y, z + c['on_mm'], *o], m['slow_vel'], m['slow_acc'])
    robot.movel([x, y, m['travel_z'], *o], *fast)
    return w, held, why


def _grab(robot, hand, plan, z, cfg, log, sleep, out, spot):
    """벌린 채 살펴본 자리에서 무는 높이 z 로 내려가 잡고, 들어서 spot(없으면 제자리)에 놓는다."""
    g, m, o, (x, y) = cfg['grip'], cfg['move'], plan['orient'], plan['xy']
    fast, slow = (m['vel'], m['acc']), (m['slow_vel'], m['slow_acc'])
    soft = cfg.get('soft') or {}
    robot.movel([x, y, z + (soft['on_mm'] if soft.get('use') else 0.0), *o], *slow)
    if soft.get('use'):                                     # 12-30: 닫는 동안과 처음 드는 동안 무르게, 힘을 보며 (조금 위에서 무르게 한 뒤 내려감)
        w, z, stuck = _soft(robot, hand, plan, z, cfg, log, sleep, out)
        if stuck:
            raise LiftAbort(f'들다가 두 번 걸림 ({stuck}). 블록은 제자리에 놓았음 → 경계석 돌기나 옆 블록에 끼었는지 볼 것')
    else:
        w = hand.close()
    out['grip_z'] = round(z, 2)
    out['grip_width'] = round(w, 1)
    log.info(f'잡은 폭 {w:.1f} mm')
    if not g['held_mm'][0] <= w <= g['held_mm'][1]:
        hand.open(g['open_mm'])
        robot.movel([x, y, m['travel_z'], *o], *slow)
        raise LiftAbort(f"잡지 못함 (폭 {w:.1f} mm, 정상 {g['held_mm']})", missed=True)

    robot.movel([x, y, z + m['lift_mm'], *o], *slow)
    log.info(f"{m['lift_mm']:.0f} mm 듦. {m['hold_s']:g}초 동안 몇 장이 들렸는지 볼 것")
    sleep(m['hold_s'])
    w2 = hand.width()
    out['lift_width'] = round(w2, 1)
    lost = abs(w2 - w) > g['slip_mm']
    if lost and plan.get('shallow'):                        # 얕게 물어 빠짐: 남은 것을 제자리에 내려놓고 놓음
        robot.movel([x, y, z, *o], *slow)
        hand.open(g['open_mm'])
        robot.movel([x, y, m['travel_z'], *o], *slow)
        raise LiftAbort(f'깊이 박혀 얕게 물었더니 빠짐 (폭 {w:.1f} → {w2:.1f} mm)', missed=True)
    if lost:
        raise LiftAbort(f'드는 동안 폭이 {w:.1f} → {w2:.1f} mm 로 변함: 블록이 빠졌을 수 있음', holding=True)
    if spot:
        robot.movel([x, y, m['travel_z'], *o], *rise(m))
        w3 = hand.width()
        try:
            if abs(w3 - w) > g['slip_mm']:
                raise PlaceError(f'올리는 동안 폭이 {w:.1f} → {w3:.1f} mm 로 변함')
            try:
                out.update(put_on_road(robot, hand, spot, z, spot.get('orient', o), cfg, log), where='road')
            except PlaceError as e:                         # 12-30 사용자: 판에 못 놓으면 제자리로 돌아가지 말고 든 채 바로 도로로
                w3 = hand.width()
                if not spot.get('spare') or abs(w3 - w) > g['slip_mm']:
                    raise
                log.warn(f"{spot.get('place', '도로')}에 못 놓음 ({e}) → 든 채 바로 도로로")
                out['spare_why'] = str(e)
                out.update(put_on_road(robot, hand, spot['spare'], z, o, cfg, log), where='road')
            if plan.get('regrip_mm'):                       # 다시 깔 때는 평평한 블록을 보통 깊이로
                out.update({k: round(out[k] + plan['regrip_mm'], 2) for k in ('grip_z', 'place_z')})
                if plan.get('tilt_deg'):                    # 모서리로 닿아 손 안에서 돌므로 닿은 높이가 아니라 예상 높이에서 (12-29: 2 mm 깊이 물렸음)
                    out['place_z'] = round(out['place_z'] - min(0.0, out.get('place_over_mm') or 0.0), 2)
            return out
        except PlaceError as e:
            out['road_error'] = str(e)
            log.warn(f'도로에 놓지 못함: {e} → 제자리에 되돌림')
        w3 = hand.width()
        if not g['held_mm'][0] <= w3 <= g['held_mm'][1]:
            raise LiftAbort(f'블록을 놓친 것 같음 (폭 {w3:.1f} mm)', holding=True)
        robot.movel([x, y, m['travel_z'], *o], *fast)
    out.update(put_down(robot, hand, x, y, z, o, cfg, log), where='back')
    return out


def held_low(lifted, spot, r):
    """블록 밑면이 계산보다 손에서 얼마나 낮은지 (기울어 물렸거나 덜 물림). 뺀 블록을 내려놓을 때 예상보다 높게 닿은 양이 그것이다.
    판은 늘 1.5 쯤 낮게 닿아 (판 높이 값이 어긋난 것인지 모름) 높게 닿은 것만 본다."""
    over = lifted.get('place_over_mm')
    if over is None:
        return 0.0
    over = max(0.0, over) if 'place' in spot and not lifted.get('spare_why') else over
    return 0.0 if abs(over) < 0.5 else max(-r['held_max_mm'], min(r['held_max_mm'], over))


def run_reinstall(robot, hand, plan, lifted, spot, bed_off, cfg, log, lay_y=None, force=None):
    """다진 뒤 도로에 둔 블록을 다시 집어 빈 자리에 놓는다. 반환 결과 dict. 못 하면 LiftAbort (holding 이면 블록을 쥔 채).
    plan: 뺄 때의 plan_lift 결과. lifted: 뺄 때의 run_lift 결과 (grip_z, place_xy, place_z).
    spot: 도로에 놓은 자리 (plan_place 결과). bed_off: 다진 뒤 찍은 바닥으로 본 '지금 깔면 이웃보다 몇 mm' (see_bed 의 mean_off_mm).
    놓기는 jhk 브랜치 block_place_stock 처럼, 예상 높이 위에서 힘을 보며 내려가다 닿으면 그 높이에서 벌린다.
    lay_y, force: 처음 놓을 때처럼 인도 가운데 Y 로 내려 붙이고 누름 (seat). 안 주면 뺀 자리에 바로 놓음.
    예상보다 r['high_mm'] 넘게 위에서 닿으면 옆 블록이나 경계석에 걸린 것이라 놓지 않고 도로에 되돌려 놓는다 (jhk PLACE_HIGH_DZ 와 같은 뜻).
    """
    r, m, g = cfg['reinstall'], cfg['move'], cfg['grip']
    fast, slow = (m['vel'], m['acc']), (m['slow_vel'], m['slow_acc'])
    o, (x, y) = plan['orient'], plan.get('cell_xy', plan['xy'])
    y = y if lay_y is None else lay_y
    ro = spot.get('orient', o)                              # 판에는 돌려 놓았을 수 있음. 그 자세로 다시 집음
    (rx, ry), rz = lifted['place_xy'], lifted['place_z']
    out = {}
    # 1. 도로에서 다시 잡기: 놓은 높이 그대로 (손가락이 블록 옆으로 내려감)
    hand.open(g['open_mm'])
    robot.movel([rx, ry, m['travel_z'], *ro], *fast)
    why, _ = descend_check(robot, rx, ry, rz, ro, cfg, log, '도로 블록 잡으러 빈손')
    if why:
        robot.movel([rx, ry, m['travel_z'], *ro], *fast)
        raise LiftAbort(f'도로의 블록을 잡으러 내려가는 길이 막힘 ({why}): 블록이 옮겨졌는지 볼 것')
    robot.movel([rx, ry, rz, *ro], *slow)
    w = hand.close()
    out['grip_width'] = round(w, 1)
    log.info(f'도로에서 다시 잡은 폭 {w:.1f} mm')
    if not g['held_mm'][0] <= w <= g['held_mm'][1]:
        hand.open(g['open_mm'])
        robot.movel([rx, ry, m['travel_z'], *ro], *slow)
        raise LiftAbort(f"도로에서 잡지 못함 (폭 {w:.1f} mm, 정상 {g['held_mm']})")
    robot.movel([rx, ry, rz + m['lift_mm'], *ro], *slow)
    if abs(hand.width() - w) > g['slip_mm']:
        raise LiftAbort(f'드는 동안 폭이 변함 ({w:.1f} → {hand.width():.1f} mm): 블록이 빠졌을 수 있음', holding=True)
    robot.movel([rx, ry, m['travel_z'], *ro], *rise(m))

    # 2. 빈 자리에 내리기
    shift = bed_off - float(np.mean([float(v) for v in plan['dev_mm'].values()]))
    held = held_low(lifted, spot, r)                        # 블록이 손에 그만큼 낮게 물려 있음 (12-30 15:08 실제: 도로에서도 빈 자리에서도 3.3 높게 닿음)
    z = lifted['grip_z'] + shift + held
    out.update(expect_z=round(z, 2), bed_shift_mm=round(shift, 2), held_mm=round(held, 2))
    robot.movel([x, y, m['travel_z'], *o], *fast)
    stay = bool(cfg['place'].get('stay'))                   # 닿으면 올라갔다 오지 않고 바로 놓음 (12-28 사용자)
    check = dict(cfg['check'], stay=True) if stay else cfg['check']

    def lower(x, y):
        q = robot.probe_z(x, y, z + r['above_mm'], z - r['below_mm'], o, check)
        log.info(f'빈 자리에 내리기: {q.reason}' + (f', Z {q.z:.2f}' if q.z is not None else '') + f' (예상 {z:.2f}, 뺄 때보다 {shift:+.2f}, 손에 낮게 물린 양 {held:+.1f})')
        return q, None if q.z is None else q.z - z

    def lift_up():
        robot.movel([*robot.current_pos()[:2], z + r['above_mm'], *o], *slow)
    (x0, y0), tried = (x, y), []
    q, off = lower(x, y)
    if q.ok and off is not None and off > r['high_mm']:     # 걸림: 되돌리지 않고 조금씩 옮겨 다시, 그래도 안 되면 가장 낮게 닿은 자리에 그냥 놓음 (12-30 사용자 "그냥 놔야지")
        tried.append((off, x, y))
        for dx, dy in r['shifts']:
            lift_up()
            log.info(f'예상보다 {off:+.1f} mm 에서 닿음 → 앞뒤 {dx:+.1f}, 옆 {dy:+.1f} mm 옮겨 다시')
            x, y = x0 + dx, y0 + dy
            q, off = lower(x, y)
            if not q.ok or off is None:
                break
            tried.append((off, x, y))
            if off <= r['high_mm']:
                break
        low = min(tried)
        if q.ok and off is not None and off > r['high_mm'] and low[0] <= r['drop_mm']:
            if (x, y) != low[1:]:
                lift_up()
                x, y = low[1:]
                q, off = lower(x, y)
            if q.ok and off is not None and off <= r['drop_mm']:
                log.warn(f'옮겨 봐도 {off:+.1f} mm 높음 → 그대로 놓고 위에서 누름. 마지막 사진으로 판정')
                out['forced'] = True
    out['tries'] = len(tried) or 1
    if q.ok and off is not None and off >= -r['below_mm'] and (off <= r['high_mm'] or out.get('forced')):
        if force is not None:
            out.update(seat(robot, hand, force, dict(plan, held_mm=held), [x, y, q.z], cfg, log), seat_z=round(q.z, 2), seat_over_mm=round(off, 2), where='gap', done=True)
            return out
        if not stay:
            robot.movel([x, y, q.z, *o], *slow)
        out['release_width'] = round(hand.open(g['open_mm']), 1)
        robot.movel([x, y, q.z + m['lift_mm'], *o], *slow)
        robot.movel([x, y, m['travel_z'], *o], *fast)
        out.update(seat_z=round(q.z, 2), seat_over_mm=round(off, 2), where='gap', done=True)
        log.info(f'빈 자리에 놓음 (예상보다 {off:+.2f} mm)')
        return out
    why = (f'예상보다 {off:+.1f} mm 에서 닿음: 옆 블록이나 경계석에 걸림' if off is not None and off > 0
           else f'예상보다 {r["below_mm"]:.0f} mm 아래까지 안 닿음 ({q.reason})')
    out['gap_error'] = why
    log.warn(f'빈 자리에 놓지 않음: {why} → 도로에 되돌림')
    robot.movel([x, y, m['travel_z'], *o], *slow)
    try:
        out.update(put_on_road(robot, hand, dict(spot, xy=[rx, ry], tcp_from_grip_mm=0.0), rz, ro, cfg, log), where='road')
    except PlaceError as e:
        raise LiftAbort(f'빈 자리에도 도로에도 못 놓음 ({why} / {e})', holding=True)
    raise LiftAbort(f'다시 깔지 못하고 도로에 되돌려 놓음: {why}')


def seat(robot, hand, force, plan, at, cfg, log):
    """바닥에 닿은 자리 at 에서 조금 들어 옆·앞으로 살살 붙이고, 놓고, 블록마다 위에서 누른다 (block_place_stock 의 drop_in, press_in 순서)."""
    c, g, m, o, (x, y, z) = cfg['lay'], cfg['grip'], cfg['move'], plan['orient'], at
    slow, up = (m['slow_vel'], m['slow_acc']), z + c['up_mm']
    robot.movel([x, y, up, *o], *slow)
    out = {}
    for name, axis, far in (('옆', 1, math.copysign(c['side_mm'], y)), ('앞', 0, -c['back_mm'])):      # 아래쪽 인도는 -Y, 위쪽은 +Y 벽에 맞춤
        rest, goal = force.rest(), [x, y]
        goal[axis] += far
        try:
            force.move([*goal, up, *o], c['vel'], rest, c['push_n'], f'{name}으로 붙이기')
            x, y = goal
        except PushAbort as e:
            if force.peak <= c['push_n']:
                raise LiftAbort(str(e), holding=True) from None
            now = list(robot.current_pos()[:2])             # 닿았음: 조금 떼고 그 자리에
            now[axis] -= math.copysign(c['off_mm'], far)
            now[1 - axis] = (x, y)[1 - axis]
            x, y = now
            robot.movel([x, y, up, *o], *slow)
    out.update(seat_xy=[round(x, 2), round(y, 2)], release_width=round(hand.open(g['open_mm']), 1))
    top = z + g['bite_mm'] + tip_rise(g['width_mm']) - plan.get('held_mm', 0.0)       # 다문 손끝이 윗면에 닿을 TCP Z
    robot.movel([x, y, top + 30.0, *o], *slow)
    hand.close()
    n, tops = len(plan['cells']), []
    p = dict(cfg['check'], contact_n=c['press_n'], stay_free=False)
    for i in range(n):
        yi = y + (i - (n - 1) / 2) * g['width_mm'] / n
        q = robot.probe_z(x, yi, top + 12.0, top - 5.0, o, p)
        tops.append(None if q.z is None else round(q.z, 2))
        robot.movel([x, yi, top + 12.0, *o], *slow)
    out['press_z'] = tops
    robot.movel([x, y, m['travel_z'], *o], m['vel'], m['acc'])
    log.info(f'빈 자리에 놓음 X {x:.1f}, Y {y:.1f}, 누른 높이 {tops} (예상 {top:.1f})')
    return out


def compare(before, after, moved_mm, taken=()):
    """전후 칸 높이. 반환 [{'cell_id', 'before', 'after', 'diff', 'moved', 'taken'}]. 한쪽이라도 못 재면 diff 는 None, moved 는 True.
    taken: 빼낸 칸. 비어 있어야 정상이라 블록이 그대로 보일 때 moved 가 True."""
    b, a = ({c['cell_id']: c['dev_mm'] if c['status'] == 'OK' else None for c in r['cells']} for r in (before, after))
    out = []
    for i in sorted(b):
        d = None if b[i] is None or a.get(i) is None else round(a[i] - b[i], 2)
        out.append({'cell_id': i, 'before': b[i], 'after': a.get(i), 'diff': d, 'taken': i in taken,
                    'moved': a.get(i) is not None if i in taken else d is None or abs(d) > moved_mm})
    return out
