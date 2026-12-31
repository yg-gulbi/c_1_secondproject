"""07-2 블록을 뺀 자리를 다짐판으로 다지는 시험의 계산과 동작 순서. ROS 없음 (로봇·그리퍼는 넘겨받는다). 길이 mm.

두드리기는 1차에서 쓰던 tamp_flat 의 tap_plate 를 그대로 쓴다. 여기서는 어디에 대고, 어떤 때 하지 않을지를 정한다.
높이는 이웃 블록 윗면이 0 이다.
"""
import math
import time

import numpy as np

from .plate_cover import EdgeAbort, cover
from .plate_touch import FeelError, find_ys
from .repair_next import KEYS
from .repair_scrap import PushAbort, pick, put, travel_z, zero_from_camera
from .tamp_flat import tap_plate


def setup(cfg, push_cfg, flat_cfg):
    """repair_scrap 의 집기·꽂기에 넘길 설정: 이동·힘은 스크래퍼와 같고, 집는 물건만 다짐판."""
    rack = flat_cfg['tamper']['rack_pose']
    return {'move': dict(push_cfg['move'], travel_z=cfg['travel_z'], slow_vel=cfg['plate']['slow_vel']), 'force': push_cfg['force'],
            'scraper': dict(cfg['plate'], dock=[*rack[:2], rack[2] + cfg['plate']['grip_up_mm'], *rack[3:]],
                            put=flat_cfg['tamper'].get('put_pose'))}


def why_not(view, judge):
    """다지면 안 되는 이유. 없으면 None. 더 밀 여지가 있는지는 따지지 않는다 (전후를 재는 시험이라 사람이 때를 고른다)."""
    if view['short']:
        return f"빈 자리가 뺀 블록들보다 {view['short_mm']:.0f} mm 짧음: 이웃 블록이 밀려 들어왔는지 볼 것"
    if abs(view['mean_off_mm']) > judge['volume_mm']:
        return f"바닥 평균이 목표보다 {view['mean_off_mm']:+.1f} mm: 자갈 양부터 맞출 것"
    over = [k for k in KEYS if view['before'][k] > judge['tamp'][k]]
    if over:
        return '높이 차가 다짐판에 맡기기에는 큼 (' + ', '.join(f"{k} {view['before'][k]:.1f} > {judge['tamp'][k]:.1f}" for k in over) + '): 먼저 밀 것'
    return None


def curb_mid(depths, K, T, frame, gap):
    """빈 자리 양쪽 경계석 안쪽 면을 깊이에서 직접 재서 인도 가운데의 Y (카메라가 본 값). 못 재거나 폭이 이상하면 None.
    12-28 16:38 실제: 이웃 블록 자리로 짐작한 가운데가 약 2 mm +Y 로 치우쳐(블록은 +Y 경계석에 붙여 놓음) 멀쩡한 인도를 옮겨졌다고 보고 멈춤."""
    z = np.median(np.asarray(depths, float), 0)
    v, u = np.nonzero(z > 0)
    d = z[v, u]
    c = np.stack([(u - K[0, 2]) / K[0, 0] * d, (v - K[1, 2]) / K[1, 1] * d, d], 1)
    p = c @ np.asarray(T)[:3, :3].T + np.asarray(T)[:3, 3]
    um, vm = (gap.u0 + gap.u1) / 2, (gap.v0 + gap.v1) / 2
    x, y = (float(q) for q in frame.to_base(um, vm))
    half = (gap.u1 - gap.u0) / 2 - 10
    p = p[(abs(p[:, 0] - x) < half) & (abs(p[:, 1] - y) < 50)]
    floor = p[abs(p[:, 1] - y) < 25, 2]
    if len(floor) < 500:
        return None
    top, got = float(np.median(floor)) + 4.5, []                    # 경계석은 바닥보다 약 9 높음: 그 절반
    ys = np.arange(y - 48, y + 48, 0.5)
    for a in np.arange(x - half, x + half - 4, 5.0):
        q = p[(p[:, 0] >= a) & (p[:, 0] < a + 5)]
        h = np.array([np.median(q[m, 2]) if (m := abs(q[:, 1] - t) < 0.8).sum() > 5 else np.nan for t in ys])
        lo, hi = ys[(ys < y - 25) & (h > top)], ys[(ys > y + 25) & (h > top)]
        if len(lo) and len(hi) and 76 <= hi.min() - lo.max() <= 88:
            got.append((lo.max() + hi.min()) / 2)
    return float(np.median(got)) if len(got) >= 5 else None


def plan_tamp(view, frame, cfg, offset_xy, area_y, shift=(0.0, 0.0), x_range=None, mid_y=None):
    """see_bed 의 결과 → 판을 댈 자리와 높이. 판이 안 들어가면 PushAbort.
    X 는 카메라로 본 빈 자리의 가운데, Y 는 인도 가운데(area_y). offset_xy: 카메라가 본 자리 → 로봇 자리. shift: 사용자가 더한 dx, dy.
    x_range: 판 가운데가 갈 수 있는 X (로봇으로 잰 인도 양 끝 벽에서 구함). 줄 끝 칸은 카메라로 본 가운데가 이보다 바깥이라 벽 쪽으로 당긴다.
    mid_y: curb_mid 로 직접 잰 인도 가운데. 없으면 빈 자리의 계산한 가운데로 확인한다.
    빈 자리가 판보다 길어 끝에 판이 안 닿는 폭이 plate.edge_mm 를 넘으면 (세로 칸 옆 가로 묶음까지 뺀 약 100 mm) 판을 여러 자리에 댄다:
    양 끝에서 clear_mm 떨어진 두 자리 사이를 plate.step_mm 이하 간격으로 나눔. 반환의 spots 가 댈 자리들이고 xy 는 그 첫 자리."""
    p = cfg['plate']
    gap, size, need = view['gap'], view['gap'].size, p['size_mm']
    room = [(float(a) - b) / 2 for a, b in zip((size[0], p['width_mm']), need)]
    if min(room) < p['clear_mm']:
        raise PushAbort(f'빈 자리 {size[0]:.0f} x {size[1]:.0f} 에 다짐판 {need[0]:.0f} x {need[1]:.0f} 이 들어가기에 좁음')
    vm = (gap.v0 + gap.v1) / 2
    x, y = frame.to_base((gap.u0 + gap.u1) / 2, vm)
    seen_y, bed = float(y if mid_y is None else mid_y) + offset_xy[1], view['bed']
    if abs(seen_y - area_y) > p['y_tol_mm']:
        raise PushAbort(f'카메라로 본 인도 가운데 Y {seen_y:.1f} 가 정해 둔 {area_y:.1f} 과 다름: 인도 판이나 카메라가 옮겨졌는지 볼 것')
    seen_x = float(x) + offset_xy[0]
    if room[0] <= p['edge_mm']:
        us = [(gap.u0 + gap.u1) / 2]
    else:
        a, b = gap.u0 + p['clear_mm'] + need[0] / 2, gap.u1 - p['clear_mm'] - need[0] / 2
        us = list(np.linspace(a, b, int(math.ceil((b - a) / p['step_mm'])) + 1))
    seen = [float(frame.to_base(u, vm)[0]) + offset_xy[0] for u in us]
    want = [min(max(s, x_range[0]), x_range[1]) if x_range else s for s in seen]
    a, b = (frame.to_base(u, vm)[0] + offset_xy[0] for u in (gap.u0, gap.u1))
    side = [round(min(want) - need[0] / 2 - min(a, b), 1), round(max(a, b) - max(want) - need[0] / 2, 1)]       # 카메라로 본 빈 자리 양 끝까지 (-X 쪽, +X 쪽)
    spots = [[round(w + shift[0], 2), round(area_y + shift[1], 2)] for w in want]
    ends = [round(min(a, b) + shift[0], 2), round(max(a, b) + shift[0], 2)]               # 빈 자리 양 끝 (로봇 X). 판을 붙일 때 씀
    pulled = max((w - s for w, s in zip(want, seen)), key=abs)
    return {'xy': spots[0], 'spots': spots, 'ends_x': ends, 'seen_y': round(seen_y, 2), 'seen_x': round(seen_x, 2), 'pulled_mm': round(pulled, 2), 'side_x_mm': side, 'orient': [round(float(frame.yaw_deg), 2), 180.0, 0.0],
            'room_mm': [round(q, 1) for q in room], 'bed_mean_mm': round(float(bed.mean()), 2), 'bed_top_mm': round(float(bed.max()), 2),
            'top_off_mm': view['top_off_mm']}


def plan_line(p):
    pull = '' if not p.get('pulled_mm') else f" (카메라로 본 가운데에서 {p['pulled_mm']:+.1f} mm: 로봇으로 잰 벽에서 여유를 두려고 당김)"
    side = '' if 'side_x_mm' not in p else f", 카메라로 본 빈 자리 끝까지 -X 쪽 {p['side_x_mm'][0]:.1f}, +X 쪽 {p['side_x_mm'][1]:.1f}"
    spots = p.get('spots') or [p['xy']]
    at = (f"X {p['xy'][0]:.1f}, Y {p['xy'][1]:.1f} 에 댐" if len(spots) == 1 else
          f"{len(spots)}자리 (X " + ', '.join(f'{s[0]:.1f}' for s in spots) + f", Y {p['xy'][1]:.1f}) 에 차례로 댐 (빈 자리가 판보다 김)")
    return (f"다짐판을 {at}{pull}. 간격은 한쪽 X {p['room_mm'][0]:.1f}, Y {p['room_mm'][1]:.1f} mm{side}, "
            f"바닥 평균 {p['bed_mean_mm']:.1f}, 가장 솟은 자갈 {p['bed_top_mm']:.1f} mm")


def edge_xs(plan, ecfg, cfg, walls=None):
    """판을 양 끝 블록(또는 벽)에 붙여 다질 때의 판 가운데 X 들 (로봇). 빈 자리가 판 + 양쪽 틈보다 길면 양 끝 두 자리 이상,
    아니면 가운데 한 자리. 끝은 plate_cover 가 카메라로 다시 맞춘다. walls: 인도 양 끝 벽 X (tamp_flat.yaml wall_x).
    줄 끝 칸은 카메라로 본 빈 자리가 벽 너머까지 잡히므로 벽 안으로 줄인다."""
    half, t = cfg['plate']['size_mm'][0] / 2, ecfg['target_mm']['block']
    lo, hi = plan['ends_x']
    if walls:
        lo, hi = max(lo, walls[0]), min(hi, walls[1])
    a, b = lo + t + half, hi - t - half
    if b - a <= ecfg['tol_mm']:
        return [round((lo + hi) / 2, 2)]
    n = int(math.ceil((b - a) / cfg['plate']['step_mm'])) + 1
    return [round(float(q), 2) for q in np.linspace(a, b, n)]


def x_range(flat, area_cfg=None):
    """tamp_flat.yaml 의 벽과 여유로 판 가운데 X 범위. 1차 실물: 실제 벽이 설정보다 2 mm 안쪽이라 여유 1 이면 판이 벽 윗면에 얹힘."""
    w, m, half = flat['wall_x'], flat['wall_margin_mm'], 35.0
    return w[0] + half + m, w[1] - half - m


def _touch(robot, x, y, o, zero, plan, cfg, flat, what):
    """판을 바닥에 대서 잰 TCP Z. 걸렸거나 안 닿으면 PushAbort (판은 빈 자리 위에 올라와 있다)."""
    low = plan['bed_mean_mm'] - cfg['below_mm']
    r = robot.probe_z(x, y, zero + cfg['start_mm'], zero + low, o, flat['probe'])
    if not r.ok or r.z is None:
        raise PushAbort(f"{what}: 판이 바닥에 닿지 않음 ({r.reason}). 계산으로는 블록 윗면 아래 {-low:.0f} mm (TCP Z {zero + low:.1f}) 까지 내려감. 눈으로 보기에 떠 있으면 repair_tamp.yaml 의 zero.tcp_z 가 틀린 것")
    h = r.z - zero
    if h > min(plan['bed_top_mm'] + cfg['snag_mm'], cfg['wall_mm']):
        raise PushAbort(f"{what}: 판이 {h:+.1f} mm 에서 닿음 (가장 솟은 자갈 {plan['bed_top_mm']:.1f}). 블록이나 경계석에 걸린 것으로 보임 → dry_run 으로 간격을 보고 dx, dy 로 옮길 것")
    return r.z


def tap_cfg(cfg, flat, x=None):
    """1차 두드리기 설정(tamp_flat.yaml tap) 위에 repair_tamp.yaml tap 을 덮어쓴다. 1차 파일은 그대로 둔다.
    x (판 가운데) 가 far.from_x 보다 멀면 far.tap 도 덮어쓴다: 끝 줄은 약하게."""
    far = cfg.get('far') or {}
    return {**flat['tap'], **(cfg.get('tap') or {}), **(far['tap'] if far and x is not None and x > far['from_x'] else {})}


def tamp_spot(robot, plan, zero, cfg, flat, log, out):
    """대기 → 두드리기 → 다시 대기. 로봇이 멈춘 경우만 holding 으로 PushAbort."""
    (x, y), o = plan['xy'], plan['orient']
    z = _touch(robot, x, y, o, zero, plan, cfg, flat, '두드리기 전')
    out['plate_before_mm'] = round(z - zero, 2)
    log.info(f"판이 닿은 높이 {z - zero:.1f} mm. 두드리기 시작")
    tap = tap_cfg(cfg, flat, x)
    if tap['depth_mm'] < tap_cfg(cfg, flat)['depth_mm']:
        log.info(f"끝 줄이라 약하게: 닿은 높이에서 {tap['depth_mm']:.1f} mm 까지, {tap['abort_force_n']:.0f} N 을 넘으면 그만둠")
    t = tap_plate(robot, x, y, z, o, tap, zero + plan['bed_mean_mm'] - cfg['below_mm'], log)
    out.update(taps=t.taps, force_n=round(t.peak_force, 1), tap_reason=t.reason)
    if not t.ok:
        stopped = t.reason.startswith('move_fail')
        raise PushAbort(f'두드리기 중단: {t.reason} (최대 {t.peak_force:.1f} N)' + (' → 펜던트 알람 확인' if stopped else ''), holding=stopped)
    out['plate_after_mm'] = round(_touch(robot, x, y, o, zero, plan, cfg, flat, '두드린 뒤') - zero, 2)
    out['plate_settle_mm'] = round(out['plate_before_mm'] - out['plate_after_mm'], 2)
    log.info(f"{t.taps}번 두드림, 최대 {t.peak_force:.1f} N, 판이 {out['plate_settle_mm']:.1f} mm 내려감")


def tamp_feel(robot, plan, zero, cfg, flat, log, c, spots):
    """정해 둔 자리로 내려 홈 안에 들어간 것을 확인 → 양쪽 경계석을 살살 대 봄 → 붙인 자리마다 두드림 (plate_touch.py).
    못 찾거나 붙인 자리에서 걸리면 정해 둔 자리에서 한 번. spots 에 자리별 결과를 더한다."""
    (x, y), o = plan['xy'], plan['orient']
    z = _touch(robot, x, y, o, zero, plan, cfg, flat, '옆을 대 보기 전')          # 걸리면 여기서 PushAbort. 끝나면 (x, y) 위
    ys, top, slow = [y], robot.current_pos()[2], flat['probe']['probe_vel']
    try:
        robot.movel([x, y, z + c['up_mm'], *o], slow, slow)
        ys = find_ys(robot, x, y, z + c['up_mm'], o, c, log)
    except FeelError as e:
        log.warn(f'{e} → 정해 둔 자리에서 한 번 두드림')
    robot.movel([x, y, max(top, zero + cfg['start_mm']), *o], slow, slow)       # 정해 둔 자리에서 곧게 올라옴
    done = 0
    for yi in ys:
        spots.append({'xy': [x, yi], 'feel_y': ys})
        try:
            tamp_spot(robot, dict(plan, xy=[x, yi]), zero, cfg, flat, log, spots[-1])
            done += 1
        except PushAbort as e:
            if e.holding or 'taps' in spots[-1]:                # 로봇이 멈췄거나 두드리다 멈춘 것은 이어서 하지 않음
                raise
            spots[-1]['why'] = str(e)
            log.warn(f'Y {yi:.1f} 에서는 두드리지 않음: {e}')
    if not done and ys != [y]:
        spots.append({'xy': [x, y]})
        tamp_spot(robot, plan, zero, cfg, flat, log, spots[-1])


def run_tamp(robot, hand, watch, plan, cfg, push_cfg, flat, log, dry_run=False, sleep=time.sleep, out=None, edge=None, feel=None):
    """다짐판 집기 → 다지기(dry_run 이면 위에 떠 있기) → 거치대에 놓기. 중단돼도 로봇이 움직일 수 있으면 판은 놓고 PushAbort.
    edge: {'see': see(tag), 'cfg': plate_edge.yaml, 'nominal': 카메라 좌표의 대략 자리, 'offset': offset_xy} 를 주면
    카메라로 보며 판을 경계석·옆 블록에 붙여 X 자리마다 두 번 다진다 (plate_cover.py).
    feel: plate_edge.yaml 의 touch 를 주면 양쪽 경계석을 살살 대 보고 두 번 (tamp_feel). 둘 다 없으면 전처럼 정한 자리에서 한 번씩."""
    out = {} if out is None else out
    out['dry_run'] = dry_run
    c = setup(cfg, push_cfg, flat)
    m, o = c['move'], plan['orient']
    spots = plan.get('spots') or [plan['xy']]
    if edge:
        spots = [[x, plan['xy'][1]] for x in edge_xs(plan, edge['cfg'], cfg, flat['wall_x'])]
    highs, zero = [travel_z(x, y, m) for x, y in spots], zero_from_camera(plan, cfg)      # 못 하는 자리나 높이면 판을 집기 전에 멈춘다
    if edge and min(highs) < zero + edge['cfg']['view_mm']:
        raise PushAbort(f"먼 자리라 판을 블록 윗면 {edge['cfg']['view_mm']:.0f} mm 위로 올려 찍을 수 없음 → -p edge:=false")
    out['zero_z'] = round(zero, 2)
    out['grip_width'] = round(pick(robot, hand, watch, c, log), 1)
    why = None
    try:
        if edge:
            robot.movel([*spots[0], highs[0], *o], m['vel'], m['acc'])
            out['edge_xs'] = [x for x, _ in spots]
            try:
                cover(robot, edge['see'], [x for x, _ in spots], plan['xy'][1], o, zero, edge['cfg'], edge['nominal'], edge['offset'],
                      lambda x, y, r: tamp_spot(robot, dict(plan, xy=[x, y]), zero, cfg, flat, log, r), log, out, dry_run, sleep, end='block')
            except EdgeAbort as e:
                raise PushAbort(str(e)) from None
            spots = []
        for k, ((x, y), high) in enumerate(zip(spots, highs)):
            if k:                                           # 앞 자리에서 판을 곧게 올린 뒤 옆으로
                robot.movel([*robot.current_pos()[:2], min(highs[k - 1], high), *o], m['mid_vel'], m['mid_vel'])
                log.info(f'다짐판 {k + 1}/{len(spots)}번째 자리 X {x:.1f}')
            robot.movel([x, y, high, *o], m['vel'], m['acc'])
            if dry_run:
                robot.movel([x, y, zero + cfg['hover_mm'], *o], m['mid_vel'], m['mid_vel'])
                log.info(f"판 바닥이 블록 윗면 {cfg['hover_mm']:.0f} mm 위. 네 변이 모두 빈 자리 안쪽에 있는지, 간격이 양쪽 비슷한지 볼 것")
                sleep(m['hover_s'])
            elif feel:
                tamp_feel(robot, dict(plan, xy=[x, y]), zero, cfg, flat, log, feel, out.setdefault('spots', []))
            elif len(spots) == 1:
                tamp_spot(robot, plan, zero, cfg, flat, log, out)
            else:
                out.setdefault('spots', []).append({'xy': [x, y]})
                tamp_spot(robot, dict(plan, xy=[x, y]), zero, cfg, flat, log, out['spots'][-1])
        if (edge or feel or len(spots) > 1) and not dry_run:      # 여러 자리면 평균 (내려간 양) 과 합 (횟수), 최대 (힘)
            got = [g for g in out.get('spots', []) if 'plate_settle_mm' in g]
            if not got:
                raise PushAbort('다진 자리가 없음')
            out.update(taps=sum(g['taps'] for g in got), force_n=max(g['force_n'] for g in got), tap_reason=got[-1]['tap_reason'],
                       **{k: round(float(np.mean([g[k] for g in got])), 2) for k in ('plate_before_mm', 'plate_after_mm', 'plate_settle_mm')})
    except PushAbort as e:
        if e.holding:
            raise
        why = str(e)
        log.warn(f'{why} → 다짐판을 놓고 끝냄')
    try:
        put(robot, hand, watch, c, log)
    except PushAbort as e:
        raise PushAbort(f'{why + " / " if why else ""}{e}', holding=True) from None
    if why:
        raise PushAbort(why)
    return out


def tamp_result(before, after, same_rates, settle_mm):
    """before, after: see_bed 의 결과. same_rates: 같은 자리로 본 뒤의 높이 차. 반환 기록 dict."""
    return {'before': before['before'], 'after': same_rates, 'camera_settle_mm': round(float(before['bed'].mean() - after['same'].mean()), 2),
            'plate_settle_mm': settle_mm, 'mean_off_mm': after['mean_off_mm']}


def result_lines(r):
    b, a = r['before'], r['after']
    return [f"구역 높이 차이 {b['flat_mm']:.1f} → {a['flat_mm']:.1f}, 솟은 곳 {b['high_mm']:.1f} → {a['high_mm']:.1f}, 파인 곳 {b['low_mm']:.1f} → {a['low_mm']:.1f} mm",
            f"바닥이 내려간 양: 카메라 {r['camera_settle_mm']:.1f}, 판 {r['plate_settle_mm']:.1f} mm",
            f"지금 블록을 깔면 평균으로 이웃보다 약 {r['mean_off_mm']:+.1f} mm"]
