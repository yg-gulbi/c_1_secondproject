"""남은 블록 줄을 다문 손끝으로 밀기 (12-30 사용자 "밀고 다진 다음에 끝에서부터 다시 미는"). ROS 없음. 길이 mm, 힘 N.

widen: 블록을 뺀 빈 자리 안에서 남은 줄을 먼 쪽(+X) 벽으로 밀어 자리를 넓힌다. 다짐판이 한쪽 1.5 mm 남짓한 자리에 걸리지 않게.
close_row: 다시 깐 뒤 먼 쪽 끝에서 줄 전체를 로봇 쪽(-X)으로 밀어 틈을 없앤다. 끝 경계석이 블록보다 5~6 mm 낮아 손끝을 경계석 위에 두고
블록 끝면을 민다 (block_place_stock 의 off_curb 와 같은 방식). 끝 바깥은 높이 들면 팔이 안 닿으므로 low_mm 높이로만 다닌다.
"""
import time

import numpy as np

from .pattern_cells import cell_size


class RowError(RuntimeError):
    """밀지 못함. 손은 비어 있고 위로 올라와 있다."""


def _span(c, block):
    w = cell_size(c, block)[0] / 2
    return c.center_uv[0] - w, c.center_uv[0] + w


def _middle_first(cells):
    """폭 방향 가운데 칸부터. 가운데를 밀면 뒤의 세로 줄이 곧게 밀린다."""
    m = float(np.mean([c.center_uv[1] for c in cells]))
    return sorted(cells, key=lambda c: abs(c.center_uv[1] - m))


def plan_widen(cells, gone, frame, block, coef, cfg):
    """빈 자리 옆 +X 쪽 줄의 칸마다 {'cell', 'xy': 손끝이 내려갈 곳, 'face': 블록 면까지, 'z'}. 그쪽에 블록이 없으면 []."""
    hole = [_span(c, block) for c in cells if c.cell_id in gone]
    u0, u1 = min(a for a, _ in hole), max(b for _, b in hole)
    rest = [c for c in cells if c.cell_id not in gone and _span(c, block)[0] > u1 - 5.0]
    if not rest or u1 - u0 < 2 * cfg['tip_x_mm'] + 2 * cfg['clear_mm']:
        return []
    near = min(_span(c, block)[0] for c in rest)
    return [_one(c, frame, (u0 + u1) / 2, u1 - (u0 + u1) / 2 - cfg['tip_x_mm'], coef, cfg, cfg['widen'])
            for c in _middle_first([c for c in rest if _span(c, block)[0] < near + 5.0])]


def plan_close(cells, frame, block, coef, cfg):
    """먼 쪽 끝 줄의 칸마다. 손끝은 끝 경계석 위로 내려간다."""
    end = max(_span(c, block)[1] for c in cells)
    c0 = cfg['close']
    return [_one(c, frame, end + cfg['tip_x_mm'] + c0['out_mm'], c0['out_mm'], coef, cfg, c0)
            for c in _middle_first([c for c in cells if _span(c, block)[1] > end - 5.0])]


def _one(c, frame, u, face, coef, cfg, part):
    x, y = (float(q) for q in frame.to_base(u, c.center_uv[1]))
    bx, by = frame.to_base(*c.center_uv)
    top = float(coef[0] * bx + coef[1] * by + coef[2]) + cfg['cam_offset_mm']      # 다문 손끝이 그 블록 윗면에 닿는 TCP Z
    return {'cell': c.cell_id, 'xy': [round(x, 2), round(y, 2)], 'face': round(float(face), 2), 'reach': float(part['reach_mm']), 'top': round(top, 2), 'z': round(top - part['below_mm'], 2)}


def push_x(robot, at, o, sign, face, limit, c, log, what, reach=0.0, sleep=time.sleep, clock=time.monotonic):
    """at (x, y, z) 에서 순응으로 sign 쪽 X 로 민다. face: 블록 면까지 예상 거리, reach: 그보다 더 찾아가는 거리. 닿은 뒤 limit 만큼 밀었거나 힘이 push_n 이면 멈추고 조금 물러난다.
    반환 {'touched', 'moved_mm', 'force_n', 'why'}."""
    dr, (x, y, z) = robot.dr, at
    goal = [x + sign * (face + reach + limit + c['spare_mm']), y, z, *o]
    why = robot.ws.check(goal)
    if why:
        raise ValueError(f'이동 거부 (SR-S06): {why}')
    out = {'touched': None, 'moved_mm': 0.0, 'force_n': 0.0, 'why': '블록에 안 닿음'}
    dr.set_ref_coord(dr.DR_BASE)
    dr.task_compliance_ctrl(c['stiffness'])
    try:
        sleep(0.3)
        got = []
        for _ in range(10):
            got.append(float(dr.get_tool_force(dr.DR_BASE)[0]))
            sleep(0.05)
        rest, t0, idle = float(np.mean(got)), clock(), 0
        if dr.amovel(robot.posx(*goal), vel=c['vel'], acc=2 * c['vel'], ref=dr.DR_BASE, mod=dr.DR_MV_MOD_ABS) not in (0, None):
            raise RuntimeError('이동 명령이 거부됨. 컨트롤러 알람을 확인하세요')
        plan_s = abs(goal[0] - x) / c['vel']
        while clock() - t0 < 2 * plan_s + 3.0:
            f = -sign * (float(dr.get_tool_force(dr.DR_BASE)[0]) - rest)        # 미는 반대 방향 힘만
            pos = robot.current_pos()
            now = pos[0]
            out['force_n'] = round(max(out['force_n'], f), 1)
            if out['touched'] is None and f > c['load_n'] and sign * (now - x) > face - c['early_mm']:
                out['touched'] = round(now, 2)
            elif out['touched'] is not None and f < c['load_n'] / 2 and out['moved_mm'] < 2.0:      # 자갈에 잠깐 걸린 것이었음 → 다시 찾음
                out['touched'], out['moved_mm'] = None, 0.0
            if out['touched'] is not None:
                out['moved_mm'] = round(max(0.0, min(sign * (now - out['touched']), sign * (now - x) - face + 1.0)), 2)     # 닿기 전에 힘이 튀었어도 블록 면(±1)부터 셈
            stop = '끝까지 붙음' if f > c['push_n'] else f'{limit:.0f} mm 밀었음' if out['moved_mm'] >= limit else None
            if pos[2] > z + c['ride_mm']:                                      # 12-31 14:18 실제: 24 mm 가도록 안 멈추고 블록 위로 올라탄 뒤 물러나다 안전 정지
                stop = '블록을 타고 넘음'
            if stop is None and out['touched'] is None and sign * (now - x) > face + reach:
                stop = '블록에 안 닿음'
            if stop:
                robot._move_stop()
                out['why'] = stop
                break
            idle = idle + 1 if dr.check_motion() == 0 else 0
            if idle >= 3 and clock() - t0 > 0.9 * plan_s:                       # 명령 직후의 0 은 아직 출발 전
                out['why'] = '더 안 밀림' if out['touched'] is not None else out['why']
                break
            sleep(0.02)
        else:
            robot._move_stop()
            out['why'] = '시간 초과'
        sleep(0.2)
    except BaseException:
        try:
            robot._move_stop()
        except Exception:  # noqa: BLE001
            pass
        raise
    finally:
        dr.release_compliance_ctrl()
    now = robot.current_pos()
    if now[2] > z + 0.5:                                                   # 들린 채면 그 높이에서 곧게 올린 뒤 물러남 (밀던 높이로 돌아가면 블록을 누름)
        robot.movel([now[0], y, now[2] + 5.0, *o], c['down_vel'], c['down_vel'])
        z = now[2] + 5.0
    robot.movel([now[0] - sign * c['off_mm'], y, z, *o], c['down_vel'], c['down_vel'])
    log.info(f"{what}: {out['why']}, 블록이 움직인 거리 {out['moved_mm']:.1f} mm, 최대 {out['force_n']:.1f} N")
    return out


def run_row(robot, hand, plans, o, sign, limit, cfg, move, check, log, what, outside=False, **clocks):
    """plans 를 차례로 민다. 막혀서 못 내려간 칸은 건너뛴다. 반환 결과 목록. outside: 끝 경계석 위 (낮게만 다님)."""
    fast, slow, high = (move['vel'], move['acc']), (cfg['down_vel'], cfg['down_vel']), move['travel_z']
    if not plans:
        return []
    cur = robot.current_pos()
    if cur[2] < high - 1.0:
        robot.movel([*cur[:2], high, *cur[3:6]], *fast)
    x0, y0 = plans[0]['xy']
    inn = min(x0, cfg['in_x']) if outside else x0                       # 여기서 낮춘 뒤 바깥으로
    robot.movel([inn, y0, high, *o], *fast)
    if hand.close() > 5.0:                                             # 블록 위 높은 곳에서 다묾
        raise RowError('그리퍼가 다물어지지 않아 밀지 않음')
    low = max(p['top'] for p in plans) + cfg['low_mm']
    out = []
    robot.movel([inn, y0, low, *o], *fast)
    try:
        for p in plans:
            (x, y), z = p['xy'], p['z']
            robot.movel([x, y, low, *o], *fast)
            q = robot.probe_z(x, y, z + cfg['probe_mm'], z, o, dict(check, stay_free=True))
            if q.ok and q.z is not None and q.z <= z + cfg['over_mm']:      # 경계석 돌기에 살짝 닿음: 조금 들어서 밂
                log.info(f"{what} {p['cell']}번: 밀 높이보다 {q.z - z:+.1f} mm 에서 닿음 → {cfg['lift_mm']:.1f} mm 들어서 밂")
                z = q.z + cfg['lift_mm']
                robot.movel([x, y, z, *o], *slow)
            elif q.ok or q.reason != 'below_limit':
                log.warn(f"{what} {p['cell']}번: 밀 높이까지 못 내려감 ({q.reason}) → 건너뜀")
                out.append({'cell': p['cell'], 'skipped': q.reason})
                if outside and len(out) == 1 and len(plans) > 1:            # 가운데를 못 밀면 옆만 밀지 않음 (뒤의 세로 줄이 비틀림)
                    log.warn(f'{what}: 가운데를 못 밀어 양옆도 밀지 않음')
                    break
                continue
            out.append({'cell': p['cell'], **push_x(robot, [x, y, z], o, sign, p['face'], limit, cfg, log, f"{what} {p['cell']}번", p['reach'], **clocks)})
            now = robot.current_pos()
            robot.movel([now[0], y, low, *o], *slow)
    finally:
        now = robot.current_pos()
        if now[2] >= low - 1.0:                                         # 멈춘 자리가 낮으면 (알람 등) 더 움직이지 않음
            robot.movel([inn, now[1], low, *o], *fast)
            robot.movel([inn, now[1], high, *o], *fast)
    return out


def moved(results):
    return max([q.get('moved_mm', 0.0) for q in results], default=0.0)
