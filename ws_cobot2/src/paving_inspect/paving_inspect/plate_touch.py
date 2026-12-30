"""다짐판을 홈 안에서 옆으로 살살 대 보고 양쪽 경계석 자리를 알아낸다 (12-30 사용자 "살살 대 보고 맞추는것"). ROS 없음. 길이 mm, 힘 N.

카메라로 붙이는 방식(plate_cover)은 12-30 14:06 실물에서 틈을 3~4 mm 넓게 보고 경계석에 걸쳤다. 깊이 영상에서는 경계석 끝이 약 10 mm 에 걸쳐 번진다.
여기서는 전에 걸리지 않고 들어갔던 자리로 먼저 내려간 뒤(부른 쪽이 _touch 로 확인), 자갈 조금 위에서 Y 로만 민다. 판이 이미 홈 안이라 경계석 위에 얹히지 않는다.
길이 방향(X)은 블록이 밀려날 수 있어, 블록이 없는 인도 전체 다짐의 양 끝 자리에서만 민다 (find_end, 12-30 사용자).
"""
import time

import numpy as np


class FeelError(RuntimeError):
    """경계석을 못 찾음. 부른 쪽은 정해 둔 자리에서 다진다."""


def _side(robot, x, y, z, o, sign, c, log, sleep, clock, axis=1):
    """(x, y) 에서 axis (0: X, 1: Y) 의 sign 쪽으로 밀어 닿은 자리. 끝나면 off_mm 떨어진 자리에 순응을 푼 채 서 있다."""
    dr = robot.dr
    goal, name = [x, y, z, *o], 'XY'[axis]
    goal[axis] += sign * c['reach_mm']
    why = robot.ws.check(goal)
    if why:
        raise ValueError(f'이동 거부 (SR-S06): {why}')
    dr.set_ref_coord(dr.DR_BASE)
    dr.task_compliance_ctrl(c['stiffness'])
    try:
        sleep(0.3)
        got = []
        for _ in range(10):                                     # 힘 값은 0.1초마다 바뀌므로 0.5초 평균
            got.append(np.array(dr.get_tool_force(dr.DR_BASE)[:3], float))
            sleep(0.05)
        rest, hit, idle, t0 = np.mean(got, 0), None, 0, clock()
        if dr.amovel(robot.posx(*goal), vel=c['vel'], acc=2 * c['vel'], ref=dr.DR_BASE, mod=dr.DR_MV_MOD_ABS) not in (0, None):
            raise RuntimeError('이동 명령이 거부됨. 컨트롤러 알람을 확인하세요')
        plan_s = c['reach_mm'] / c['vel']
        while clock() - t0 < 2 * plan_s + 3.0:
            d = np.array(dr.get_tool_force(dr.DR_BASE)[:3], float) - rest
            f = float(np.hypot(*d[:2])) if axis == 1 else abs(float(d[0]))      # X 로 밀 때 옆 경계석에 스치는 힘은 안 봄
            if f > c['push_n']:
                hit = robot.current_pos()[axis]
                robot._move_stop()
                log.info(f"  {'+' if sign > 0 else '-'}{name} 쪽 경계석에 닿음: {name} {hit:.2f} ({f:.1f} N)")
                break
            idle = idle + 1 if dr.check_motion() == 0 else 0
            if idle >= 3 and clock() - t0 > 0.9 * plan_s:       # 명령 직후의 0 은 아직 출발 전
                break
            sleep(0.02)
        else:
            robot._move_stop()
        sleep(0.2)
    except BaseException:
        try:
            robot._move_stop()
        except Exception:  # noqa: BLE001
            pass
        raise
    finally:
        dr.release_compliance_ctrl()
    back = [x, y, z, *o]
    if hit is not None:
        back[axis] = hit - sign * c['off_mm']
    robot.movel(back, c['vel'], 2 * c['vel'])
    return hit


def find_end(robot, x, y, z, o, sign, c, log, sleep=time.sleep, clock=time.monotonic):
    """줄 끝 경계석 (sign -1: 앞 벽, +1: 끝 벽) 을 X 로 살살 대 보고, 붙여서 두드릴 판 가운데 X 를 돌려준다. 판은 그 자리에 떠 있다.
    안 닿으면 처음 자리로 돌아와 FeelError."""
    hit = _side(robot, x, y, z, o, sign, c, log, sleep, clock, axis=0)
    if hit is None:
        raise FeelError(f"{'+' if sign > 0 else '-'}X 쪽 경계석이 {c['reach_mm']:.0f} mm 안에서 안 닿음")
    return hit - sign * c['off_mm']


def find_ys(robot, x, y, z, o, c, log, sleep=time.sleep, clock=time.monotonic):
    """홈 안 (x, y, z) 에 판이 떠 있을 때 부른다. 양쪽을 대 보고, 두드릴 판 가운데 Y 들을 돌려준다 (작은 것부터). 끝나면 (x, y, z).
    한쪽이라도 안 닿거나 여유가 이상하면 FeelError."""
    got = []
    for sign in (-1, 1):
        got.append(_side(robot, x, y, z, o, sign, c, log, sleep, clock))
        robot.movel([x, y, z, *o], c['vel'], 2 * c['vel'])
    if None in got:
        raise FeelError(f"{'-Y' if got[0] is None else '+Y'} 쪽 경계석이 {c['reach_mm']:.0f} mm 안에서 안 닿음")
    lo, hi = got
    room = hi - lo
    if not 0.0 <= room <= c['room_max_mm']:
        raise FeelError(f"판이 옆으로 움직인 폭이 이상함 ({room:.1f} mm, 정상 0~{c['room_max_mm']:.0f})")
    a, b = lo + c['off_mm'], hi - c['off_mm']
    log.info(f'  옆으로 움직일 수 있는 폭 {room:.1f} mm, 가운데 Y {(lo + hi) / 2:.2f} (정해 둔 Y {y:.2f})')
    return [round((lo + hi) / 2, 2)] if b - a < c['one_mm'] else [round(a, 2), round(b, 2)]
