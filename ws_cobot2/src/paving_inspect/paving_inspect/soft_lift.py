"""블록을 물 때와 처음 드는 동안 위아래를 무르게 하고 힘을 본다 (12-30 사용자). ROS 없음 (로봇·그리퍼는 넘겨받는다). 길이 mm.

12-30 12:33 실제: 위쪽 10~12번을 문 직후 들라는 명령 0.07초 만에 충돌 감지(7060). 닫히며 내려오는 손끝이 경계석 돌기나 블록을 눌러도
팔이 버티고 있어 힘이 쌓였던 것으로 봄. 적재대에서 집을 때(block_place_stock.grab_blocks)는 이미 이렇게 닫는다.
"""
import time

import numpy as np


class Stuck(RuntimeError):
    """움직이다 걸림. close_and_lift 밖으로 나오면 아직 닫기 전이라 빈손이다."""


def _force(robot):
    return np.array(robot.dr.get_tool_force(robot.dr.DR_BASE)[:3], float)


def _rest(robot, sleep):
    got = []
    for _ in range(10):                                         # 힘 값은 0.1초마다 바뀌므로 0.5초 평균
        got.append(_force(robot))
        sleep(0.05)
    return np.mean(got, 0)


def _go(robot, pose, c, rest, sleep, clock, left=False):
    """무른 채 c['vel'] 로 pose 까지. 힘이 한계를 넘으면 세우고 Stuck. 반환 (가장 큰 위아래 힘, 옆 힘).
    left: 걸려서 세운 뒤 되돌릴 때. 당기던 힘이 아직 남아 있으므로 지금 힘보다 5 N 더 커져야 막힌 것으로 본다."""
    why = robot.ws.check(pose)
    if why:
        raise ValueError(f'이동 거부 (SR-S06): {why}')
    dr = robot.dr
    need = abs(robot.current_pos()[2] - pose[2]) / c['vel']
    if dr.amovel(robot.posx(*pose), vel=c['vel'], acc=2 * c['vel'], ref=dr.DR_BASE, mod=dr.DR_MV_MOD_ABS) not in (0, None):
        raise RuntimeError('이동 명령이 거부됨. 컨트롤러 알람을 확인하세요')
    t0, idle, peak = clock(), 0, [0.0, 0.0]
    top_z, top_xy = c['lift_n'], c['side_n']
    if left:
        d = _force(robot) - rest
        top_z, top_xy = max(top_z, abs(float(d[2])) + 5.0), max(top_xy, float(np.hypot(*d[:2])) + 5.0)
    while True:
        d = _force(robot) - rest
        now = (abs(float(d[2])), float(np.hypot(*d[:2])))
        peak = [max(p, q) for p, q in zip(peak, now)]
        if now[0] > top_z or now[1] > top_xy:
            robot._move_stop()
            sleep(0.3)
            raise Stuck(f"위아래 {now[0]:.0f} N, 옆 {now[1]:.0f} N (한계 {top_z:.0f}, {top_xy:.0f})")
        t = clock() - t0
        idle = idle + 1 if dr.check_motion() == 0 else 0
        if idle >= 3 and t > 0.9 * need + 0.2:                  # 명령 직후의 0 은 아직 출발 전
            return peak
        if t > 2 * need + 5.0:
            robot._move_stop()
            raise Stuck('제시간에 다 못 올라감')
        sleep(0.02)


def close_and_lift(robot, hand, at, c, grip, up, log, sleep=time.sleep, clock=time.monotonic):
    """무는 자리 at = [x, y, z, rx, ry, rz] 보다 c['on_mm'] 위에 와 있을 때 부른다. 무르게 하고 내려가 닫고 up 만큼 든다. 반환 (폭, 실제로 문 TCP Z, 걸린 이유 또는 None).
    폭이 grip['held_mm'] 밖이면 들지 않는다 (걸린 이유 None. 부른 쪽이 폭을 보고 처리).
    걸리면 문 자리로 다시 내려 손을 벌리고 돌아온다: 손은 비었고 블록은 제자리에 있다."""
    dr, (x, y, z, *o) = robot.dr, at
    dr.set_ref_coord(dr.DR_BASE)
    dr.task_compliance_ctrl(c['stiffness'])
    try:
        sleep(c['settle_s'])
        rest = _rest(robot, sleep)
        sag = z + c['on_mm'] - robot.current_pos()[2]           # 무르게 하면 손이 처질 수 있음 (예전에 약 15 mm): 위에서 재고 그만큼 덜 내려감
        if abs(sag) > c['sag_mm']:
            raise Stuck(f"무르게 하니 손이 {sag:+.1f} mm 처짐 (허용 {c['sag_mm']:.1f}): 공구 무게 설정 확인")
        base = z + sag
        _go(robot, [x, y, base, *o], c, rest, sleep, clock)
        w = hand.close()
        sleep(c['settle_s'])
        f, held = _force(robot) - rest, robot.current_pos()[2]
        log.info(f"무르게 닫음: 폭 {w:.1f} mm, 닫는 동안 위아래 힘 {f[2]:+.1f} N, 옆 {np.hypot(*f[:2]):.1f} N, 손 높이 {held - z:+.1f} mm")
        if not grip['held_mm'][0] <= w <= grip['held_mm'][1]:
            return w, held, None
        try:
            peak = _go(robot, [x, y, base + up, *o], c, rest, sleep, clock)
            rose = robot.current_pos()[2] - held
            if rose < up - c['short_mm']:                       # 무르면 걸려도 명령은 끝까지 감
                raise Stuck(f'{up:.0f} mm 들라고 했는데 {rose:.1f} mm 만 올라감')
            log.info(f'힘을 보며 {rose:.1f} mm 듦: 가장 큰 힘 위아래 {peak[0]:.1f} N, 옆 {peak[1]:.1f} N')
            return w, held, None
        except Stuck as e:
            why = str(e)
            log.warn(f'드는 동안 걸림: {why} → 내려서 놓음')
        try:
            _go(robot, [x, y, base, *o], c, rest, sleep, clock, left=True)
        except Stuck as e:
            log.warn(f'내리다 막힘 ({e}) → 그 자리에서 놓음')
        hand.open(grip['open_mm'])
        return w, held, why
    except BaseException:                                       # Ctrl+C 나 알람: 무른 상태를 풀기 전에 먼저 세움
        try:
            robot._move_stop()
        except Exception:  # noqa: BLE001
            pass
        raise
    finally:
        dr.release_compliance_ctrl()
