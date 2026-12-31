"""다짐판 평탄화 노드 (12-15). 인도 홈 바닥(칼라스톤)을 다짐판으로 두드려 다진다.

흐름: 시작 TCP 확인·home → 거치대에서 다짐판 집기 → 인도마다 X 로 옮겨 가며
      [판으로 바닥 닿는 높이 재기 → 그 높이 기준으로 톡톡 두드리기 → 다시 재기] → 거치대에 반납 → 그리퍼 닫기 → home
스크래퍼(평탄화 파트) 노드와 따로 돌린다. 긁기 전·후 어느 쪽에 쓸지는 통합 시험에서 정한다.

실행:
  ros2 run paving_inspect tamp_flat --ros-args -p area:=upper -p dry_run:=true    # 판 들고 각 자리 위에만 떠서 위치 확인
  ros2 run paving_inspect tamp_flat --ros-args -p area:=upper                     # 실제 다지기
  area: upper | lower | both
  edge: 카메라로 보며 판을 경계석·벽에 붙여 X 자리마다 두 번 다짐 (12-30, plate_cover.py. 기본은 plate_edge.yaml method).
        -p edge:=false 면 전처럼 정한 자리에서 한 번씩. dry_run:=true 와 같이 주면 찍고 맞추기만 함
        (wait_request:=true 로 HMI 요청을 받을 때는 아직 전처럼 정한 자리)

설정: config/tamp_flat.yaml, plate_edge.yaml (판 붙이기), depth_step.yaml (카메라), repair_scrap.yaml (카메라-로봇 차이).
결과: log_dir 의 tamp_flat_YYYYmmdd_HHMMSS.csv (중단돼도 그때까지 저장). 판을 쥐고 찍은 깊이는 tamp_flat_..._<인도>_edgeNN_<자리>.npz
좌표: 로봇 베이스, TCP GripperDA_v1. 판 바닥 Z = TCP Z - tamper.plate_offset_mm
"""
import csv
import math
import os
import time
from types import SimpleNamespace

from paving_common.robot_io import TapResult, tap_targets

from .plate_cover import EdgeAbort, cover

PLATE_HALF_X = 35.0   # 판 70(X) / 2
CSV_FIELDS = ['area', 'spot', 'x', 'y', 'method', 'z_before', 'z_after', 'settle_mm', 'taps', 'push_mm',
              'peak_force_n', 'over_force', 'reason', 'pass']


class TampAbort(RuntimeError):
    """전체 중단 (판은 반납한다)."""


def spot_xs(wall_x, margin, step, half=PLATE_HALF_X):
    """판 가운데 X 자리들. 벽에서 판 끝이 margin 이상 떨어지게, 간격은 step 이하로 고르게."""
    lo, hi = wall_x[0] + half + margin, wall_x[1] - half - margin
    if hi < lo:
        raise ValueError(f'벽 사이가 판보다 좁음: {wall_x}, 여유 {margin}')
    n = max(1, math.ceil((hi - lo) / step - 1e-9)) + 1
    return [round(lo + (hi - lo) * i / (n - 1), 2) for i in range(n)]


def parse_areas(area, known):
    names = list(known) if area == 'both' else [a.strip() for a in str(area).split(',') if a.strip()]
    bad = [a for a in names if a not in known]
    if bad or not names:
        raise ValueError(f'모르는 인도 {area} (가능: {", ".join(known)}, both)')
    return names


ROBOT_STATE = {0: '초기화', 1: '대기', 2: '움직이는 중', 3: '서보 꺼짐', 4: '직접 교시', 5: '안전 정지', 6: '비상 정지',
               7: '원점 복귀', 8: '복구', 9: '안전 정지2', 10: '서보 꺼짐2'}


def _ask(robot, kind, name, timeout=2.0, **req):
    """dsr_controller2 서비스를 시간 제한을 두고 부른다. DSR_ROBOT2 함수는 답이 없으면 끝없이 기다려서
    (12-28 11:06 실물: 멈춘 뒤 상태를 묻다 프로그램이 멈춤) 직접 부른다. 답이 없으면 None."""
    import rclpy
    import dsr_msgs2.srv as srv
    cache = robot.__dict__.setdefault('_ask_cli', {})
    if name not in cache:
        cache[name] = robot.node.create_client(getattr(srv, kind), 'dsr_controller2/' + name)
    cli = cache[name]
    if not cli.wait_for_service(timeout_sec=timeout):
        return None
    r = getattr(srv, kind).Request()
    for k, v in req.items():
        setattr(r, k, v)
    fut = cli.call_async(r)
    rclpy.spin_until_future_complete(robot.node, fut, timeout_sec=timeout)
    return fut.result() if fut.done() else None


def stop_report(robot):
    """로봇이 멈췄을 때 컨트롤러에 상태·마지막 알람·현재 높이를 물어 한 줄로 돌려준다 (펜던트를 안 봐도 되게, 12-28).
    하나에 2 s 넘게 답이 없으면 '답 없음'으로 적고 넘어간다."""
    dr, out = robot.dr, []
    real = hasattr(robot, 'node')
    try:
        s = _ask(robot, 'GetRobotState', 'system/get_robot_state') if real else SimpleNamespace(robot_state=dr.get_robot_state())
        out.append('상태 답 없음' if s is None else f'상태 {ROBOT_STATE.get(s.robot_state, s.robot_state)}')
    except Exception as e:
        out.append(f'상태 못 읽음({e})')
    try:
        a = _ask(robot, 'GetLastAlarm', 'system/get_last_alarm') if real else SimpleNamespace(log_alarm=dr.get_last_alarm())
        if a is None:
            out.append('알람 답 없음')
        else:
            a = a.log_alarm
            p = ', '.join(x for x in a.param if x)
            out.append(f'마지막 알람 [{a.group}.{a.index}] 단계 {a.level}' + (f' ({p})' if p else ''))
    except Exception as e:
        out.append(f'알람 못 읽음({e})')
    try:
        if real:
            q = _ask(robot, 'GetCurrentPosx', 'aux_control/get_current_posx', ref=0)
            z = None if q is None or not q.task_pos_info else q.task_pos_info[0].data[2]
        else:
            z = robot.current_pos()[2]
        out.append('높이 답 없음' if z is None else f'멈춘 높이 z {z:.2f}')
    except Exception as e:
        out.append(f'높이 못 읽음({e})')
    return ', '.join(out)


def move_time(dist, vel, acc):
    """직선 이동이 걸리는 시간 (가속·감속이 같은 사다리꼴)."""
    if dist <= 0:
        return 0.0
    return dist / vel + vel / acc if dist >= vel * vel / acc else 2.0 * math.sqrt(dist / acc)


def tap_plate(robot, x, y, z_top, orient, t, z_min=None, log=None):
    """다짐판 두드리기 (tamp_flat 전용, 12-15). paving_common 의 tap_down 과 같은 동작이지만
    - 힘·동작 확인 간격을 t['poll_s'](기본 0.02 s)로 늘림: 5 ms 간격(초당 약 400번 서비스 요청) 중
      브링업 heartbeat 5 s 끊김(1.3014)으로 로봇이 세 번 멈춤 → 요청량을 줄인다
    - 상한(max_force_n)을 넘어도 정지 명령을 안 보냄 (12-16, ycs tamp_tap 방식): 기록만 하고 내리기가 끝나면 올라감.
      예전엔 상한 초과 → QSTOP 직후 로봇이 멈춘 적이 많았음. abort_force_n 을 넘을 때만 정지 명령
    - 타격 사이에 관제 [정지]·안전 감시 정지가 왔으면 남은 타격을 안 함 (12-16)
    - 타격마다 내리기(amovel)·올리기(movel)·동작 확인 결과를 보고, 실패하면 그 타격 번호와 함께 바로 멈춘다
    - 타격마다 걸린 시간·최대 힘을 로그에 남긴다
    - 내리기는 계획한 시간이 지나기 전에는 check_motion 의 멈춤(0)을 믿지 않는다 (12-28 실물: amovel 직후 멈춤을 받아
      판이 내려가는 중에 올리기를 보내 거부됨(ret=-1), 그사이 친 힘은 보지 못함)
    로봇 객체에 dr 이 없으면(가짜 로봇) robot.tap_down 을 그대로 쓴다."""
    if not hasattr(robot, 'dr'):
        return robot.tap_down(x, y, z_top, orient, t, z_min)
    info = log.info if log else (lambda m: None)
    z_up, z_down = tap_targets(z_top, t, z_min)
    up, down = [x, y, z_up, *orient], [x, y, z_down, *orient]
    if robot.ws.check(up) or robot.ws.check(down):
        info(f'두드리기 거부 (SR-S06): ({x:.1f}, {y:.1f}) z {z_up:.1f}↔{z_down:.1f}')
        return TapResult(False, reason='invalid_target')
    dr = robot.dr
    vel, acc = t.get('vel', 40.0), t.get('acc', t.get('vel', 40.0))
    limit, abort = t.get('max_force_n', 45.0), t.get('abort_force_n', 60.0)
    poll = float(t.get('poll_s', 0.02))
    n = int(t.get('count', 5))
    plan_s = move_time(abs(z_up - z_down), vel, acc)
    info(f'두드리기 시작 ({x:.1f}, {y:.1f}) z {z_up:.2f}↔{z_down:.2f}, {n}회, {vel} mm/s, '
         f'상한 {limit} N(정지 명령 없음) / 전체 중단 {abort} N, 확인 간격 {poll * 1000:.0f} ms')
    robot.movel(up, t.get('approach_vel', 30), t.get('approach_acc', 30))
    dr.set_ref_coord(dr.DR_BASE)
    cret = dr.task_compliance_ctrl(t.get('stiffness', [3000, 3000, 1500, 200, 200, 200]))
    if cret not in (0, None):
        info(f'  순응제어 켜기 실패 ret={cret}')
    res = TapResult(True)
    try:
        time.sleep(t.get('settle_s', 0.3))
        f0 = dr.get_tool_force(dr.DR_BASE)[2]
        stop_requested = getattr(robot, 'stop_requested', lambda: False)   # 관제용 래퍼(TampRobot)에만 있음
        for k in range(1, n + 1):
            if stop_requested():
                info(f'  정지 요청 → 남은 타격 {n - k + 1}번 안 함')
                break                        # 아래에서 순응제어를 풀고, 다음 movel 에서 취소 처리 (Z 먼저 올리고 반납)
            t0, peak, hit, trace = time.monotonic(), 0.0, '', []
            ret = dr.amovel(robot.posx(*down), vel=vel, acc=acc, ref=dr.DR_BASE, mod=dr.DR_MV_MOD_ABS)
            if ret not in (0, None):
                res.ok, res.reason = False, f'move_fail(tap {k} 내리기 ret={ret})'
                break
            t_end = t0 + abs(z_up - z_down) / vel + 3.0
            while time.monotonic() < t_end:
                df = abs(dr.get_tool_force(dr.DR_BASE)[2] - f0)
                tf = time.monotonic() - t0
                peak = max(peak, df)
                if df > abort:
                    robot._move_stop()
                    res.ok, res.reason, hit = False, 'abort_force', ' 전체 중단'
                    break
                if df > limit and not hit:
                    res.over_force += 1      # 기록만. 내리기가 끝날 때까지 기다림
                    hit = ' 상한 초과'
                st = dr.check_motion()
                trace.append(f'{tf:.2f}s {df:.0f}N {st}')
                if st == 0 and time.monotonic() - t0 >= plan_s:   # 명령 직후의 멈춤은 아직 출발 전일 수 있다 (12-28 실물)
                    break
                if st is None or st < 0:
                    res.ok, res.reason = False, f'move_fail(tap {k} 동작 확인 실패 {st})'
                    break
                time.sleep(poll)
            res.peak_force = max(res.peak_force, peak)
            if not res.ok and res.reason.startswith('move_fail'):
                info(f'  타격 {k} 기록 (시간 힘 동작상태): ' + ' | '.join(trace))
                res.reason += ' / ' + stop_report(robot)
                break
            res.taps = k
            ret = dr.movel(robot.posx(*up), vel=vel, acc=acc, ref=dr.DR_BASE, mod=dr.DR_MV_MOD_ABS)
            info(f'  타격 {k}/{n}: {time.monotonic() - t0:.2f} s, 최대 {peak:.1f} N{hit}')
            if ret not in (0, None):
                info(f'  타격 {k} 기록 (시간 힘 동작상태, 동작상태 0=멈춤 1·2=움직임): ' + ' | '.join(trace))
                res.ok, res.reason = False, f'move_fail(tap {k} 올리기 ret={ret}) / ' + stop_report(robot)
                break
            if not res.ok:
                break
    except Exception as e:
        try:
            robot._move_stop()
        except Exception:
            pass
        res = TapResult(False, res.taps, res.peak_force, f'error: {e}', res.over_force)
    finally:
        time.sleep(0.3)
        dr.release_compliance_ctrl()
    info(f'두드리기 결과: {res}')
    if res.reason.startswith('move_fail'):
        return res   # 로봇이 멈춘 상태라 더 움직이지 않는다 (위에서 TampAbort)
    robot.movel(up, t.get('approach_vel', 30), t.get('approach_acc', 30))
    return res


def press_plate(robot, x, y, z_top, orient, c, z_min=None, log=None):
    """다짐판 힘 제어 누르기 (tamp_flat method: press, 12-15). 두드리기 중 브링업 heartbeat 끊김(1.3014)이
    반복돼서, 빠른 왕복·정지 명령 없이 일정 힘으로 지그시 누르는 방식으로 우회한다.
    자리마다 c['count'] 번: 닿은 높이 + start_gap 까지 위치제어 → 순응제어(Z 부드럽게) → set_desired_force(아래로 force_n)
    → hold_s 동안 유지(sample_dt_s 마다 Z·Fz 확인) → release_force → release_compliance_ctrl → 닿은 높이 + lift 로 올림.
    멈춤: 힘 변화 > abort_force_n(전체 중단), Z ≤ 닿은 높이 - max_push_mm(더 안 누름), 힘이 안 서고 contact_timeout_s 지남.
    반환 TapResult(taps = 누른 횟수, push_mm 속성 = 닿은 높이보다 더 내려간 최대 깊이).
    로봇 객체에 dr 이 없으면(가짜 로봇) robot.tap_down 으로 흉내 낸다."""
    if not hasattr(robot, 'dr'):
        res = robot.tap_down(x, y, z_top, orient, c, z_min)
        res.push_mm = None
        return res
    info = log.info if log else (lambda m: None)
    n = int(c.get('count', 1))
    force = float(c.get('force_n', 30.0))
    abort = float(c.get('abort_force_n', 70.0))
    dt = float(c.get('sample_dt_s', 0.05))
    hold = float(c.get('hold_s', 2.0))
    ramp = min(float(c.get('ramp_s', 0.5)), 1.0)
    z_floor = z_top - c.get('max_push_mm', 6.0)
    if z_min is not None:
        z_floor = max(z_floor, z_min)
    up = [x, y, z_top + c.get('lift_mm', 10.0), *orient]
    start = [x, y, z_top + c.get('start_gap_mm', 1.0), *orient]
    if robot.ws.check(up) or robot.ws.check(start) or robot.ws.check([x, y, z_floor, *orient]):
        info(f'누르기 거부 (SR-S06): ({x:.1f}, {y:.1f}) z {start[2]:.1f}→{z_floor:.1f}')
        return TapResult(False, reason='invalid_target')
    dr = robot.dr
    v, a = c.get('approach_vel', 30), c.get('approach_acc', 30)
    info(f'누르기 시작 ({x:.1f}, {y:.1f}) 닿은 높이 {z_top:.2f}, {n}번, 힘 {force} N × {hold} s, '
         f'최저 {z_floor:.2f}, 전체 중단 {abort} N')
    res = TapResult(True)
    res.push_mm = 0.0
    robot.movel(up, v, a)
    for k in range(1, n + 1):
        robot.movel(start, v, a)
        force_on = False
        why, t0 = 'hold_done', time.monotonic()
        dr.set_ref_coord(dr.DR_BASE)
        dr.task_compliance_ctrl(c.get('stiffness', [3000, 3000, 500, 200, 200, 200]))
        try:
            time.sleep(c.get('settle_s', 0.3))
            f0 = dr.get_tool_force(dr.DR_BASE)[2]
            ret = dr.set_desired_force([0, 0, -force, 0, 0, 0], [0, 0, 1, 0, 0, 0], time=ramp,
                                       mod=dr.DR_FC_MOD_REL)   # 베이스 아래로, 지금 힘을 0 으로 (판 무게 상쇄)
            if ret not in (0, None):
                raise RuntimeError(f'set_desired_force 실패 (ret={ret})')
            force_on = True
            t_force, peak, z_lo = None, 0.0, z_top
            while True:
                t = time.monotonic() - t0
                z = robot.current_pos()[2]
                dfz = abs(dr.get_tool_force(dr.DR_BASE)[2] - f0)
                peak = max(peak, dfz)
                z_lo = min(z_lo, z)
                if t_force is None and dfz >= force * c.get('reach_ratio', 0.8):
                    t_force = t
                if dfz > abort:
                    why = 'abort_force'
                    break
                if z <= z_floor:
                    why = 'max_push'
                    break
                if t_force is not None and t - t_force >= hold:
                    why = 'hold_done'
                    break
                if t_force is None and t > c.get('contact_timeout_s', 5.0):
                    why = 'no_force'
                    break
                time.sleep(dt)
            res.peak_force = max(res.peak_force, peak)
            res.push_mm = round(max(res.push_mm, z_top - z_lo), 3)
        except Exception as e:
            why = f'error: {e}'
        finally:
            try:
                if force_on:
                    dr.release_force(time=ramp)
            finally:
                time.sleep(0.3)
                dr.release_compliance_ctrl()
        info(f'  누르기 {k}/{n}: {time.monotonic() - t0:.2f} s, 최대 {peak if why[:5] != "error" else 0:.1f} N, '
             f'{z_top - z_lo:+.2f} mm 더 내려감, {why}')
        res.taps = k
        if why == 'abort_force' or why.startswith('error'):
            res.ok, res.reason = False, why
            break
        res.reason = why
        ret = dr.movel(robot.posx(*start), vel=v, acc=a, ref=dr.DR_BASE, mod=dr.DR_MV_MOD_ABS)
        if ret not in (0, None):
            res.ok, res.reason = False, f'move_fail(press {k} 올리기 ret={ret})'
            break
    info(f'누르기 결과: {res}, 최대 {res.push_mm} mm 더 내려감')
    if res.reason.startswith('move_fail'):
        return res
    robot.movel(up, v, a)
    return res


def _above(pose, dz):
    return pose[:2] + [pose[2] + dz] + pose[3:]


def carry_speed(tm):
    """travel 높이에서 수평으로 나르는 (속도, 가속도)."""
    return tm.get('carry_vel', 200), tm.get('carry_acc', 200)


def pick_plate(robot, tm, travel_tcp):
    """거치대에서 집기. 오갈 때는 travel 높이로 올라가서 이동 (중간 벽·물체 위로)."""
    rack = list(tm['rack_pose'])
    above = _above(rack, tm.get('approach_dz_mm', 60.0))
    v, a, sv = tm.get('approach_vel', 60), tm.get('approach_acc', 60), tm.get('grip_vel', 20)
    high = rack[:2] + [max(travel_tcp, above[2])] + rack[3:]
    robot.gripper_open(tm.get('grip_wait_s', 1.0))
    robot.movel(high, *carry_speed(tm))
    robot.movel(above, v, a)
    robot.movel(rack, sv, sv)
    robot.gripper_close(tm.get('grip_wait_s', 1.0))
    robot.movel(above, sv, sv)
    robot.movel(high, v, a)


def place_plate(robot, tm, travel_tcp):
    """거치대에 반납하고, 손끝 측정·다른 노드를 위해 그리퍼를 닫아 둔다."""
    rack = list(tm.get('put_pose') or _above(list(tm['rack_pose']), tm.get('place_clear_mm', 0.5)))
    above = _above(rack, tm.get('approach_dz_mm', 60.0))
    v, a, sv = tm.get('approach_vel', 60), tm.get('approach_acc', 60), tm.get('grip_vel', 20)
    high = rack[:2] + [max(travel_tcp, above[2])] + rack[3:]
    robot.movel(high, *carry_speed(tm))
    robot.movel(above, v, a)
    robot.movel(rack, sv, sv)
    robot.gripper_open(tm.get('grip_wait_s', 1.0))
    robot.movel(above, sv, sv)
    robot.gripper_close(tm.get('grip_wait_s', 1.0))


def lift_straight(robot, tm, travel_tcp, log=None):
    """지금 X·Y·자세 그대로 Z 만 travel 높이로 (12-16). 이미 높으면 안 움직임.
    홈 벽까지 여유가 2 mm 라서, 멈춘 뒤 거치대로 바로 가면 판이 벽을 친다 (12-16 실기, 외력 96 N 안전 정지).
    robot.movel 은 도착하지 않으면 예외를 내므로, 다 올라가지 못하면 거치대 쪽으로 움직이지 않는다."""
    cur = list(robot.current_pos())
    if cur[2] >= travel_tcp - 1.0:
        return
    if log:
        log.info(f'판을 먼저 수직으로 올림: ({cur[0]:.1f}, {cur[1]:.1f}) z {cur[2]:.1f} → {travel_tcp:.1f}')
    robot.movel(cur[:2] + [travel_tcp] + cur[3:], tm.get('grip_vel', 20), tm.get('grip_vel', 20))


def return_plate(robot, tm, travel_tcp, log=None):
    """수직으로 올린 뒤 거치대에 반납. 정상 종료·정지·오류가 모두 이 길을 쓴다."""
    begin = getattr(robot, 'begin_return', None)   # 관제용 래퍼(TampRobot): 반납 중에는 [정지]가 또 끼어들지 않게
    if begin:
        begin()
    lift_straight(robot, tm, travel_tcp, log)
    high = travel_tcp + float(tm.get('return_extra_mm', 70.0))   # 거치대로 가는 길에 롤러가 서 있음 (12-16 사용자: 롤러를 침)
    cur = list(robot.current_pos())
    if cur[2] < high - 1.0:
        robot.movel(cur[:2] + [high] + cur[3:], tm.get('approach_vel', 60), tm.get('approach_acc', 60))
    place_plate(robot, tm, high)


def run_tamp_flat(robot, cfg, areas, dry_run=False, log=None, rows=None, edge=None, sleep=time.sleep):
    """다짐판 평탄화 한 번. rows(list)에 자리별 결과를 채운다 (중단돼도 그때까지).
    벽·물체에 걸림, 힘 한계(abort) 는 TampAbort 로 멈추고 판은 반납한다.
    edge: {area: {'see', 'cfg', 'nominal', 'offset'}} (repair_tamp_node.make_edge) 를 주면 그 인도는 카메라로 보며 판을 경계석·벽에 붙여
    X 자리마다 두 번 다진다 (plate_cover.py, 12-30). 없는 인도는 전처럼 정한 자리에서 한 번씩."""
    info = log.info if log else (lambda m: None)
    rows = [] if rows is None else rows
    edge = edge or {}
    tm, pr, tp = cfg['tamper'], cfg['probe'], cfg['tap']
    off = float(tm['plate_offset_mm'])
    orient = list(tm.get('orient') or [0, 180, 0])
    xs = spot_xs(cfg['wall_x'], cfg.get('wall_margin_mm', 3.0), cfg.get('step_mm', 57.0))
    bed = float(cfg['bed_z'])
    travel = float(cfg['travel_z']) + off
    z_start = bed + cfg.get('probe_above_mm', 25.0) + off
    z_limit = bed - cfg.get('probe_below_mm', 10.0) + off
    z_high = bed + cfg.get('max_contact_above_mm', 20.0)      # 판 바닥 기준
    mv, ma = pr.get('approach_vel', 30), pr.get('approach_acc', 30)
    method = cfg.get('method', 'tap')
    if method not in ('tap', 'press'):
        raise ValueError(f'method 는 tap 또는 press: {method}')
    info(f'다짐판 평탄화: 인도 {areas}, 자리 X {xs}, 판 바닥 측정 {z_start - off:.1f}→{z_limit - off:.1f}, '
         f'{"위치 확인만(dry_run)" if dry_run else ("누르기(press)" if method == "press" else "두드리기(tap)")}'
         + (f', 카메라로 경계석·벽에 붙임: {sorted(edge)}' if edge else ''))
    state = {'stopped': False}

    def tamp_here(area, i, x, y, row):
        """(x, y) 위에서 재고 두드리고 다시 잰 뒤 travel 높이로 올라옴. 걸리거나 멈추면 TampAbort."""
        r = robot.probe_z(x, y, z_start, z_limit, orient, pr)
        if not r.ok:
            row['reason'] = f'no_contact:{r.reason}'
            info(f'{area} {i}번 자리 ({x:.1f}, {y:.1f}): 바닥이 안 닿음({r.reason}) → 건너뜀')
            robot.movel([x, y, travel, *orient], mv, ma)
            return
        before = r.z - off
        row['z_before'] = round(before, 3)
        if before > z_high:
            row['reason'] = 'too_high'
            robot.movel([x, y, travel, *orient], mv, ma)
            raise TampAbort(f'{area} {i}번 자리 판 바닥 {before:.1f} 에서 닿음 (> {z_high:.1f}): '
                            f'벽이나 물체에 걸린 것으로 보고 중단. 인도 Y·벽 위치 확인')
        if method == 'press':
            tr = press_plate(robot, x, y, r.z, orient, cfg['press'], z_limit, log)
        else:
            tr = tap_plate(robot, x, y, r.z, orient, tp, z_limit, log)
        row.update(method=method, taps=tr.taps, peak_force_n=round(tr.peak_force, 2),
                   over_force=getattr(tr, 'over_force', 0), push_mm=getattr(tr, 'push_mm', None),
                   reason=tr.reason)
        if not tr.ok:
            state['stopped'] = tr.reason.startswith('move_fail')
            if state['stopped']:
                raise TampAbort(f'{area} {i}번 자리 작업 중 로봇 정지: {tr.reason}. 펜던트 알람 확인, '
                                f'다짐판을 쥔 채 홈 안에 있음 → Z 로만 먼저 올린 뒤 거치대에 손으로 반납')
            robot.movel([x, y, travel, *orient], mv, ma)
            raise TampAbort(f'{area} {i}번 자리 {method} 중단: {tr.reason} (최대 {tr.peak_force:.1f} N)')
        if cfg.get('re_measure', True):
            r2 = robot.probe_z(x, y, z_start, z_limit, orient, pr)
            if r2.ok:
                row['z_after'] = round(r2.z - off, 3)
                row['settle_mm'] = round(before - (r2.z - off), 3)
        info(f"{area} {i}번 자리: 판 바닥 {before:.2f} → {row.get('z_after', '재측정 실패')}, "
             f"{method} {tr.taps}번, 최대 {tr.peak_force:.1f} N, 상한 초과 {row['over_force']}번")
        robot.movel([x, y, travel, *orient], mv, ma)

    try:
        pick_plate(robot, tm, travel)
    except TampAbort:                        # 판을 쥔 뒤 올리는 중에 [정지] → 거치대에 다시 내려놓음
        return_plate(robot, tm, travel, log)
        raise
    try:
        for area in areas:
            y = float(cfg['areas'][area]['y'])
            if area in edge:
                e = edge[area]
                ex = spot_xs(cfg['wall_x'], e['cfg']['target_mm']['end'], cfg.get('step_mm', 57.0))
                robot.movel([ex[0], y, travel, *orient], *carry_speed(tm))
                rec = {}

                def at(x, yy, out, area=area):
                    row = {'area': area, 'spot': out['spot'], 'x': round(x, 2), 'y': round(yy, 2), 'pass': out['pass']}
                    rows.append(row)
                    tamp_here(area, f"{out['spot']}-{out['pass']}", x, yy, row)
                    out.update({k: row[k] for k in ('z_before', 'z_after', 'settle_mm', 'taps', 'reason') if k in row})
                try:
                    cover(robot, e['see'], ex, y, orient, float(e['cfg']['zero_tcp_z']), e['cfg'], e['nominal'], e['offset'], at, log, rec,
                          dry_run, sleep)
                except EdgeAbort as err:
                    raise TampAbort(f'{area}: {err}') from None
                finally:
                    for s_ in rec.get('spots', []):
                        if dry_run or s_.get('skipped'):
                            rows.append({'area': area, 'spot': s_['spot'], 'pass': s_['pass'], 'x': (s_.get('xy') or [''])[0],
                                         'y': (s_.get('xy') or ['', ''])[1], 'reason': 'dry_run' if dry_run else s_.get('skipped')})
                robot.movel([*robot.current_pos()[:2], travel, *orient], mv, ma)
                continue
            for i, x in enumerate(xs, 1):
                row = {'area': area, 'spot': i, 'x': x, 'y': y}
                rows.append(row)
                robot.movel([x, y, travel, *orient], *carry_speed(tm))   # 앞 자리에서 이미 travel 로 올라와 있음
                if dry_run:
                    row['reason'] = 'dry_run'
                    time.sleep(cfg.get('dry_run_wait_s', 0.0))
                    continue
                tamp_here(area, i, x, y, row)
    finally:
        if not state['stopped']:
            return_plate(robot, tm, travel, log)   # 중단·오류여도 판은 거치대로 (로봇이 멈춘 경우는 움직일 수 없음)
    return rows


def write_csv(rows, log_dir, now=None):
    d = os.path.expanduser(log_dir)
    os.makedirs(d, exist_ok=True)
    path = os.path.join(d, time.strftime('tamp_flat_%Y%m%d_%H%M%S.csv', time.localtime(now)))
    with open(path, 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=CSV_FIELDS)
        w.writeheader()
        for r in rows:
            w.writerow({k: r.get(k, '') for k in CSV_FIELDS})
    return path


def main(args=None):
    import rclpy
    import yaml
    from ament_index_python.packages import get_package_share_directory
    from paving_common.geometry import Workspace
    from paving_common.robot_io import RobotIO
    from paving_inspect.tcp_check import check_tcp

    rclpy.init(args=args)
    tmp = rclpy.create_node('tamp_flat_param')
    default_cfg = os.path.join(get_package_share_directory('paving_inspect'), 'config', 'tamp_flat.yaml')
    cfg_path = tmp.declare_parameter('config', default_cfg).value
    area = str(tmp.declare_parameter('area', 'upper').value)
    dry_run = bool(tmp.declare_parameter('dry_run', False).value)
    # 12-16 chan: 요청 대기 (스크래퍼처럼 작업 노드가 ② 평탄화에서 부름). 다지는 동작은 그대로 → tamp_serve.py
    wait_request = bool(tmp.declare_parameter('wait_request', False).value)
    from paving_inspect.depth_step_node import param_text
    edge_on = param_text(tmp, 'edge')
    tmp.destroy_node()

    with open(cfg_path, encoding='utf-8') as f:
        cfg = yaml.safe_load(f)
    node = rclpy.create_node('tamp_flat', namespace=cfg['robot']['id'])
    log = node.get_logger()
    log.info(f'설정 파일: {cfg_path}, 인도: {area}, dry_run: {dry_run}')
    rows = []
    try:
        areas = parse_areas(area, cfg['areas'])
        ws = Workspace(**{k: (tuple(v) if isinstance(v, list) else v) for k, v in cfg['workspace'].items()})
        robot = RobotIO(node, ws, cfg['robot']['id'], cfg['robot']['model'])
        r = cfg['robot']
        robot.setup(r.get('tool_name', ''), r.get('tcp_name', ''), r.get('set_autonomous', True))
        check_tcp(robot, r)
        home = (r.get('home_j', [0, 0, 90, 0, 90, 0]), r.get('home_vel', 30), r.get('home_acc', 30))
        if wait_request:                     # 12-16 chan: 켜질 때 움직이지 않고 요청을 기다림 (검사 노드와 같음)
            from paving_inspect.tamp_serve import TampServer
            TampServer(node, robot, cfg, log, home).serve()
            return
        edge = None
        share = os.path.join(get_package_share_directory('paving_inspect'), 'config')

        def load(name):
            with open(os.path.join(share, name), encoding='utf-8') as f:
                return yaml.safe_load(f)
        ecfg = load('plate_edge.yaml')
        if (ecfg['method'] == 'camera' if edge_on == '' else edge_on.lower() in ('true', '1')):
            from paving_inspect.depth_step_node import wait_camera
            from paving_inspect.repair_tamp_node import make_edge
            dcfg, push = load('depth_step.yaml'), load('repair_scrap.yaml')
            topic = wait_camera(node, dcfg['camera'])
            d = os.path.expanduser(cfg.get('log_dir', '~/c1_logs/tamp_flat'))
            os.makedirs(d, exist_ok=True)
            base = os.path.join(d, time.strftime('tamp_flat_%Y%m%d_%H%M%S'))
            edge = {a: make_edge(node, dcfg['camera'], r['id'], topic, ecfg, f'{base}_{a}', float(cfg['areas'][a]['y']),
                                 dcfg['layout']['beds'][a][:2], push['pose']['offset_xy']) for a in areas}
            log.info(f'카메라로 판을 경계석·벽에 붙여 다짐 (plate_edge.yaml). 끄려면 -p edge:=false')
        robot.movej(*home)
        run_tamp_flat(robot, cfg, areas, dry_run, log, rows, edge)
        robot.movej(*home)
        log.info('다짐판 평탄화 끝')
    except KeyboardInterrupt:
        log.warn('Ctrl+C: 중단. 다짐판을 쥐고 있을 수 있으니 펜던트에서 확인 후 손으로 거치대에 반납')
    except Exception as e:
        log.error(f'다짐판 평탄화 중단: {e}')
    finally:
        if rows:
            log.info(f"결과 기록 {write_csv(rows, cfg.get('log_dir', '~/c1_logs/tamp_flat'))}")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
