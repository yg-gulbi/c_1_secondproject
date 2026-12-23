"""롤러로 블록 3줄 윗면 재기 시험 (12-16). ④ 단차 검사를 롤러로 바꾸기 전에 실기로 확인하는 용도.

흐름: home → 받침에서 롤러 집기 → 위쪽 인도 한 줄의 먼 쪽(x 625)에 살짝 닿기 → 5 N 으로 누르며 로봇 쪽(x 390)으로 굴리기
      → 들어서 다음 줄 (2 → 3 → 1번 줄, 한 번씩) → 롤러 반납 → home. 블록 12개의 높이와 평균에서 벗어난 양을 출력한다.

실행 (launch 는 끈 상태):
  ros2 run paving_inspect roller_test --ros-args -p dry_run:=true    # 롤러를 들고 줄 위 45 mm 높이로만 지나감 (안 닿음)
  ros2 run paving_inspect roller_test                                # 실제로 3줄을 굴림
  row: 0(3줄 모두, 기본) | 1(도로 쪽) | 2(가운데) | 3(바깥 벽 쪽) 한 줄만

멈춤: Ctrl+C, 힘 초과, 빈 자리에 빠짐 → 정지 → 힘·순응 제어 해제 → Z 먼저 올림 → 롤러 반납. 올리지 못하면 옆으로 가지 않는다.
설정: config/roller_test.yaml. 결과: log_dir 의 roller_YYYYmmdd_HHMMSS.csv(샘플), .json(요약)
롤러 좌표·힘 값은 파트1(feat/part1-flatten-v3 roller_map, scraper_pick, tool_frame)에서 가져왔다.
"""
import csv
import json
import math
import os
import statistics as st
import time

CSV_FIELDS = ['row', 'pass', 't', 'x', 'y', 'z', 'dfz', 'side']
ARRIVE_MM = 3.0


class RollAbort(RuntimeError):
    """측정 중단 (롤러는 반납한다)."""


class NoBlock(RollAbort):
    """시작 자리에 블록이 없음 → 그 줄만 건너뜀."""


class Sunk(RollAbort):
    """굴리다 빈 자리에 빠짐. x: 빠진 자리, samples: 그때까지 잰 [(x, z)]."""

    def __init__(self, msg, x, samples):
        super().__init__(msg)
        self.x, self.samples = x, samples


class RollCancel(RollAbort):
    """관제 [정지] (④ 단차 검사에서만)."""


# ------------------------------------------------------------------ 계산 (로봇 없음)
def tool_axis(orient):
    """두산 ZYZ (deg) 자세의 공구 축 (플랜지 → 공구 끝 방향)."""
    a, b = math.radians(orient[0]), math.radians(orient[1])
    return [math.cos(a) * math.sin(b), math.sin(a) * math.sin(b), math.cos(b)]


def wheel_to_tcp(pos, orient, d):
    """바퀴 바닥 [x, y, z] → 로봇에 줄 TCP 자세."""
    ax = tool_axis(orient)
    return [pos[i] - d * ax[i] for i in range(3)] + list(orient)


def tcp_to_wheel(pose, d):
    """로봇이 준 TCP 자세 → 바퀴 바닥 [x, y, z]."""
    ax = tool_axis(pose[3:6])
    return [pose[i] + d * ax[i] for i in range(3)]


def guard(z, dfz, side, z_c, c):
    """굴리는 중 멈출 이유 또는 None."""
    if abs(dfz) > c['force_max_n']:
        return f'force {dfz:+.1f} N'
    if side > c['side_max_n']:
        return f'side {side:.1f} N'
    if z < z_c - c['sink_mm']:
        return f'sink {z - z_c:+.2f} mm'
    if z > z_c + c['lift_mm']:
        return f'lift {z - z_c:+.2f} mm'
    return None


def block_heights(samples, lane):
    """샘플 [(x, z)] → 블록마다 높이(중앙값) 또는 None. 이음 근처(edge_mm)는 뺀다. 0번이 로봇 쪽."""
    out = []
    for i in range(int(lane['block_n'])):
        lo = lane['block_x0'] + i * lane['block_len'] + lane['edge_mm']
        hi = lane['block_x0'] + (i + 1) * lane['block_len'] - lane['edge_mm']
        zs = [z for x, z in samples if lo <= x <= hi]
        out.append(round(st.median(zs), 3) if len(zs) >= 5 else None)
    return out


def summarize(passes, lane):
    """passes {줄: [[(x, z)], ...]} → 줄·블록별 높이(마지막 번), 평균, 평균에서 벗어난 양, (두 번 이상이면) 첫 번과의 차이."""
    heights, diff = {}, {}
    none = [None] * int(lane['block_n'])
    for r, ps in passes.items():
        hs = [block_heights(p, lane) for p in ps] or [none]
        heights[r] = hs[-1]
        if len(hs) >= 2:
            diff[r] = [None if a is None or b is None else round(b - a, 3) for a, b in zip(hs[0], hs[-1])]
    known = [h for hs in heights.values() for h in hs if h is not None]
    mean = round(st.mean(known), 3) if known else None
    dev = {r: [None if h is None else round(h - mean, 3) for h in hs] for r, hs in heights.items()}
    return {'heights': heights, 'mean': mean, 'dev': dev, 'count': len(known), 'diff': diff}


# ------------------------------------------------------------------ 동작
class RollerRun:
    """robot: RobotIO (또는 시험용 가짜). 좌표는 모두 바퀴 바닥 기준으로 쓴다."""

    def __init__(self, robot, cfg, log, rows=None):
        self.r, self.c, self.log = robot, cfg, log
        self.rows = [] if rows is None else rows
        self.o = list(cfg['roller']['orient'])
        self.d = float(cfg['roller']['wheel_from_tcp'])
        self.p = cfg['path']
        self.held = False
        self.force = self.comp = False
        # 아래는 ④ 단차 검사(roller_inspect.py)가 채운다
        self.should_stop = lambda: False                 # True 면 멈추고 반납 (집는 중·반납 중에는 안 봄)
        self.beat = lambda: None                         # 움직이기 전·샘플마다 불림 (관제에 살아 있음을 알림)
        self.on_x = lambda x: None                       # 굴리는 중 바퀴 x
        self.return_on_interrupt = True                  # False: Ctrl+C 면 세우고 힘 제어만 풀고 끝냄 (launch 는 곧 프로세스를 죽임)
        self.locked = False

    def check_cancel(self):
        if not self.locked and self.should_stop():
            raise RollCancel('정지 요청')

    def wheel(self):
        return tcp_to_wheel(self.r.current_pos(), self.d)

    def go(self, x, y, z, vel=None):
        self.check_cancel()
        self.beat()
        v, a = vel or self.p['move_vel'], self.p['move_acc']
        if vel is None and z >= self.p['travel_z'] - 1.0 and self.wheel()[2] >= self.p['travel_z'] - 1.0:
            v, a = self.p['carry_vel'], self.p['carry_acc']       # 높은 곳에서 수평으로 나르기
        self.r.movel(wheel_to_tcp([x, y, z], self.o, self.d), v, min(v, a))

    # ---- 집기·반납
    def pick(self):
        c = self.c['roller']
        x, y, z = c['pick']
        tz = self.p['travel_z']
        cur = self.r.current_pos()
        self.r.movel(list(cur[:3]) + self.o, 30, 30)     # 제자리에서 자세만 (그리퍼 90°)
        w = self.wheel()
        self.go(w[0], w[1], tz)
        self.go(x, y, tz)
        self.locked = True                               # 받침 안에서 멈추지 않게: 쥐고 올라온 뒤에 [정지] 를 봄
        self.r.gripper_open(c['grip_wait_s'])
        self.go(x, y, z + c['slow_dz'])
        self.go(x, y, z, c['slow_vel'])
        self.held = True                                 # 닫는 중에 끊겨도 반납 순서를 타게 먼저
        self.r.gripper_close(c['grip_wait_s'])
        self.go(x, y, z + c['slow_dz'], c['slow_vel'])
        self.go(x, y, tz)
        self.locked = False

    def put_back(self):
        """어디서든: Z 먼저 → (먼 쪽이면 낮은 채로 x 590 까지) → 이동 높이 → 받침. 이동이 실패하면 예외라 다음으로 안 간다."""
        c = self.c['roller']
        x, y, z = c['pick']
        self.locked = True
        self.up_to_travel()
        self.go(x, y, self.p['travel_z'])
        self.go(x, y, z + c['slow_dz'])
        self.go(x, y, z, c['slow_vel'])
        self.r.gripper_open(c['grip_wait_s'])
        self.held = False
        self.go(x, y, z + c['slow_dz'], c['slow_vel'])
        self.go(x, y, self.p['travel_z'])
        self.r.gripper_close(c['grip_wait_s'])

    def up_to_travel(self):
        """어디서든 이동 높이로: Z 먼저 → (먼 쪽이면 낮은 채로 x 590 까지) → 수직으로 travel_z."""
        self.raise_straight()
        w = self.wheel()
        if w[0] > self.p['high_x_max'] + 0.5 and w[2] < self.p['travel_z'] - 1.0:
            self.go(self.p['high_x_max'], w[1], w[2], self.p['hover_vel'])
            w = self.wheel()
        if w[2] < self.p['travel_z'] - 1.0:
            self.go(w[0], w[1], self.p['travel_z'])

    def raise_straight(self):
        """지금 X·Y 그대로 hover_z 까지 (이미 높으면 안 움직임)."""
        w = self.wheel()
        if w[2] < self.p['hover_z'] - 0.5:
            self.go(w[0], w[1], self.p['hover_z'], self.p['hover_vel'])

    # ---- 힘 제어
    def engage(self):
        dr, c = self.r.dr, self.c['roll']
        dr.set_ref_coord(dr.DR_BASE)
        self.comp = True
        dr.task_compliance_ctrl(c['stiffness'])
        time.sleep(c['zero_s'])
        fs = [dr.get_tool_force(dr.DR_BASE)[:3] for _ in range(5)]
        f0 = [st.mean(f[i] for f in fs) for i in range(3)]
        self.force = True
        ret = dr.set_desired_force([0, 0, -float(c['force_n']), 0, 0, 0], [0, 0, 1, 0, 0, 0], time=c['ramp_s'],
                                   mod=dr.DR_FC_MOD_REL)   # 공중에서 켜는 순간을 0 으로 (롤러 무게 상쇄, 다지기와 같은 방식)
        if ret not in (0, None):
            raise RollAbort(f'set_desired_force 실패 (ret={ret})')
        return f0

    def release(self):
        """힘 제어 → 순응 제어 순서로 해제. 하나가 실패해도 둘 다 시도."""
        dr = self.r.dr
        try:
            if self.force:
                self.force = False
                dr.release_force(time=0.3)
                time.sleep(0.4)
        finally:
            if self.comp:
                self.comp = False
                dr.release_compliance_ctrl()
                time.sleep(0.3)

    def halt(self):
        """정지 명령 → 멈출 때까지 기다림 → 힘·순응 해제."""
        try:
            self.r._move_stop()
            t0 = time.monotonic()
            while self.r.dr.check_motion() != 0 and time.monotonic() - t0 < 5.0:
                time.sleep(0.1)
        except Exception as e:  # noqa: BLE001
            self.log.warn(f'정지 명령 실패: {e}')
        self.release()

    def sample(self, row, k, t0, f0, keep=True):
        x, y, z = self.wheel()
        dr = self.r.dr
        f = dr.get_tool_force(dr.DR_BASE)
        dfz, side = f[2] - f0[2], math.hypot(f[0] - f0[0], f[1] - f0[1])
        if keep:
            self.rows.append({'row': row, 'pass': k, 't': round(time.monotonic() - t0, 3), 'x': round(x, 3), 'y': round(y, 3),
                              'z': round(z, 3), 'dfz': round(dfz, 3), 'side': round(side, 3)})
        return x, z, dfz, side

    # ---- 한 줄 한 번
    def touch(self, x, y):
        """살짝 닿은 높이 (바퀴 바닥 z)."""
        top = self.c['top']
        z_hi = wheel_to_tcp([x, y, self.p['hover_z']], self.o, self.d)
        z_lo = wheel_to_tcp([x, y, top['expect_z'] - top['max_below']], self.o, self.d)
        r = self.r.probe_z(z_hi[0], z_hi[1], z_hi[2], z_lo[2], self.o, self.c['probe'])
        if not r.ok:
            if r.reason in ('below_limit', 'timeout'):
                raise NoBlock(f'x {x:.0f}, y {y:.0f} 에서 블록에 안 닿음 ({r.reason})')
            raise RollAbort(f'x {x:.0f}, y {y:.0f} 닿기 실패: {r.reason}')
        z_c = r.z + self.d * tool_axis(self.o)[2]
        if z_c > top['expect_z'] + top['max_above']:
            raise RollAbort(f'예상보다 높게 닿음: 바퀴 z {z_c:.1f} (예상 {top["expect_z"]:.1f}) → 벽·물체에 걸림')
        return z_c

    def roll_once(self, row, k, y, x0=None, x1=None):
        c, ln = self.c['roll'], self.c['lane']
        x0, x1 = ln['x_start'] if x0 is None else x0, ln['x_end'] if x1 is None else x1
        self.go(x0, y, self.p['hover_z'], self.p.get('line_vel', self.p['hover_vel']))     # 줄 사이 (같은 높이로 수평 이동)
        z_c = self.touch(x0, y)
        self.log.info(f'{row}번 줄 {k}번째: x {x0:.0f} 닿은 높이 {z_c:.2f} → {c["force_n"]} N 으로 x {x1:.0f} 까지')
        self.go(x0, y, z_c + c['start_gap'], self.c['roller']['slow_vel'])
        out, why = [], None
        dr = self.r.dr
        try:
            f0 = self.engage()
            t0 = time.monotonic()
            hist = []
            while True:                                  # 눌린 높이가 멈출 때까지
                t = time.monotonic() - t0
                _, z, dfz, side = self.sample(row, k, t0, f0, keep=False)
                why = guard(z, dfz, side, z_c, c)
                if why:
                    raise RollAbort(f'{row}번 줄 누르기 시작에서 중단: {why}')
                hist = [h for h in hist if t - h[0] <= 0.6] + [(t, z)]
                still = t - hist[0][0] >= 0.5 and max(h[1] for h in hist) - min(h[1] for h in hist) <= c['settle_mm']
                if t >= c['ramp_s'] + 0.5 and (still or t >= c['settle_max_s']):
                    break
                time.sleep(c['sample_dt_s'])
            ret = dr.amovel(self.r.posx(*wheel_to_tcp([x1, y, z_c], self.o, self.d)), vel=c['vel'], acc=c['acc'],
                            ref=dr.DR_BASE, mod=dr.DR_MV_MOD_ABS)
            if ret not in (0, None):
                raise RollAbort(f'굴리기 명령 실패 (ret={ret})')
            t0, t_chk = time.monotonic(), time.monotonic()
            t_max = abs(x1 - x0) / c['vel'] * 1.5 + 10.0
            while True:
                x, z, dfz, side = self.sample(row, k, t0, f0)
                out.append((x, z))
                self.beat()
                self.on_x(x)
                self.check_cancel()
                why = guard(z, dfz, side, z_c, c)
                now = time.monotonic()
                if why is None and now - t0 > t_max:
                    why = f'시간 초과 {t_max:.0f} s'
                if why is None and now - t_chk > 0.5:
                    t_chk = now
                    m = dr.check_motion()
                    if m == 0:
                        if abs(x - x1) <= ARRIVE_MM:
                            break
                        why = '로봇이 중간에 멈춤'
                    elif m is None or m < 0:
                        why = f'동작 확인 실패 {m}'
                if why and why.startswith('sink'):
                    raise Sunk(f'{row}번 줄 x {x:.1f} 에서 빈 자리에 빠짐: {why}', x, out)
                if why:
                    raise RollAbort(f'{row}번 줄 x {x:.1f} 에서 중단: {why}')
                time.sleep(c['sample_dt_s'])
        except BaseException:                            # Ctrl+C 포함: 먼저 세운 뒤 힘 제어를 푼다
            self.halt()
            raise
        self.release()
        self.raise_straight()
        self.log.info(f'{row}번 줄 {k}번째 끝: {len(out)}점, x {out[0][0]:.1f} → {out[-1][0]:.1f}')
        return out

    def run(self, rows, dry_run=False):
        """rows: 굴릴 줄 번호 순서. 반환 {줄: [[(x, z)], ...]} (굴린 횟수만큼. 블록이 없어 건너뛴 줄은 빈 목록)."""
        ln = self.c['lane']
        ys = [float(ln['row_y'][r]) for r in rows]
        passes = {r: [] for r in rows}

        def body():
            for r, y in zip(rows, ys):                   # 줄 사이는 벽·블록 위 hover_z 로 (인도 안에서만 움직임)
                if dry_run:
                    self.go(ln['x_start'], y, self.p['hover_z'], self.p['hover_vel'])
                    self.go(ln['x_end'], y, self.p['hover_z'], self.p['hover_vel'])
                    continue
                try:
                    for k in range(1, int(self.c['roll']['repeat']) + 1):
                        passes[r].append(self.roll_once(r, k, y))
                except NoBlock as e:                     # 닿기만 하고 이미 hover_z 로 올라온 상태
                    self.log.warn(f'{r}번 줄 건너뜀: {e}')
        self.session(ys[0], body)
        return passes

    def session(self, y0, body, put=True):
        """집기 → 인도 위(y0) 로 → body() → 반납. 어디서 멈춰도 정지 → 힘 제어 해제 → Z 먼저 → 반납한 뒤 예외를 올린다.
        이미 쥐고 있으면(앞 인도에서 이어서) 집지 않고 이동 높이로 올라가서 감. put False 면 끝나고 반납하지 않음 (12-17 양쪽 인도)."""
        try:
            if self.held:
                self.up_to_travel()
            else:
                self.pick()
            self.go(self.p['over_x'], y0, self.p['travel_z'])
            self.go(self.p['over_x'], y0, self.p['hover_z'], self.p['hover_vel'])
            body()
            if put:
                self.put_back()
            else:
                self.up_to_travel()                      # 다음 인도로 가기 전까지 벽·블록 위 높이에서 기다림
        except BaseException as e:
            self.log.warn(f'중단 → Z 로 올린 뒤 롤러 반납: {e or type(e).__name__}')
            self.halt()                                  # 이동 중 Ctrl+C 면 로봇은 아직 가고 있음
            if isinstance(e, KeyboardInterrupt) and not self.return_on_interrupt:
                raise
            if self.held:
                try:
                    self.put_back()
                except BaseException:                    # 반납 중 다시 Ctrl+C·이동 실패 → 그 자리에 세움
                    self.halt()
                    raise
            raise


def require_stop(robot, node):
    """정지 서비스가 없으면 움직이기 전에 끝낸다 (굴리는 중에는 정지가 꼭 되어야 함)."""
    from dsr_msgs2.srv import MoveStop
    robot._stop_cli = node.create_client(MoveStop, 'dsr_controller2/motion/move_stop')   # RobotIO._move_stop 이 그대로 씀
    if not robot._stop_cli.wait_for_service(timeout_sec=5.0):
        raise RuntimeError('정지 서비스(dsr_controller2/motion/move_stop)가 없음 → bringup 확인')


def write_result(rows, info, log_dir, now=None):
    d = os.path.expanduser(log_dir)
    os.makedirs(d, exist_ok=True)
    base = os.path.join(d, time.strftime('roller_%Y%m%d_%H%M%S', time.localtime(now)))
    with open(base + '.csv', 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=CSV_FIELDS)
        w.writeheader()
        w.writerows(rows)
    with open(base + '.json', 'w', encoding='utf-8') as f:
        json.dump(info, f, ensure_ascii=False, indent=1)
    return base


def result_lines(s, judge):
    if s['mean'] is None:
        return ['잰 블록 없음']
    tol = judge['tolerance']
    out = [f'블록 {s["count"]}개, 평균 높이 {s["mean"]:.2f} (바퀴 기준 z). 평균에서 벗어난 양 mm, 왼쪽이 로봇 쪽, * = ±{tol} 밖']
    for r in sorted(s['dev']):
        out.append(f'  {r}번 줄: ' + ' '.join('  없음 ' if v is None else f'{v:+6.2f}{"*" if abs(v) > tol else " "}' for v in s['dev'][r]))
    for r, d in sorted(s['diff'].items()):
        worst = max((abs(v) for v in d if v is not None), default=None)
        out.append(f'  {r}번 줄 반복 차이 최대 {worst} mm (기준 {judge["repeat_mm"]})')
    return out


def main(args=None):
    import rclpy
    import yaml
    from ament_index_python.packages import get_package_share_directory
    from paving_common.geometry import Workspace
    from paving_common.robot_io import RobotIO
    from paving_inspect.tcp_check import check_tcp
    from rclpy.signals import SignalHandlerOptions

    # Ctrl+C 뒤에도 정지·반납 명령을 보내야 하므로 rclpy 가 먼저 닫지 않게 한다
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    tmp = rclpy.create_node('roller_test_param')
    path = tmp.declare_parameter('config', os.path.join(get_package_share_directory('paving_inspect'), 'config',
                                                         'roller_test.yaml')).value
    row = int(tmp.declare_parameter('row', 0).value)
    dry_run = bool(tmp.declare_parameter('dry_run', False).value)
    tmp.destroy_node()
    with open(path, encoding='utf-8') as f:
        cfg = yaml.safe_load(f)
    node = rclpy.create_node('roller_test', namespace=cfg['robot']['id'])
    log = node.get_logger()
    rows, info = [], {'row': row, 'dry_run': dry_run, 'result': 'error'}
    run = None
    try:
        if row not in (0, *cfg['lane']['row_y']):
            raise ValueError(f'row 는 0(모두) 또는 {sorted(cfg["lane"]["row_y"])} 중 하나: {row}')
        order = list(cfg['lane']['order']) if row == 0 else [row]
        ws = Workspace(**{k: (tuple(v) if isinstance(v, list) else v) for k, v in cfg['workspace'].items()})
        r = cfg['robot']
        robot = RobotIO(node, ws, r['id'], r['model'])
        require_stop(robot, node)
        robot.setup(r['tool_name'], r['tcp_name'], r['set_autonomous'])
        check_tcp(robot, r)
        log.info(f'설정 {path}, 줄 {order}, dry_run {dry_run}')
        robot.movej(r['home_j'], r['home_vel'], r['home_acc'])
        run = RollerRun(robot, cfg, log, rows)
        passes = run.run(order, dry_run)
        robot.movej(r['home_j'], r['home_vel'], r['home_acc'])
        info['result'] = 'ok'
        if not dry_run:
            s = summarize(passes, cfg['lane'])
            info.update(s)
            for line in result_lines(s, cfg['judge']):
                log.info(line)
        log.info('롤러 시험 끝')
    except (KeyboardInterrupt, Exception) as e:  # noqa: B014
        info['result'] = f'{type(e).__name__}: {e}'
        log.error(f'롤러 시험 중단: {info["result"]}')
        if run is not None and run.held:
            log.error('롤러를 아직 쥐고 있음 → 펜던트로 Z 먼저 올린 뒤 받침에 반납')
    finally:
        if rows:
            log.info(f"결과 기록 {write_result(rows, info, cfg['log_dir'])}.csv / .json")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
