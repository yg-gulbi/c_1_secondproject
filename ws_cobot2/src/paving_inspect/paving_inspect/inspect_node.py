"""단차 검사 ROS2 노드.

HMI 연동 (재고 노드 paving_stock 과 같은 방식, 토픽 이름은 topics.py):
  요청 대기(기본, once:=false): 홈 이동 뒤 /paving/inspect_request 를 기다린다.
    {"cells": [설치번호...] (생략시 전체), "tol": mm (생략시 yaml)}
  결과 /paving/inspect_result (TRANSIENT_LOCAL depth 1): 상태 전체 JSON, 칸 측정·판정마다 + 1초마다 (hmi_state.py)
  작업자 선택: 결과의 "ask" 로 묻고 /paving/inspect_decision {"id", "cell", "choice"} 로 답을 받는다
  설치 결과 /paving/install_result (예전 /paving/install/result 도 받음): FAILED/SKIPPED 칸은 재지 않는다

실행 예:
  ros2 run paving_inspect inspect_node                                        # 요청 대기 (HMI 연동)
  ros2 run paving_inspect inspect_node --ros-args -p once:=true -p cells:="[9,10,11,12]"   # 한 번 실행 (터미널 선택)
  ros2 run paving_inspect inspect_node --ros-args -p once:=true -p area:=lower          # 아래쪽 인도 한 번 검사
  ros2 run paving_inspect inspect_node --ros-args -p mode:=calibrate
  ros2 run paving_inspect inspect_node --ros-args -p decision_source:=terminal   # hmi | terminal | auto

예전 칸별 이벤트(/paving/inspect/result type cell|measured|need_decision|summary)도 기록용으로 같이 발행한다.

변경 (2026-12-13, chan, 공정 통합)
  - 요청 대기 모드에서는 켜질 때 홈으로 움직이지 않는다 (설치 노드가 시작 자세를 읽는 중일 수 있음). 요청을 받은 뒤 홈 → 검사
  - /paving/inspect_request {"cancel": true}: 진행 중인 검사를 칸 사이에서 멈춤 (작업 노드 [정지])
  - 칸 번호 numbering: install (jhk 가 놓는 순서), HMI 격자는 layout.hmi_grid() 의 4줄 x 3칸

변경 (2026-12-16): 재는 방법을 롤러로 (inspect.yaml measure.method: roller). 집기 → 줄마다 한 번 굴리기 → 반납 → 홈 → 판정.
  손끝 측정·두드려 넣기(repress)는 안 씀 (method: finger 로 예전 방식). 중간에 실패하면 결과에 "error": true

변경 (2026-12-14, 설치 구역)
  - 요청 {"area": "upper" | "lower"}: 그 인도를 검사 (생략시 upper). 아래쪽은 area.offset_y.lower 만큼 Y 이동
  - 설치 결과 {"cell_id", "area", "status"}: 인도마다 따로 모음 (area 없으면 upper). 결과 상태에 "area"
"""
import copy
import json
import os
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from std_msgs.msg import String

from paving_common.geometry import AreaFrame, Workspace
from paving_common.robot_io import RobotIO
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions

from .decision import Decider, make_decider, parse_answer, parse_install_result, safe_choice
from .hmi_state import InspectState, parse_hmi_answer, parse_request, request_offset
from .topics import (INSPECT_DECISION_TOPIC, INSPECT_REQ_TOPIC, INSPECT_TOPIC, INSTALL_TOPIC,
                     LEGACY_CMD_TOPIC, LEGACY_INSTALL_TOPIC, LEGACY_RESULT_TOPIC)
from .calibration import apply_calibration, make_record, measure_points, save_calibration, thickness_warning
from .inspector import run_inspection, summarize, write_csv
from .layout import hmi_grid
from .roller_inspect import RollerMeasure
from .roller_test import RollerRun, require_stop, write_result
from .tcp_check import check_tcp


def load_config(path):
    with open(path, encoding='utf-8') as f:
        return yaml.safe_load(f)


def run_calibrate(robot, cfg, log):
    """기준 측정 (SR-F02): 기준 젠가 윗면 Z → 젠가를 빼고 바닥 Z → 두께. 실패하면 저장하지 않는다."""
    c = cfg['calibrate']
    frame = AreaFrame(tuple(cfg['area']['origin_xy']), tuple(cfg['area']['x_axis_point_xy']))
    orient = cfg['area']['tool_orient']
    pts = c['points_uv']

    # 1) 기준 젠가 윗면
    log.info('1/2 기준 젠가 윗면 측정')
    hs = cfg['judge'].get('height_source', 'contact')
    log.info(f'높이 기준: {hs} (contact = 닿는 순간 Z, settled = 멈춘 뒤 Z; 검사 판정과 같게)')
    top_z = measure_points(robot, frame, pts, c['start_z'], c['limit_z'], orient, cfg['probe'], log.info, hs)
    if top_z is None:
        log.error('윗면 측정 실패: 접촉이 없었습니다. 보정 값을 저장하지 않습니다 (SR-F02)')
        return None
    log.info(f'윗면 top_z = {top_z:.3f} mm ({hs})')

    # 2) 바닥 (기준 젠가를 뺀 뒤)
    prompt = '기준 젠가를 빼고 Enter (건너뛰려면 s): '
    log.info(prompt)
    try:
        ans = input(prompt).strip().lower()
    except EOFError:  # 터미널 입력이 없는 실행(launch 등)
        ans = 's'
    floor_z = None
    if ans == 's':
        log.warn('바닥 측정 건너뜀 → floor_z, thickness 없이 저장')
    else:
        log.info('2/2 바닥 측정')
        floor_z = measure_points(robot, frame, pts, c['start_z'], c.get('floor_limit_z', -50.0), orient,
                                 cfg['probe'], log.info, hs)
        if floor_z is None:
            log.error('바닥 측정 실패: 접촉이 없었습니다. 보정 값을 저장하지 않습니다 (SR-F02)')
            return None

    # 3) 저장
    rec = make_record(top_z, floor_z, pts, cfg['robot'].get('tcp_name', ''), tcp_len_mm=cfg['robot'].get('tcp_len_mm'))
    warn = thickness_warning(rec, cfg['layout']['block'].get('thickness'))
    if warn:
        log.warn(warn)
    path = save_calibration(c.get('save_path', '~/c1_logs/inspect/calibration.yaml'), rec)
    log.info(f'보정 저장 {path}: top_z {rec["top_z"]}, floor_z {rec["floor_z"]}, 두께 {rec["thickness"]}')
    log.info('검사에 쓰려면 judge.calibration_file 에 이 경로를 넣거나 judge.target_z 를 top_z 로 바꾸세요')
    return rec


class HmiDecider(Decider):
    """HMI 에 ask 를 보이고 /paving/inspect_decision 답을 기다린다 (예전 /paving/cmd inspect_decision 도 받음).
    기다리는 동안 1초마다 상태를 다시 보낸다. timeout_s > 0 이고 넘으면 on_timeout."""

    def __init__(self, node, state, publish, timeout_s=0.0, on_timeout='stop'):
        self.node, self.state, self.publish = node, state, publish
        self.timeout_s, self.on_timeout = float(timeout_s), on_timeout
        self._msgs = []
        node.create_subscription(String, INSPECT_DECISION_TOPIC, lambda m: self._msgs.append(('hmi', m.data)), 10)
        node.create_subscription(String, LEGACY_CMD_TOPIC, lambda m: self._msgs.append(('cmd', m.data)), 10)

    def ask(self, alarm, cell_id, options, point=None):
        self._msgs.clear()
        log = self.node.get_logger()
        a = self.state.s['ask']
        log.warn(f'작업자 선택 대기: 칸 {cell_id} {alarm} {options} ({INSPECT_DECISION_TOPIC}, ask id {a and a["id"]})')
        t_end = time.monotonic() + self.timeout_s if self.timeout_s > 0 else None
        last = 0.0
        while rclpy.ok():
            rclpy.spin_once(self.node, timeout_sec=0.1)
            while self._msgs:
                src, data = self._msgs.pop(0)
                if src == 'hmi':
                    choice = parse_hmi_answer(data, a)
                else:
                    choice = parse_answer(data, cell_id, alarm)
                    if choice:
                        log.warn(f'{LEGACY_CMD_TOPIC} inspect_decision 은 deprecated: {INSPECT_DECISION_TOPIC} 를 쓰세요')
                if choice:
                    log.info(f'작업자 선택: 칸 {cell_id} {alarm} → {choice}')
                    return choice
            if time.monotonic() - last > 1.0:
                self.publish()
                last = time.monotonic()
            if t_end is not None and time.monotonic() > t_end:
                log.warn(f'응답 시간 {self.timeout_s} s 초과 → {self.on_timeout}')
                return safe_choice(self.on_timeout, alarm)
        return 'stop'


def main(args=None):
    # Ctrl+C 때 롤러를 세우는 명령을 보내야 하므로 rclpy 가 먼저 닫지 않게 한다
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    tmp = rclpy.create_node('paving_inspect_param')
    default_cfg = os.path.join(get_package_share_directory('paving_inspect'), 'config', 'inspect.yaml')
    cfg_path = tmp.declare_parameter('config', default_cfg).value
    mode = tmp.declare_parameter('mode', 'inspect').value
    cells = list(tmp.declare_parameter('cells', [0]).value)
    decision_source = tmp.declare_parameter('decision_source', '').value
    once = bool(tmp.declare_parameter('once', False).value)
    method = str(tmp.declare_parameter('method', '').value)          # roller | finger, 빈 값이면 yaml
    once_area = str(tmp.declare_parameter('area', 'upper').value)   # once:=true 일 때 검사할 인도 (upper | lower)
    tmp.destroy_node()

    cfg = load_config(cfg_path)
    method = method or cfg.get('measure', {}).get('method', 'finger')
    if method not in ('roller', 'finger'):
        raise ValueError(f'measure.method 는 roller | finger: {method}')
    roller_cfg = load_config(os.path.join(os.path.dirname(cfg_path), cfg['measure']['roller_config'])) \
        if method == 'roller' else None
    node = rclpy.create_node('paving_inspect', namespace=cfg['robot']['id'])
    log = node.get_logger()
    log.info(f'설정 파일: {cfg_path}, 모드: {mode}, 재는 방법: {method}, once: {once}, 칸: {cells}')
    rows, cols = hmi_grid(cfg['layout'])          # HMI 격자 (install 번호면 jhk 설치 격자 4줄 x 3칸)
    state = InspectState(rows, cols)
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    out = node.create_publisher(String, INSPECT_TOPIC, qos)
    legacy = node.create_publisher(String, LEGACY_RESULT_TOPIC, 10)

    def publish_state():
        out.publish(String(data=state.to_json()))

    def legacy_pub(d):
        legacy.publish(String(data=json.dumps(d, ensure_ascii=False)))

    install_status = {}                           # (인도, 칸 번호) -> PLACED/FAILED/SKIPPED

    def on_install(m):
        r = parse_install_result(m.data)
        if r:
            try:
                area = json.loads(m.data).get('area') or 'upper'
            except (ValueError, AttributeError):
                area = 'upper'
            install_status[(area, r[0])] = r[1]
    node.create_subscription(String, INSTALL_TOPIC, on_install, 10)
    node.create_subscription(String, LEGACY_INSTALL_TOPIC, on_install, 10)
    ws = Workspace(**{k: (tuple(v) if isinstance(v, list) else v) for k, v in cfg['workspace'].items()})
    robot = RobotIO(node, ws, cfg['robot']['id'], cfg['robot']['model'])

    try:
        r = cfg['robot']
        robot.setup(r.get('tool_name', ''), r.get('tcp_name', ''), r.get('set_autonomous', True))

        def go_home():
            robot.movej(r.get('home_j', [0, 0, 90, 0, 90, 0]), r.get('home_vel', 30), r.get('home_acc', 30))
            robot.gripper_close()  # 닫은 손가락 끝으로 접촉한다
        # 요청 대기(통합 실행)에서는 켜질 때 움직이지 않는다: 설치 노드가 시작 자세를 읽는 중일 수 있음.
        # 홈 이동은 요청을 받은 뒤 검사 직전에 한다.
        if mode == 'calibrate' or once:
            check_tcp(robot, r)   # 12-15: 단독 실행도 TCP 확인 (펜던트 TCP 가 바뀌어 도로를 찍은 사고)
            go_home()
        if mode == 'calibrate':
            run_calibrate(robot, cfg, log)
            return

        ok, why = apply_calibration(cfg)
        if ok or not cfg['judge'].get('calibration_file'):
            log.info(why)
        else:
            log.warn(why)  # 파일을 지정했는데 못 읽음
        log.info(f"판정: 높이 {cfg['judge'].get('height_source', 'contact')}, target_z {cfg['judge']['target_z']}, tolerance ±{cfg['judge']['tolerance']}, "
                 f"기울기 허용 {cfg['judge'].get('tilt_tol_mm', 2.0)}, 이웃 허용 {cfg['judge'].get('neighbor_tol_mm', 2.0)}, 기준 {cfg['judge'].get('reference', 'mean')}, 경계 포함 {cfg['judge'].get('boundary_inclusive', True)}")

        def on_result(res):
            state.result(res)
            publish_state()
            legacy_pub({'type': 'cell', **res})
            extra = f", 작업자 {res['operator_action']}" if res.get('operator_action') else ''
            if res.get('missing_source') == 'install':
                extra += f", 설치 {res['install_status']}"
            if res.get('fail_reason'):
                extra = f", 사유 {res['fail_reason']}" + extra
            log.info(f"칸 {res['cell_id'] + state.s['no_offset']}: {res['status']} 최대편차 {res['worst_dev_mm']} mm, "
                     f"기울기 {res.get('tilt_mm')} mm (기준 {res['ref_z_mm']}){extra}")
            if res.get('neighbor_detail'):
                log.info(f"  칸 {res['cell_id'] + state.s['no_offset']} 이웃 높이차: {', '.join(res['neighbor_detail'])}")
            for d in res.get('repress_detail') or []:
                log.info(f"  칸 {res['cell_id']} 두드리기 {d}")
            if res.get('note'):
                log.info(f"  칸 {res['cell_id'] + state.s['no_offset']} 메모: {res['note']}")

        def on_cell_start(cid):
            state.measuring(cid)
            publish_state()

        def measured(cid, zs):
            legacy_pub({'type': 'measured', 'cell_id': cid, 'z_points_mm': zs})
            log.info(f"칸 {cid + state.s['no_offset']} 측정 {zs} (판정은 전체 측정 뒤 평균 기준)")

        dcfg = cfg.get('decision', {})
        src = decision_source or (dcfg.get('source', 'terminal') if once else 'hmi')
        if src == 'topic':
            src = 'hmi'
        decider = HmiDecider(node, state, publish_state, dcfg.get('timeout_s', 0), dcfg.get('on_timeout', 'stop')) \
            if src == 'hmi' else make_decider(dcfg, src)

        def on_question(q):
            legacy_pub(q)
            a = state.ask(q)
            publish_state()
            log.info(f"작업자 질문 (ask id {a['id']}): {a['msg']} → {a['actions']}")

        def on_answer(q, choice):
            state.answered()
            publish_state()
        decider.on_question, decider.on_answer = on_question, on_answer
        log.info(f'작업자 선택: {src} (응답 제한 {dcfg.get("timeout_s", 0)} s, 초과 시 {dcfg.get("on_timeout", "stop")})')

        cancel = []                               # 비어 있지 않으면 검사 멈춤

        offsets = cfg['area'].get('offset_y') or {'upper': 0.0}
        # 12-17 사용자 "위쪽인도하고 초기상태로가고 다시 아래쪽인도로 가는 이게 너무 불필요한 행동":
        #   요청에 keep_roller 가 있으면 끝나고 반납·홈 없이 롤러를 쥔 채 이동 높이에서 다음 인도 요청을 기다림
        kept = {'rr': None, 't': 0.0, 'cancel': False}
        keep_s = float((roller_cfg or {}).get('path', {}).get('keep_roller_s', 20.0))

        def return_kept(why):
            """쥐고 기다리던 롤러를 반납하고 홈으로."""
            rr, kept['rr'], kept['cancel'] = kept['rr'], None, False
            log.warn(f'다음 인도 검사 요청 없음 ({why}) → 롤러 반납 뒤 홈')
            try:
                rr.put_back()
                go_home()
            except Exception as e:  # noqa: BLE001
                log.error(f'롤러 반납 실패: {e} → 롤러를 쥐고 있는지 확인, 펜던트로 Z 먼저 올린 뒤 받침에 반납')
                state.s.update(msg=f'롤러 반납 실패: {e}', error=True)
            state.s.setdefault('roller', {})['held'] = rr.held
            publish_state()

        def make_measure(c, samples, keep=False):
            """롤러로 재는 함수. 끝나면 홈으로 (정지·실패면 안 감). keep: 반납·홈 없이 쥔 채 기다림."""
            require_stop(robot, node)
            rr = RollerRun(robot, roller_cfg, log, samples)
            rr.return_on_interrupt = False
            if kept['rr'] is not None:                   # 앞 인도에서 쥔 채로 넘어옴 → 집기 건너뜀
                rr.held, kept['rr'] = True, None
                log.info('앞 인도에서 쥐고 있던 롤러로 이어서 굴림 (집기·홈 건너뜀)')
            sent = [0.0]
            # 12-16 HMI(찬형): 롤러를 쥐었는지를 상태에 실음 → HMI 3D 가 손/받침에 롤러를 그림. 검사 동작은 그대로
            #   12-16 사용자 "얘도 평탄화처럼": 굴린 높이 선(줄마다 바퀴 바닥 z, x 2 mm 칸 평균)과 지금 바퀴 위치도 실음 → HMI 2D 단면·3D
            state.s['roller'] = {'held': False, 'to_finger': float(c['measure']['to_finger_mm']), 'lines': []}
            seen = [0, 0.0]                          # 마지막으로 본 샘플 수, 그때 시각

            def roller_state():
                r = state.s['roller']
                r['held'] = rr.held
                if len(samples) != seen[0]:
                    seen[:] = [len(samples), time.monotonic()]
                    lines = {}
                    for s in samples:                # {'row', 'x', 'y', 'z', ...} (roller_test.RollerRun.sample)
                        ln = lines.setdefault(s['row'], {'row': s['row'], 'y': s['y'], 'bins': {}})
                        ln['bins'].setdefault(int(s['x'] // 2), []).append(s['z'])
                    r['lines'] = [{'row': ln['row'], 'y': round(ln['y'], 1),
                                   'pts': [[k * 2 + 1, round(sum(v) / len(v), 2)] for k, v in sorted(ln['bins'].items())]}
                                  for ln in lines.values()]
                    last = samples[-1]
                    r.update(row=last['row'], x=last['x'], y=last['y'], z=last['z'])
                r['rolling'] = bool(samples) and time.monotonic() - seen[1] < 1.0
                return r

            def beat():                              # 굴리는 동안에도 관제에 소식을 보냄 (60 s 넘게 없으면 작업 노드가 끊김으로 봄)
                changed = state.s['roller'].get('held') != rr.held
                roller_state()
                if changed or time.monotonic() - sent[0] > 0.5:     # 쥠·놓음은 바로 보냄
                    sent[0] = time.monotonic()
                    publish_state()
            rr.beat = beat
            frame = AreaFrame(tuple(c['area']['origin_xy']), tuple(c['area']['x_axis_point_xy']))
            m = RollerMeasure(rr, frame, c['layout']['block']['length'], c['measure']['to_finger_mm'],
                              c['judge']['target_z'] - c['probe']['search_depth'], log)
            m.keep = keep

            def measure(*a):
                try:
                    got = m(*a)
                except BaseException:
                    if rr.held:
                        log.error('롤러를 아직 쥐고 있음 → 펜던트로 Z 먼저 올린 뒤 받침에 반납')
                    raise
                finally:
                    if samples:
                        base = write_result(samples, {'source': 'inspect_node', 'origin_xy': c['area']['origin_xy']}, roller_cfg['log_dir'])
                        log.info(f'롤러 샘플 기록 {base}.csv')
                if rr.held:                              # keep: 반납 안 하고 기다림 (멈춤·실패면 session 이 이미 반납)
                    kept.update(rr=rr, t=time.monotonic(), cancel=False)
                    log.info(f'롤러를 쥔 채 다음 인도 요청을 기다림 ({keep_s:.0f} s 안 오면 반납)')
                elif not got[1]:
                    go_home()
                return got
            return measure

        def run(ids, tol, area='upper', no_offset=0, keep=False):
            c = copy.deepcopy(cfg)
            if tol is not None:
                c['judge']['tolerance'] = tol
            dy = float(offsets.get(area, 0.0))       # 인도: 작업 영역 전체를 Y 로 옮김
            for k in ('origin_xy', 'x_axis_point_xy'):
                c['area'][k] = [c['area'][k][0], c['area'][k][1] + dy]
            ist = {cid: st for (a, cid), st in install_status.items() if a == area}
            all_ids = list(range(1, rows * cols + 1))
            state.start(ids or all_ids, c['judge']['tolerance'], no_offset)
            state.s['area'] = area
            publish_state()
            log.info(f"검사 시작: {area} 인도 (Y {dy:+.1f}, origin {c['area']['origin_xy']}), 칸 {ids or '전체'}, "
                     f"tolerance ±{c['judge']['tolerance']}, 설치 결과 {len(ist)}칸: {dict(sorted(ist.items()))}")
            cancel.clear()
            if kept['rr'] is not None and method != 'roller':
                return_kept('손끝 검사')
            if not once and kept['rr'] is None:
                go_home()
            results = run_inspection(robot, c, ids, on_result=on_result,
                                     should_stop=lambda: not rclpy.ok() or bool(cancel),
                                     on_measured=measured, decider=decider, install_status=ist,
                                     on_cell_start=on_cell_start,
                                     measure=make_measure(c, [], keep) if method == 'roller' else None)
            summary = summarize(results)
            path = write_csv(results, c['output']['csv_dir'])
            state.done(summary, path)
            publish_state()
            legacy_pub({'type': 'summary', **summary, 'csv': path})
            log.info(f'검사 요약 {summary}, 기록 {path}')

        if once:
            # 검사 시작 전까지 들어온 설치 결과 모으기 (1 s)
            t_end = time.monotonic() + 1.0
            while time.monotonic() < t_end and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.1)
            run([i for i in cells if i > 0] or None, None, once_area if once_area in offsets else 'upper')
            time.sleep(0.5)  # 결과 토픽이 나가도록
            return

        # 요청 대기: 요청은 받아 두었다가 콜백 밖에서 검사 (두산 함수가 같은 노드를 돌리므로 콜백 안에서 부르면 안 됨)
        pending = []

        def on_req(m):
            try:                                  # {"cancel": true}: 진행 중인 검사를 칸 사이에서 멈춤 (관제 [정지])
                if json.loads(m.data or '{}').get('cancel'):
                    if state.s['state'] in ('measuring', 'deciding'):
                        cancel.append(True)
                        log.warn('검사 취소 요청: 지금 칸이 끝나면 멈춥니다')
                    elif kept['rr'] is not None:
                        kept['cancel'] = True             # 쥐고 기다리던 롤러는 반납 (콜백 밖에서)
                    return
            except (ValueError, AttributeError):
                pass
            if state.s['state'] in ('measuring', 'deciding'):
                log.warn('검사 중에 온 요청은 무시합니다')
                return
            try:
                area = json.loads(m.data or '{}').get('area') or 'upper'
            except (ValueError, AttributeError):
                area = 'upper'
            if area not in offsets:
                log.warn(f'모르는 인도 {area} → upper')
                area = 'upper'
            try:
                keep = bool(json.loads(m.data or '{}').get('keep_roller'))
            except (ValueError, AttributeError):
                keep = False
            pending.append((*parse_request(m.data), area, request_offset(m.data), keep))
        node.create_subscription(String, INSPECT_REQ_TOPIC, on_req, 10)
        publish_state()
        log.info(f'단차 검사 요청 대기: {INSPECT_REQ_TOPIC} → 결과 {INSPECT_TOPIC}, 작업자 답 {INSPECT_DECISION_TOPIC}')
        last = 0.0
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if pending:
                ids, tol, area, no_off, keep = pending.pop(0)
                pending.clear()
                try:
                    check_tcp(robot, r)   # 12-15: 평탄화가 TCP 를 못 되돌렸을 때 대비
                    run(ids, tol, area, no_off, keep)
                except Exception as e:  # 한 번 실패해도 다음 요청은 받는다
                    log.error(f'검사 중단: {e}')
                    state.s.update(state='done', current=-1, ask=None, msg=f'검사 중단: {e}', error=True)
                    publish_state()
                log.info(f'단차 검사 요청 대기: {INSPECT_REQ_TOPIC}')
            elif kept['rr'] is not None and (kept['cancel'] or time.monotonic() - kept['t'] > keep_s):
                return_kept('정지 요청' if kept['cancel'] else f'{keep_s:.0f} s 초과')
            if time.monotonic() - last > 1.0:  # 관제가 살아 있음을 알 수 있게
                publish_state()
                last = time.monotonic()
    except KeyboardInterrupt:
        log.warn('Ctrl+C: 검사 중단, 결과 저장 안 됨. 진행 중이던 비동기 이동은 멈추지 않을 수 있으니 펜던트에서 정지 상태 확인')
    except Exception as e:
        log.error(f'검사 중단: {e}')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
