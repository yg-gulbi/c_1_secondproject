"""07 부분 보수를 한 번에 한다.

블록을 빼서 판의 빈 곳(없으면 도로)에 놓기 → 빈 자리를 찍어 판정 → 스크래퍼로 고르기(평탄화 v2, repair_flat.py. 못 하거나 모자라면 전처럼 직접 밀기)
→ 다짐판으로 다지기 → 다시 찍어 비교 → 도로의 블록을 다시 집어 빈 자리에 깔기 → 찍어서 단차 판정.
각 단계는 repair_lift, repair_scrap, repair_tamp 의 함수를 그대로 쓴다. 다시 깔기는 repair_lift.run_reinstall (jhk 놓기 방식).

실행 (로봇이 움직임. 옆에서 비상정지를 누를 수 있게. 그리퍼는 비어 있고, 스크래퍼·다짐판은 받침에, 도로의 놓을 곳은 비어 있어야 함):
  ros2 run paving_inspect repair --ros-args -p cell:=12
  -p road:=true         빼낸 블록을 늘 도로에 (기본은 적재대 판의 빈 곳 먼저, 없으면 도로. 12-28 사용자, plate_spot.py)
  -p stop_after:=lift   블록을 도로에 놓고 끝      -p stop_after:=push   밀기까지 하고 끝 (다지지 않음)
  -p stop_after:=tamp   다지고 끝 (블록은 도로에)
  -p scrape:=push       v2 에 맡기지 않고 전처럼 직접 밀기만 (기본은 repair.yaml 의 flat.method = v2. 평탄화 노드 flatten_serve 가 켜져 있어야 함)
  -p unseen_ok:=true    repair_lift 와 같음 (바깥 경계석 깊이가 안 찍힐 때, 눈으로 확인한 뒤에만)
  cell: 뺄 칸 번호 (가로면 같은 줄 3장을 함께). area: upper | lower. pattern: depth_step 과 같음 (HMI 에서 적용한 패턴: 1, 2, 3 또는 V·HHH 코드)
  세로 칸은 한 장만 빼면 빈 자리(약 25 mm)에 스크래퍼 날·다짐판(70 mm)이 안 들어가서 이웃 묶음까지 함께 뺀다 (repair_lift.lift_units).
  보통 세로 3장 (73.4 mm). 세로가 1~2장뿐이면 옆 가로 묶음까지 (약 100 mm, 다짐판은 두 자리에 댐). 다시 깔 때는 로봇 쪽 묶음부터.

쥔 채 멈췄을 때 (알람을 푼 뒤):
  블록   → ros2 run paving_inspect repair_lift --ros-args -p put_back:=true      (제자리에 놓음)
  스크래퍼 → ros2 run paving_inspect repair_scrap --ros-args -p return_scraper:=true
  다짐판  → ros2 run paving_inspect repair_tamp --ros-args -p return_plate:=true
  다시 깔다가 블록을 쥔 채 → 알람을 푼 뒤 블록을 손으로 받치고 그리퍼를 연다 (빈 자리에도 도로에도 못 놓은 경우뿐)

설정: config/repair.yaml (기록 위치), repair_judge.yaml (다시 깐 뒤 단차 허용값, 06-3 과 같음), repair_lift.yaml, repair_scrap.yaml, repair_tamp.yaml, tamp_flat.yaml,
      depth_step.yaml, inspect.yaml. 판정은 repair_next.py.
기록: log_dir 의 repair_*.json 과 깊이 repair_*_<단계>.npz. 블록 단계는 repair_lift 의 log_dir 에도 lift_*.json 으로 남긴다 (put_back 이 읽음).
"""
import json
import os
import time

import numpy as np

from .depth_step import measure_aligned, view_pose
from .depth_step_node import capture, go_home, load_hand_eye, param_text, plan_view, scene, wait_camera
from .plate_spot import color_shot, plan_plate, plate_cfg, stack_top, still_there
from .repair_flat import FlatLink, rects, request, usable, view_joints
from .repair_lift import LiftAbort, compare, lift_level, lift_units, plan_lift, plan_line as lift_line, quick, run_lift, run_reinstall
from .repair_lift_node import change_lines, go_look
from .repair_next import NAMES, next_step
from .repair_place import PlaceError, placed_height, plan_place
from .repair_pry import SIDES, plan_pry, run_pry
from .repair_scrap import ForceWatch, PushAbort, compare_push, merge, plan_lines, plan_push, rates, run_push, see_bed, view_line
from .repair_scrap_node import result_lines as push_lines
from .repair_tamp import curb_mid, plan_line as tamp_line, plan_tamp, result_lines as tamp_lines, run_tamp, tamp_result, why_not, x_range

PLATE_POSE = [320.0, 15.0, 275.0, 131.15, 179.97, 131.66]   # 적재대 판을 찍는 TCP (paving_stock.stock_depth.RACK_CAPTURE)
PLATE_NEAR = (260.0, 60.0, 0.0)                             # 판에서 이쪽에 가까운 빈 곳부터
STAGES = ('lift', 'push', 'tamp', 'back')
STAGE_NAME = {'lift': '블록 빼기', 'push': '밀기', 'tamp': '다지기', 'back': '다시 깔기', None: '단계 사이'}
HELD = {'lift': ('블록', 'ros2 run paving_inspect repair_lift --ros-args -p put_back:=true'),
        'push': ('스크래퍼', 'ros2 run paving_inspect repair_scrap --ros-args -p return_scraper:=true'),
        'tamp': ('다짐판', 'ros2 run paving_inspect repair_tamp --ros-args -p return_plate:=true'),
        'back': ('블록', '블록을 손으로 받치고 펜던트에서 그리퍼를 연다')}


def back_lines(before, after, gone, tol_mm):
    """다시 깐 칸의 높이 (이웃 블록 윗면 기준)와 합격 여부. before, after: measure_aligned 의 res (빼기 전, 다시 깐 뒤)."""
    a, b = ({c['cell_id']: c for c in r['cells']} for r in (after, before))
    out, ok = [], True
    for i in sorted(gone):
        c = a.get(i, {})
        good = c.get('status') == 'OK' and abs(c.get('dev_mm', 99.0)) <= tol_mm
        ok &= good
        was = b.get(i, {}).get('dev_mm')
        out.append(f"  {i:>2}번: {'  -  ' if c.get('status') != 'OK' else format(c['dev_mm'], '+5.1f')} mm"
                   + ('' if was is None else f' (빼기 전 {was:+.1f})') + ('' if good else f'  ← 허용 ±{tol_mm} 밖' if c.get('status') == 'OK' else f"  ← {c.get('status')}"))
    return ok, [f"다시 깐 칸 높이 ({'합격' if ok else '아직 단차'}, 허용 ±{tol_mm} mm)", *out]


def need_mm(tcfg, push, scfg):
    """스크래퍼 날을 세워 밀고 다짐판을 대려면 있어야 하는 빈 자리 길이 (인도 길이 방향).
    다짐판 X + 양쪽 간격, 날 두께 + 양쪽 간격 + 가장 짧은 밀기 중 큰 것. 지금 값 70 + 2 = 72 (세로 3장 73.4, 가로 3장 75)."""
    p, b = tcfg['plate'], scfg['blade']
    return max(p['size_mm'][0] + 2 * p['clear_mm'], b['thick_mm'] + 2 * b['clear_u_mm'] + push['straight']['min_move_mm'])


class Finished(Exception):
    """이어서 할 일을 끝냄."""


def last_back(folder, area, pattern, cell, hours=2.0):
    """이 칸을 뺀 채 다시 깔기에서 멈춘 마지막 보수의 기록 (file, before 를 더한 것) 또는 None. 그 뒤에 블록을 뺀 다른 보수가 있으면 None."""
    for name in sorted((f for f in os.listdir(folder) if f.startswith('repair_') and f.endswith('.json')), reverse=True):
        path = os.path.join(folder, name)
        if time.time() - os.path.getmtime(path) > hours * 3600:
            return None
        try:
            with open(path, encoding='utf-8') as f:
                q = json.load(f)
        except (OSError, ValueError):
            continue
        if q.get('area') != area or not q.get('lifts'):     # 블록을 빼기 전에 끝난 것은 건너뜀
            continue
        same = q.get('pattern') == pattern and cell in q.get('gone', []) and (q.get('tamp_compare') or {}).get('mean_off_mm') is not None
        stopped = q.get('stage') == 'back' and not q.get('done') and not q.get('holding')
        whole = len(q.get('lift_plans') or []) == len(q.get('spots') or []) == len(q['lifts']) > len(q.get('backs') or [])
        return dict(q, file=name, before=q.get('before') or name[:-5] + '_lift_before.npz') if same and stopped and whole else None
    return None


def on_road_text(plans):
    cells = [c for p in plans for c in p['cells']]
    return f'. 빼 둔 블록: {cells}번' if cells else ''


class RunStop(RuntimeError):
    """아무것도 쥐지 않은 채 멈출 일 (판정이 사람을 부름, 도로에 못 놓음 등)."""


def main(args=None):
    """ros2 run paving_inspect repair."""
    import rclpy
    import yaml
    from ament_index_python.packages import get_package_share_directory
    from rclpy.signals import SignalHandlerOptions
    # Ctrl+C 때 정지 명령을 보내야 하므로 rclpy 가 먼저 닫지 않게 한다
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    share = os.path.join(get_package_share_directory('paving_inspect'), 'config')
    tmp = rclpy.create_node('paving_repair_param')

    def param(name, default):
        return tmp.declare_parameter(name, default).value
    names = (('config', 'repair.yaml'), ('lift_config', 'repair_lift.yaml'), ('scrap_config', 'repair_scrap.yaml'),
             ('tamp_config', 'repair_tamp.yaml'), ('flat_config', 'tamp_flat.yaml'), ('judge_config', 'repair_judge.yaml'),
             ('depth_config', 'depth_step.yaml'), ('inspect_config', 'inspect.yaml'))
    paths = [param(k, os.path.join(share, f)) for k, f in names]
    area, cell, unseen_ok = param('area', 'upper'), int(param('cell', 0)), bool(param('unseen_ok', False))
    stop_after, only_road = param('stop_after', 'back'), bool(param('road', False))
    pattern, scrape = param_text(tmp, 'pattern'), param('scrape', '')
    seq = param('seq', -1)                                  # 12-28 chan: HMI 요청 번호 (repair_serve 가 넘김)
    tmp.destroy_node()
    node = robot = base = lift_base = r = st = None
    stage = None
    record = {'area': area, 'cell': cell, 'unseen_ok': unseen_ok, 'stop_after': stop_after}
    lift_rec = {'area': area, 'cell': cell, 'unseen_ok': unseen_ok, 'to_road': True, 'from': 'repair'}
    try:
        got = []
        for p in paths:
            with open(p, encoding='utf-8') as f:
                got.append(yaml.safe_load(f))
        cfg, lift, push, tcfg, flat, jcfg, dcfg, insp = got
        scrape = scrape or cfg['flat']['method']
        if scrape not in ('v2', 'push'):
            raise ValueError(f'scrape 는 v2 나 push: {scrape!r}')
        lift = quick(lift)                                  # 누르지 않고 카메라 높이로, 빠르게 (12-29 사용자)
        if cell < 1:
            raise ValueError('뺄 칸 번호를 정해야 함: -p cell:=번호')
        if stop_after not in STAGES:
            raise ValueError(f'stop_after 는 {STAGES} 중 하나')
        scfg = merge(push)
        # 공구 무게는 1차 다짐(tamp_flat.yaml)과 같게. 다짐판 단계에서 비워 두면 안 됨 (repair_tamp 12-28)
        r, cam = {**insp['robot'], 'tool_name': flat['robot']['tool_name']}, dcfg['camera']
        node = rclpy.create_node('paving_repair', namespace=r['id'])
        log = node.get_logger()
        from .repair_hmi import StatePub                    # 12-28 chan: HMI 에 단계 알림 (/paving/repair_state)
        st = StatePub(node, area=area, cell=cell, seq=seq, msg='준비 중')
        pattern = pattern or str(dcfg['layout']['pattern'])
        cells, frame, block = scene(insp, area, [], pattern, dcfg['layout'])
        need = need_mm(tcfg, push, scfg)
        units = lift_units(cells, cell, block, need)
        gone = [c.cell_id for _, g in units for c in g]
        record.update(pattern=pattern, gone=gone, units=[[c.cell_id for c in g] for _, g in units])
        st.set(gone=gone, msg=f'{gone}번 칸 보수 준비')
        lift_rec['pattern'] = pattern

        def measure(shot):
            res, placed = measure_aligned(*shot, cells, frame, block, dcfg['surface'], dcfg['joint'], lift_level(dcfg['level'], lift), dcfg['align'])
            if res['level']['reason'] == 'position':
                raise RunStop('블록 묶음의 자리를 영상에서 못 맞춤')
            return res, placed

        seen = {}

        def judge(shot, last=None, done=None, enough=False):
            """빈 자리 사진 → (view, 다음 할 일). last, done: 바로 앞의 view 와 지금까지 민 결과.
            enough: v2 로 고른 뒤. 남은 높이 차가 다짐판에 맡길 만하면 더 밀지 않는다."""
            res, placed = measure(shot)
            seen.update(res=res, shot=shot, cells=placed)
            view = see_bed(*shot, placed, res, frame, block, gone, push, scfg, dcfg['level'], last)
            log.info(view_line(view))
            if last is not None and done is not None:
                done.append(compare_push(last['bed'], view['same'], last['expect'], scfg))
                for line in push_lines(done[-1]):
                    log.info(line)
            step = next_step(view, lambda: None, [], push, scfg['accept']) if enough else None
            if step is None or step['action'] == 'STOP':
                step = next_step(view, lambda: plan_push(view, frame, push, scfg), done or [], push, scfg['accept'])
            log.info(f"판정: {NAMES[step['action']]} - {step['why']}")
            st.set(judge=f"{NAMES[step['action']]} - {step['why']}")
            for line in plan_lines(step['plan']) if step['action'] == 'SCRAPE' else ():
                log.info(line)
            record.setdefault('steps', []).append({**{k: q for k, q in view.items() if k not in ('bed', 'gap', 'same', 'expect')},
                                                   **{k: q for k, q in step.items() if k != 'plan'},
                                                   'compare': done[-1] if done else None})
            return view, step

        hand_eye = load_hand_eye(cam['hand_eye'])
        pose, v = plan_view(insp, frame, dcfg, hand_eye), dict(dcfg['view'], vel=push['move']['vel'], acc=push['move']['acc'])
        road_pose = view_pose([*lift['place']['view_xy'], dcfg['surface']['expected_top_z']], v['distance_mm'], v['tool_orient'], hand_eye)
        topic = wait_camera(node, cam)
        from paving_common.geometry import Workspace
        from paving_common.robot_io import RobotIO

        from .rg2 import Rg2
        hand = Rg2(node)
        now = hand.connect()
        for (lo, hi), what in ((lift['grip']['held_mm'], '블록'), (push['scraper']['held_mm'], '스크래퍼'), (tcfg['plate']['held_mm'], '다짐판')):
            if lo <= now <= hi:                              # 쥔 채 홈으로 가거나 그리퍼를 열면 안 된다
                raise ValueError(f'그리퍼가 {what} 폭({now:.1f} mm)으로 닫혀 있음: 쥔 것을 내려놓고 그리퍼를 벌린 뒤 다시')
        ws = Workspace(**{k: tuple(q) if isinstance(q, list) else q for k, q in insp['workspace'].items()})
        if ws.check(road_pose):
            raise ValueError(f'도로 촬영 위치가 작업 범위 밖: {ws.check(road_pose)}')
        robot = RobotIO(node, ws, r['id'], r['model'])
        robot.setup(r.get('tool_name', ''), r.get('tcp_name', ''), r.get('set_autonomous', True))
        d, ld = (os.path.expanduser(c['log_dir']) for c in (cfg, lift))
        for p in (d, ld):
            os.makedirs(p, exist_ok=True)
        stamp = time.strftime('%Y%m%d_%H%M%S')
        base, lift_base = os.path.join(d, f'repair_{stamp}'), os.path.join(ld, f'lift_{stamp}')

        def shoot(name, road=False):
            if road:                                        # 인도 촬영이나 놓기 뒤라 이미 높은 곳에 있다
                robot.movel(road_pose, v['vel'], v['acc'])
                time.sleep(v['settle_s'])
            else:
                go_look(robot, r, v, pose)
            shot = capture(node, cam, r['id'], topic)
            np.savez_compressed(f'{base}_{name}.npz', depths=np.stack(shot[0]), K=shot[1], T=shot[2], pattern=pattern)
            return shot

        def shoot_plate(name):
            """적재대 판 사진 (색, 깊이들, K, T)."""
            go_look(robot, r, v, PLATE_POSE)
            depths, K, T = capture(node, cam, r['id'], topic)[:3]
            bgr = color_shot(node)
            if bgr is None:
                raise RunStop('색 사진이 안 들어옴 → 카메라 확인')
            np.savez_compressed(f'{base}_{name}.npz', depths=np.stack(depths), K=K, T=T, bgr=bgr)
            return bgr, depths, K, T

        def look_again(plan_with, extra):
            """손가락 자리 깊이가 안 보이면 카메라를 그 자리 위로 옮겨 한 장 더 찍고 다시 계산한다 (첫 사진의 빈 곳만 채움).
            extra: 앞서 옮겨 찍은 사진들. 새로 찍으면 여기에 더해 다음 묶음도 쓴다."""
            try:
                return plan_with(extra)
            except LiftAbort as e:
                if e.look is None:
                    raise
                side = view_pose([*e.look, dcfg['surface']['expected_top_z']], v['distance_mm'], v['tool_orient'], hand_eye)
                if ws.check(side):
                    raise LiftAbort(f'{e} / 그 자리 위 촬영 위치가 작업 범위 밖: {ws.check(side)}')
                log.info(f'손가락 자리가 안 보여 카메라를 그 위(X {e.look[0]:.1f}, Y {e.look[1]:.1f})로 옮겨 다시 찍음')
                robot.movel(side, v['vel'], v['acc'])           # 촬영 자세에서 같은 높이로 옆으로만
                time.sleep(v['settle_s'])
                shot2 = capture(node, cam, r['id'], topic)
                name = 'lift_side' + (str(len(extra) + 1) if extra else '')
                np.savez_compressed(f'{base}_{name}.npz', depths=np.stack(shot2[0]), K=shot2[1], T=shot2[2], pattern=pattern)
                extra.append(shot2)
                return plan_with(extra)
        t_start = time.monotonic()

        def flatten(view):
            """빈 자리를 v2 에 맡겨 고른다. 반환: v2 의 답, 못 했으면 None (부른 쪽이 전처럼 직접 민다)."""
            link = FlatLink(node)
            if not link.alive(3.0):
                log.warn('평탄화 노드(flatten_serve)가 없음 → 전처럼 직접 밀기 (paving.launch.py real_robot:=true 로 켜면 같이 켜짐)')
                return None
            region, blocks = rects(view['gap'], seen['cells'], seen['res'], gone, block, frame)
            joints = None
            if cfg['flat']['close']['use']:
                joints, why = view_joints(region['center'], cfg['flat'], lambda p: robot.dr.ikin(robot.posx(*p), 2), list(robot.dr.get_current_posj()))
                if why:
                    log.info(f'바로 위에서 찍지 않고 평소 자리에서 찍음: {why}')
            req = request(area, region, blocks, cfg['flat'], joints)
            out = record['flat'] = {'request': req}
            hand.open(45.0)                                 # v2 는 폭 70~79 mm 면 블록을 쥔 줄 알고 거절한다. 높은 촬영 자세에서
            log.info(f"평탄화 v2 에 맡김: 가운데 {region['center']}, 길이 {region['length']} mm, 막힌 쪽 {len(blocks)}곳, 최대 {req['last']}번")

            def tell(m):
                n = int(m.get('strokes') or 0)
                st.set(pushes=n, msg='v2 평탄화: ' + (f'{n + 1}번째 쓸기' if m.get('phase') == 'sweep' else '쓸 길 계산')
                       + (f", 최대 차이 {m['worst_mm']} mm" if m.get('worst_mm') is not None else ''))
            m = out['answer'] = {k: q for k, q in link.run(req, tell).items() if k not in ('map', 'expect')}
            ok = usable(m)
            robot.ensure_tcp(r.get('tcp_name', ''))
            if not ok:
                log.warn(f"v2 가 못 함: {m.get('reason') or m['state']} → 전처럼 직접 밀기")
                return None
            log.info(f"v2 끝: {m.get('reason')}, 쓸기 {m.get('strokes')}번, 최대 차이 {m.get('worst_mm')} mm")
            return m

        def relay(plans, spots, lifts, mean_off, res0, aside, how):
            """4. 빼 둔 블록을 다시 집어 빈 자리에 깔고, 찍어서 단차 판정. 멈춘 보수를 이어서 할 때도 이것만 부른다."""
            nonlocal stage
            stage, many, carry = 'back', len(plans) > 1, plate_cfg(lift)
            st.set(stage='back', step=4, msg='블록 다시 깔기')
            log.info('[4/4] 빼 둔 블록을 다시 집어 빈 자리에 깔기')
            at_plate = ['place' in q for q in spots]
            road = shoot('road_back', True) if not all(at_plate) else None
            plate = shoot_plate('plate_back') if any(at_plate) else None
            for plan, spot in zip(plans, spots):
                if 'place' in spot:
                    if not still_there(*plate[1:], plan, spot, lift):
                        raise RunStop(f"{spot['place']}에 둔 {plan['cells']}번 블록이 놓은 자리에 안 보임: 블록이 옮겨졌는지 볼 것")
                    continue
                up = placed_height(*road, frame, spot, dcfg['level'])
                if up is None or abs(up - lift['place']['block_mm']) > 4:
                    raise RunStop(f"도로에 놓은 {plan['cells']}번 블록이 안 보임 (높이 {up} mm, 블록 두께 {lift['place']['block_mm']:.0f}): 블록이 옮겨졌는지 볼 것")
            if plate:                                           # 그 사이 더미가 높아졌을 수 있음
                carry = plate_cfg(lift, stack_top(*plate))
            hand.ready(lift['grip']['force_steps'])             # 높은 촬영 자세에서
            backs = record['backs'] = []
            for k, (plan, spot, lifted) in enumerate(zip(plans, spots, lifts)):     # 로봇 쪽(X 작은 쪽) 묶음부터, jhk 처럼
                stage = 'back'
                if many:
                    log.info(f"{k + 1}/{len(plans)}번째 묶음 {plan['cells']}번 다시 깔기")
                try:
                    backs.append(run_reinstall(robot, hand, plan, lifted, spot, mean_off, carry, log, float(flat['areas'][area]['y']), ForceWatch(robot)))
                except LiftAbort as e:
                    raise LiftAbort(f'{e}{on_road_text(plans[k + 1:] if e.holding else plans[k:])}' if many else str(e), e.holding) from None
                stage = None                                    # 블록을 놓아 그리퍼가 비었음
                if k + 1 < len(plans) and 'cell_xy' in plans[k + 1]:       # 이 묶음을 앞으로 당긴 만큼 생긴 틈의 가운데로 다음 묶음을 내림
                    pulled = backs[-1]['seat_xy'][0] - plan.get('cell_xy', plan['xy'])[0]
                    plans[k + 1] = dict(plans[k + 1], cell_xy=[round(plans[k + 1]['cell_xy'][0] + pulled / 2, 2), plans[k + 1]['cell_xy'][1]])
                aside = [a for a in aside if a['cells'] != list(plan['cells'])]    # 12-28 chan: 다시 깐 묶음은 3D 에서 뺌
                st.set(aside=list(aside))
            record['back'] = backs[0]
            res_f, _ = measure(shoot('final'))
            ok, lines = back_lines(res0, res_f, gone, float(jcfg['tolerance_mm']))
            record['final'] = {'ok': ok, 'cells': [c for c in res_f['cells']], 'blocks': compare(res0, res_f, lift['after']['moved_mm'], ())}
            for line in [*lines, *change_lines(record['final']['blocks'])]:
                log.info(line)
            go_home(robot, r)
            record['done'] = True
            log.info(f"보수 끝 ({time.monotonic() - t_start:.0f} s): {how}. "
                     + ('다시 깐 칸 합격' if ok else '다시 깐 칸에 아직 단차 → 06 검사로 다시 판정할 것'))

        old = last_back(d, area, pattern, cell) if stop_after == 'back' else None
        if old:                                             # 다시 깔다가 멈춘 보수 (12-29 사용자 "블록 놓은 위치를 기억 못 하는지")
            left = old['lift_plans'][len(old.get('backs') or []):]
            now, _ = measure(shoot('resume'))
            state = {c['cell_id']: c['status'] for c in now['cells']}
            if all(state[i] == 'MISSING' for q in left for i in q['cells']):
                k = len(old['lift_plans']) - len(left)
                log.info(f"앞 보수가 다시 깔기에서 멈췄음 ({old['file']}) → 남은 {[i for q in left for i in q['cells']]}번 깔기부터 이어서 함")
                gone = old['gone']
                record.update(resumed=old['file'], gone=gone, lift_plans=left, spots=old['spots'][k:], lifts=old['lifts'][k:], tamp_compare=old['tamp_compare'])
                st.set(gone=gone, msg='멈춘 보수를 이어서: 블록 다시 깔기')
                b4 = np.load(os.path.join(d, old['before']))
                res0, _ = measure((list(b4['depths']), b4['K'], b4['T']))
                record['before'] = old['before']
                relay(left, record['spots'], record['lifts'], old['tamp_compare']['mean_off_mm'], res0,
                      [{'xy': list(q['xy']), 'n': len(p['cells']), 'angle': 0.0 if p['kind'] == 'H' else 90.0, 'where': q.get('place', '도로'), 'cells': list(p['cells'])}
                       for p, q in zip(left, record['spots'])], '멈춘 보수를 이어서 다시 깔기')
                raise Finished

        # 1. 블록을 빼서 도로에 놓기. 세로 칸이면 이웃 묶음까지 차례로 (lift_units)
        stage = 'lift'
        many = len(units) > 1
        st.set(stage='lift', step=1, msg='블록 빼서 옆에 놓기')
        log.info(f'[1/4] {gone}번 칸 블록을 빼서 옆에 놓기'
                 + (f' (세로 칸만 빼면 빈 자리가 {need:.0f} mm 가 안 돼 스크래퍼·다짐판이 못 들어감 → {len(units)}묶음을 차례로 뺌)' if many else ''))
        shot = shoot('lift_before')
        np.savez_compressed(f'{lift_base}_before.npz', depths=np.stack(shot[0]), K=shot[1], T=shot[2], pattern=pattern)
        hand.ready(lift['grip']['force_steps'])             # 그리퍼가 닫힐 수 있어 높은 촬영 자세에서 부른다
        res0, placed = measure(shot)
        plans, extra = [], []
        for _, g in units:                                  # 모두 계산한 뒤에 움직인다 (하나라도 못 빼면 아무것도 안 뺌)
            plans.append(look_again(lambda ex, c=g[0].cell_id: plan_lift(*shot, placed, res0, frame, block, c, lift, unseen_ok, ex), extra))
            log.info(lift_line(plans[-1]))
        record['lift_plans'], spots, lifts, aside = plans, [], [], []
        record['spots'], record['lifts'] = spots, lifts
        plate, road = None if only_road else shoot_plate('plate'), None
        carry = plate_cfg(lift, stack_top(*plate) if plate else None)      # 더미 위로 지나갈 수 있는 높이. 닿으면 바로 놓음
        record['travel_z'] = carry['move']['travel_z']

        def dig_out(plan, err, tried):
            """얕게 물다 빠진 블록 (12-29 사용자): 사진에 그대로 있으면 벌려서 기울인 손가락으로 밀고, 다시 찍어 새 계획을 돌려준다."""
            cell = plan['cells'][0]

            def look(name):
                shot = shoot(name)
                res, placed = measure(shot)
                if next(c['status'] for c in res['cells'] if c['cell_id'] == cell) == 'MISSING':
                    raise RunStop(f'{cell}번 블록이 자리에 안 보임 ({err}) → 어디에 있는지 확인')
                return lambda ex: plan_lift(*shot, placed, res, frame, block, cell, lift, unseen_ok, ex)
            now = look_again(look(f'lift_missed{len(tried) + 1}'), [])
            left = [q for q in (plan_pry(now, s, lift) for s in SIDES if s not in tried) if q]
            if not left:
                raise LiftAbort(f'{err}. 손가락이 블록 옆에 안 닿아 밀 수도 없음 → 손으로 빼 주세요')
            p = max(left, key=lambda q: q['reach_mm'])
            tried.append(p['side'])
            log.info(f"{cell}번 블록이 그대로 있음 → {p['side']} 끝을 밀어 올림 (걸치는 깊이 {p['reach_mm']:.1f} mm)")
            st.set(msg=f'{cell}번 블록이 깊이 박혀 옆으로 미는 중')
            record.setdefault('pries', []).append({'plan': p, 'result': run_pry(robot, hand, ForceWatch(robot), p, lift, log)})
            new = look_again(look(f'lift_pried{len(tried)}'), [])
            log.info(lift_line(new))
            return new

        def find_place(plan, k):
            nonlocal road
            spot = plan_plate(*plate, plan, PLATE_NEAR, carry, list(zip(plans, spots[:k]))) if plate else None      # 앞서 놓은 블록은 사진에 보여 피한다
            if spot is None:
                road = road or shoot('road', True)
                spot = plan_place(*road, frame, plan, res0['level']['coef'], shot[2], carry, dcfg['level'])
            return spot

        for k, plan in enumerate(plans):
            if many:
                log.info(f"{k + 1}/{len(plans)}번째 묶음 {plan['cells']}번")
            lift_rec['plan'] = plan
            spot = find_place(plan, k)
            spots.append(spot)
            where = spot.get('place', '도로')
            log.info(f"놓을 자리: {where} X {spot['xy'][0]:.1f}, Y {spot['xy'][1]:.1f} (바닥이 블록 윗면보다 {spot['road_from_top_mm']:+.1f} mm)"
                     + (' - 판에는 손까지 들어갈 빈 곳이 없음' if plate and where == '도로' else ''))
            lift_rec['result'] = out = {}
            lifts.append(out)
            stage = 'lift'
            try:
                tried = []
                while True:
                    try:
                        run_lift(robot, hand, plan, carry, insp['probe'], log, False, out=out, spot=spot)
                        break
                    except LiftAbort as e:
                        if not (e.missed and plan['kind'] == 'V' and (plan.get('shallow') or tried)):
                            raise
                        plan = lift_rec['plan'] = plans[k] = dig_out(plan, str(e), tried)
                        spot = spots[-1] = find_place(plan, k)
                        out.clear()
            except (LiftAbort, PlaceError) as e:            # 앞서 뺀 묶음이 밖에 있음을 알린다
                if not k:
                    raise
                raise LiftAbort(f'{e}{on_road_text(plans[:k])}', getattr(e, 'holding', False)) from None
            if out.get('where') != 'road':
                raise RunStop(f"블록을 {where}에 못 놓아 제자리에 되돌림: {out.get('road_error', '?')}" + on_road_text(plans[:k]))
            stage = None                                    # 블록을 놓아 그리퍼가 비었음
            # 12-28 chan: HMI 3D 에 빼 둔 블록 자리 (가로 3장 H = 길이 X 방향 0°, 세로 1장 V = 90°)
            aside.append({'xy': list(spot['xy']), 'n': len(plan['cells']), 'angle': 0.0 if plan['kind'] == 'H' else 90.0,
                          'where': where, 'cells': list(plan['cells'])})
            st.set(aside=list(aside))
            tail = str(k + 1) if many else ''
            if where == '도로':
                road = shoot('road_after' + tail, True)
                up = out['placed_mm'] = placed_height(*road, frame, spot, dcfg['level'])
                log.info(f"도로에 놓음. 놓인 블록 높이 {up} mm (블록 두께 {lift['place']['block_mm']:.0f})"
                         + ('' if up is not None and abs(up - lift['place']['block_mm']) < 4 else '  ← 확인'))
            else:
                plate = shoot_plate('plate_after' + tail)
                seen_put = out['seen'] = still_there(*plate[1:], plan, spot, lift)
                log.info(f"{where}에 놓음. " + ('사진에서도 그 자리에 있음' if seen_put else '사진에서 그 자리에 안 보임  ← 확인'))
        record.update(lift_plan=plans[0], spot=spots[0], lift=lifts[0])
        if stop_after == 'lift':
            raise RunStop('stop_after:=lift → 블록을 빼 놓고 끝')

        # 2. 찍고 판정 → 밀기를 판정이 그만하라고 할 때까지
        stage = 'push'
        st.set(stage='push', step=2, msg='빈 자리를 찍어 판정')
        log.info('[2/4] 빈 자리를 찍어 판정, 필요하면 스크래퍼로 밀기')
        done, n = [], 0
        view, step = judge(shoot('gap0'))
        v2 = flatten(view) if scrape == 'v2' and step['action'] == 'SCRAPE' else None
        if v2:
            last = view
            view, step = judge(shoot('v2'), last, enough=True)
            np.savez_compressed(f'{base}_beds_v2.npz', before=last['bed'], after=view['same'])
        while step['action'] == 'SCRAPE':
            p = step['plan']
            if n == 0:
                hand.ready(push['scraper']['force_steps'])
            n += 1
            view['expect'] = expect = p.pop('expect')
            result = {}
            record.setdefault('pushes', []).append({'plan': p, 'result': result})
            log.info(f'밀기 {n}번째')
            st.set(pushes=n, msg=f'스크래퍼로 밀기 {n}번째')
            run_push(robot, hand, ForceWatch(robot), p, push, log, False, False, out=result)
            last = view
            view, step = judge(shoot(f'push{n}'), last, done)
            np.savez_compressed(f'{base}_beds{n}.npz', before=last['bed'], after=view['same'], expect=expect)
        if step['action'] != 'TAMP':
            raise RunStop(f"밀기 {n}번 뒤 판정: {NAMES[step['action']]} - {step['why']}")
        if stop_after == 'push':
            raise RunStop(f'stop_after:=push → 밀기 {n}번 하고 끝 (판정은 다짐판 차례)')

        # 3. 다짐판으로 다지고 다시 찍어 비교
        stage = 'tamp'
        st.set(stage='tamp', step=3, msg='다짐판으로 다지기')
        log.info('[3/4] 다짐판으로 다지기')
        why = why_not(view, push['judge'])
        if why:
            raise RunStop(f'다지지 않음. {why}')
        tp = record['tamp_plan'] = plan_tamp(view, frame, tcfg, push['pose']['offset_xy'], float(flat['areas'][area]['y']), (0.0, 0.0), x_range(flat),
                                             curb_mid(*seen['shot'], frame, view['gap']))
        log.info(tamp_line(tp))
        hand.ready(tcfg['plate']['force_steps'])
        result = record['tamp'] = {}
        run_tamp(robot, hand, ForceWatch(robot), tp, tcfg, push, flat, log, False, out=result)
        stage = None                                        # 다짐판을 받침에 꽂은 뒤
        log.info('다지기 끝. 다시 찍어 비교')
        shot = shoot('tamp_after')
        res2, placed = measure(shot)
        after = see_bed(*shot, placed, res2, frame, block, gone, push, scfg, dcfg['level'], view)
        log.info(view_line(after))
        c = record['tamp_compare'] = tamp_result(view, after, rates(after['same']), result['plate_settle_mm'])
        rows = record['blocks'] = compare(seen['res'], res2, tcfg['block_moved_mm'], gone)
        c.update(moved_mm=after['moved_mm'])
        for line in [*tamp_lines(c), *change_lines(rows)]:
            log.info(line)
        if stop_after == 'tamp':
            raise RunStop('stop_after:=tamp → 다지고 끝 (블록은 빼 둔 곳에 있음)')

        relay(plans, spots, lifts, after['mean_off_mm'], res0, aside, '블록 빼기 → ' + (f"v2 쓸기 {v2.get('strokes')}번 → " if v2 else '') + (f'밀기 {n}번 → ' if n or not v2 else '') + '다지기 → 다시 깔기')
    except Finished:
        pass
    except KeyboardInterrupt:
        record['error'] = 'Ctrl+C'
        record['holding'] = stage is not None
        print('Ctrl+C: 중단. 무언가를 쥐고 있을 수 있음')
        if robot is not None:
            try:
                robot._move_stop()
            except Exception as e:  # noqa: BLE001
                print(f'정지 명령 실패: {e} → 비상정지 확인')
        if stage:
            print(f'{HELD[stage][0]}을(를) 쥐고 있으면 → {HELD[stage][1]}')
    except RunStop as e:
        record['error'], record['holding'] = str(e), False
        print(f'보수 멈춤 ({STAGE_NAME[stage]}): {e}')
        try:
            go_home(robot, r)
        except Exception as e2:  # noqa: BLE001
            print(f'홈으로 못 감: {e2}')
    except (LiftAbort, PlaceError, PushAbort) as e:
        held = bool(getattr(e, 'holding', False))
        record['error'], record['holding'] = str(e), held
        print(f'보수 중단 ({STAGE_NAME[stage]}): {e}')
        if held:
            print(f'{HELD[stage][0]}을(를) 쥔 채 멈춰 있음 → 펜던트 알람을 확인한 뒤 {HELD[stage][1]}')
        elif stage == 'lift' and 'lift' in record:          # 집으러 간 뒤에 멈춤
            print('블록은 쥐고 있지 않음. 블록이 제자리에 있는지 볼 것')
    except Exception as e:  # noqa: BLE001
        record['error'], record['holding'] = str(e), stage is not None
        print(f'보수 실패 ({STAGE_NAME.get(stage, stage)}): {e}')
        if robot is not None and stage:
            print(f'로봇은 그 자리에 있음. 펜던트 알람을 확인하고, {HELD[stage][0]}을(를) 쥐고 있으면 {HELD[stage][1]}')
    finally:
        if st is not None:                                  # 12-28 chan: 끝·멈춤을 HMI 에
            st.final(record, stage)
            time.sleep(0.5)                                 # 노드를 닫기 전에 마지막 상태가 나가게
        if base is not None:
            record['stage'] = stage
            with open(base + '.json', 'w', encoding='utf-8') as f:
                json.dump(record, f, ensure_ascii=False, indent=1, default=str)
            print(f'기록 {base}.json')
        if lift_base is not None and 'plan' in lift_rec:          # repair_lift put_back 이 읽는 기록
            lift_rec.update(holding=stage == 'lift' and bool(record.get('holding')), error=record.get('error'))
            with open(lift_base + '.json', 'w', encoding='utf-8') as f:
                json.dump(lift_rec, f, ensure_ascii=False, indent=1, default=str)
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
