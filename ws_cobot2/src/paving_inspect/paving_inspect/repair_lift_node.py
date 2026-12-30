"""07-2 블록 회수 시험: 블록을 잡아 20 mm 들었다가 제자리에 놓고, 전후 깊이 영상으로 옆 블록이 움직였는지 본다.

실행 (로봇이 움직임. 옆에서 비상정지를 누를 수 있게):
  ros2 run paving_inspect repair_lift --ros-args -p cell:=4 -p dry_run:=true    # 블록 30 mm 위까지만 가서 자리 확인
  ros2 run paving_inspect repair_lift --ros-args -p cell:=4                     # 잡아서 들었다가 놓기
  ros2 run paving_inspect repair_lift --ros-args -p cell:=4 -p replay:=자료.npz # 로봇 없이 저장한 깊이로 계획만
  -p to_road:=true    제자리 대신 두 인도 사이 도로의 빈 곳에 내려놓기 (못 놓으면 제자리에 되돌림)
  -p put_back:=true   블록을 쥔 채 멈췄을 때, 마지막 기록의 자리에 내려놓기 (cell 불필요)
  -p unseen_ok:=true  바깥 경계석의 깊이가 안 찍힐 때, 그 위에 물건이 없는 것을 눈으로 확인한 뒤에만
  cell: 뺄 칸 번호 (가로면 같은 줄 3장을 함께). area: upper | lower. pattern: depth_step 과 같음. dx, dy: 자리가 어긋나 보이면 BASE mm 로 더함

설정: config/repair_lift.yaml (촬영은 depth_step.yaml, 로봇·작업 범위·접촉 측정은 inspect.yaml).
기록: log_dir 의 lift_*.json, 전후 깊이 lift_*_before.npz, lift_*_after.npz
"""
import glob
import json
import math
import os
import time

import numpy as np

from .depth_step import measure_aligned, posx_to_matrix, view_pose
from .depth_step_node import capture, go_home, go_view, load_hand_eye, param_text, plan_view, scene, wait_camera
from .repair_lift import LiftAbort, compare, lift_level, plan_lift, plan_line, run_lift, run_put_back
from .repair_place import PlaceError, placed_height, plan_place
from .tcp_check import check_tcp


FAR_X, DOWN_X = 560.0, 540.0                                 # 이보다 먼 촬영 자리는 / 이 X 에서 미리 내려옴 (적재대 위는 높게 지나감)


def go_look(robot, r, v, pose, down_deg=10.0):
    """촬영 자세로 간다. 이미 촬영 높이(raise_z) 이상이고 공구가 아래를 보고 있으면 홈을 거치지 않고
    그 높이(촬영 자세와 둘 중 높은 쪽)에서 옆으로 옮긴 뒤 내려간다. 아니면 depth_step_node.go_view (위로 → 홈 → 촬영 자세).
    12-28 사용자: 단계 사이마다 홈을 거치는 것은 필요 없음."""
    check_tcp(robot, r)
    cur = list(robot.current_pos())
    a, b = (posx_to_matrix(p)[:3, 2] for p in (cur, pose))
    if cur[2] < v['raise_z'] - 1.0 or float(np.dot(a, b)) < math.cos(math.radians(down_deg)):
        go_view(robot, r, v, pose)
        return
    top = max(v['raise_z'], pose[2], 233.0)                    # 233: 놓기 노드의 이동 높이 (TRAVEL_Z)
    if cur[2] > top + 1.0:                                     # 12-30 13:56 실제: 양쪽 검사 뒤 336 에서 그 높이로 옆으로 가라고 해 '닿지 않음' 으로 거절됨 → 먼저 곧게 내려옴
        cur[2] = top
        robot.movel(cur, v['vel'], v['acc'])
    z = max(cur[2], pose[2])
    if pose[0] > FAR_X and z > pose[2] + 0.5:                  # 12-30 18:38 실제: 끝 줄 (618, -200) 을 233 으로 가려다 '닿지 않음' → 먼 자리는 DOWN_X 에서 촬영 높이로 내려온 뒤 옆으로
        if cur[0] < DOWN_X:
            t = (DOWN_X - cur[0]) / (pose[0] - cur[0])
            robot.movel([DOWN_X, cur[1] + t * (pose[1] - cur[1]), z, *pose[3:6]], v['vel'], v['acc'])
            robot.movel([DOWN_X, cur[1] + t * (pose[1] - cur[1]), *pose[2:6]], v['vel'], v['acc'])
        else:                                                  # 이미 먼 쪽: 제자리에서 내려옴
            robot.movel([*cur[:2], pose[2], *cur[3:6]], v['vel'], v['acc'])
        z = pose[2]
    robot.movel([pose[0], pose[1], z, *pose[3:6]], v['vel'], v['acc'])
    if z > pose[2] + 0.5:
        robot.movel(list(pose), v['vel'], v['acc'])
    time.sleep(v['settle_s'])


def change_lines(rows):
    out = ['칸 높이 변화 (전 → 후, 이웃 윗면 기준 mm)']
    for r in rows:
        num = [('  -  ' if q is None else f'{q:+5.1f}') for q in (r['before'], r['after'])]
        out.append(f"  {r['cell_id']:>2}: {num[0]} → {num[1]}" + ('' if r['diff'] is None else f"  ({r['diff']:+.1f})")
                   + ('  빼냄' if r['taken'] else '') + ('  ← 확인' if r['moved'] else ''))
    return out


def last_held(log_dir):
    """마지막 시험의 (기록 dict, 파일 앞부분). 블록을 쥔 채 끝난 것이 아니면 ValueError."""
    files = [f for f in sorted(glob.glob(os.path.join(log_dir, 'lift_*.json'))) if not f.endswith('_put_back.json')]
    if not files:
        raise ValueError(f'시험 기록이 없음: {log_dir}')
    with open(files[-1], encoding='utf-8') as f:
        rec = json.load(f)
    if not rec.get('holding') or 'plan' not in rec:
        raise ValueError(f'마지막 시험이 블록을 쥔 채 끝나지 않음: {files[-1]}')
    return rec, files[-1][:-len('.json')]


def main(args=None):
    import rclpy
    import yaml
    from ament_index_python.packages import get_package_share_directory
    from rclpy.signals import SignalHandlerOptions
    # Ctrl+C 때 정지 명령을 보내야 하므로 rclpy 가 먼저 닫지 않게 한다
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    share = os.path.join(get_package_share_directory('paving_inspect'), 'config')
    tmp = rclpy.create_node('paving_repair_lift_param')

    def param(name, default):
        return tmp.declare_parameter(name, default).value
    paths = [param(k, os.path.join(share, f)) for k, f in (('config', 'repair_lift.yaml'), ('depth_config', 'depth_step.yaml'), ('inspect_config', 'inspect.yaml'))]
    area, cell, replay = param('area', 'upper'), int(param('cell', 0)), param('replay', '')
    dry_run, check_after, unseen_ok = (bool(param(k, q)) for k, q in (('dry_run', False), ('check_after', True), ('unseen_ok', False)))
    put_back, to_road = bool(param('put_back', False)), bool(param('to_road', False))
    shift = [float(param(k, 0.0)) for k in ('dx', 'dy')]
    pattern = param_text(tmp, 'pattern')
    tmp.destroy_node()
    node = robot = base = None
    record = {'area': area, 'cell': cell, 'dry_run': dry_run, 'unseen_ok': unseen_ok, 'to_road': to_road}
    try:
        cfg, dcfg, insp = ({}, {}, {})
        for d, p in zip((cfg, dcfg, insp), paths):
            with open(p, encoding='utf-8') as f:
                d.update(yaml.safe_load(f))
        d = os.path.expanduser(cfg['log_dir'])
        if put_back:
            old, old_base = last_held(d)
            area, cell, pattern = old['area'], old['cell'], old['pattern']
            record.update(area=area, cell=cell, plan=old['plan'], put_back=os.path.basename(old_base))
        if cell < 1:
            raise ValueError('뺄 칸 번호를 정해야 함: -p cell:=번호')
        cfg['pose']['offset_xy'] = [a + b for a, b in zip(cfg['pose']['offset_xy'], shift)]
        r, cam = insp['robot'], dcfg['camera']
        node = rclpy.create_node('paving_repair_lift', namespace=r['id'])     # 두산 함수가 이 이름공간의 서비스를 부른다
        log = node.get_logger()
        pattern = pattern or str(dcfg['layout']['pattern'])
        cells, frame, block = scene(insp, area, [], pattern, dcfg['layout'])
        record['pattern'] = pattern

        def measure(depths, K, T):
            return measure_aligned(depths, K, T, cells, frame, block, dcfg['surface'], dcfg['joint'], lift_level(dcfg['level'], cfg), dcfg['align'])

        def plan_from(depths, K, T, look=None):
            """look: 손가락 자리 BASE [x, y] → 그 위에서 찍은 (depths, K, T). 없으면 안 보일 때 그대로 멈춘다."""
            res, placed = measure(depths, K, T)
            if res['level']['reason'] == 'position':
                raise LiftAbort('블록 묶음의 자리를 영상에서 못 맞춤')
            try:
                plan = plan_lift(depths, K, T, placed, res, frame, block, cell, cfg, unseen_ok)
            except LiftAbort as e:
                if e.look is None or look is None:
                    raise
                plan = plan_lift(depths, K, T, placed, res, frame, block, cell, cfg, unseen_ok, [look(e)])
            log.info(plan_line(plan))
            if plan['kind'] == 'V':
                log.warn('세로 블록은 손가락 폭 여유가 한쪽 약 1.8 mm 뿐 → dry_run 으로 자리를 먼저 볼 것')
            return res, plan

        def plan_road(shot, res, plan, T_top):
            spot = plan_place(*shot, frame, plan, res['level']['coef'], T_top, cfg, dcfg['level'])
            log.info(f"도로에 놓을 자리: X {spot['xy'][0]:.1f}, Y {spot['xy'][1]:.1f} (도로가 블록 윗면보다 {spot['road_from_top_mm']:+.1f} mm)")
            return spot
        if replay:
            with np.load(os.path.expanduser(replay), allow_pickle=False) as z:
                T_top = z['T']
                res, plan = plan_from(list(z['depths']), z['K'], T_top)
            if to_road:
                with np.load(os.path.expanduser(replay).replace('_before.npz', '_road.npz'), allow_pickle=False) as z:
                    plan_road((list(z['depths']), z['K'], z['T']), res, plan, T_top)
            return
        hand_eye, v = load_hand_eye(cam['hand_eye']), dict(dcfg['view'], vel=cfg['move']['vel'], acc=cfg['move']['acc'])
        pose = plan_view(insp, frame, dcfg, hand_eye)
        road_pose = view_pose([*cfg['place']['view_xy'], dcfg['surface']['expected_top_z']], v['distance_mm'], v['tool_orient'], hand_eye)
        topic = wait_camera(node, cam)
        from paving_common.geometry import Workspace
        from paving_common.robot_io import RobotIO

        from .rg2 import Rg2
        hand = Rg2(node)
        lo, hi = cfg['grip']['held_mm']
        now = hand.connect()
        if not put_back and lo <= now <= hi:                # 쥔 채 홈으로 가면 안 된다
            raise ValueError('그리퍼가 블록 폭으로 닫혀 있음: 쥐고 있으면 -p put_back:=true, 빈손이면 그리퍼를 벌리고 다시')
        ws = Workspace(**{k: tuple(q) if isinstance(q, list) else q for k, q in insp['workspace'].items()})
        if to_road and ws.check(road_pose):
            raise ValueError(f'도로 촬영 위치가 작업 범위 밖: {ws.check(road_pose)}')
        robot = RobotIO(node, ws, r['id'], r['model'])
        robot.setup(r.get('tool_name', ''), r.get('tcp_name', ''), r.get('set_autonomous', True))
        os.makedirs(d, exist_ok=True)
        base = os.path.join(d, time.strftime('lift_%Y%m%d_%H%M%S')) + ('_put_back' if put_back else '')

        def shoot(name, road=False):
            if road:                                        # 인도 촬영이나 놓기 뒤라 이미 높은 곳에 있다
                robot.movel(road_pose, v['vel'], v['acc'])
                time.sleep(v['settle_s'])
            else:
                go_look(robot, r, v, pose)
            shot = capture(node, cam, r['id'], topic)
            np.savez_compressed(f'{base}_{name}.npz', depths=np.stack(shot[0]), K=shot[1], T=shot[2], pattern=pattern)
            return shot

        def look_side(e):
            """손가락 자리가 안 보이면 카메라를 그 위로 옮겨 한 장 더 찍는다 (첫 사진의 빈 곳만 채움)."""
            side = view_pose([*e.look, dcfg['surface']['expected_top_z']], v['distance_mm'], v['tool_orient'], hand_eye)
            if ws.check(side):
                raise LiftAbort(f'{e} / 그 자리 위 촬영 위치가 작업 범위 밖: {ws.check(side)}')
            log.info(f'손가락 자리가 안 보여 카메라를 그 위(X {e.look[0]:.1f}, Y {e.look[1]:.1f})로 옮겨 다시 찍음')
            robot.movel(side, v['vel'], v['acc'])               # 촬영 자세에서 같은 높이로 옆으로만
            time.sleep(v['settle_s'])
            got = capture(node, cam, r['id'], topic)
            np.savez_compressed(f'{base}_side.npz', depths=np.stack(got[0]), K=got[1], T=got[2], pattern=pattern)
            return got
        spot = None
        if put_back:
            check_tcp(robot, r)
            record['result'] = run_put_back(robot, hand, old['plan'], cfg, log)
            with np.load(old_base + '_before.npz', allow_pickle=False) as z:
                before = measure(list(z['depths']), z['K'], z['T'])[0]
        else:
            shot = shoot('before')
            hand.ready(cfg['grip']['force_steps'])          # 이때 그리퍼가 닫힐 수 있어 블록에서 멀리 올라간 뒤에 부른다
            before, plan = plan_from(*shot, look=look_side)
            record['plan'], record['result'] = plan, {}
            if to_road:
                spot = record['spot'] = plan_road(shoot('road', True), before, plan, shot[2])
            run_lift(robot, hand, plan, cfg, insp['probe'], log, dry_run, out=record['result'], spot=spot)
        if not dry_run:
            on_road = record['result'].get('where') == 'road'
            log.info('도로에 놓음' if on_road else '제자리에 놓음')
            if check_after:
                if on_road:
                    up = record['placed_mm'] = placed_height(*shoot('road_after', True), frame, spot, dcfg['level'])
                    log.info(f"도로에 놓인 블록 높이 {up} mm (블록 두께 {cfg['place']['block_mm']:.0f})" + ('' if up is not None and abs(up - cfg['place']['block_mm']) < 4 else '  ← 확인'))
                record['change'] = compare(before, measure(*shoot('after'))[0], cfg['after']['moved_mm'], plan['cells'] if on_road else ())
                for line in change_lines(record['change']):
                    log.info(line)
        go_home(robot, r)
    except KeyboardInterrupt:
        record['error'] = 'Ctrl+C'
        print('Ctrl+C: 중단. 블록을 쥐고 있을 수 있음')
        if robot is not None:
            try:
                robot._move_stop()
            except Exception as e:  # noqa: BLE001
                print(f'정지 명령 실패: {e} → 비상정지 확인')
    except (LiftAbort, PlaceError) as e:
        e.holding = getattr(e, 'holding', False)            # PlaceError 가 여기까지 오는 것은 잡기 전
        record['error'], record['holding'] = str(e), e.holding
        print(f'회수 시험 중단: {e}')
        if e.holding:
            print('블록을 쥔 채 멈춰 있음 → 로봇을 옮기지 말고 -p put_back:=true 로 제자리에 놓기')
    except Exception as e:  # noqa: BLE001
        record['error'] = str(e)
        print(f'회수 시험 실패: {e}')
        if robot is not None:
            print('로봇은 그 자리에 있음. 블록을 쥐고 있는지, 펜던트에 알람이 있는지 확인')
    finally:
        if base is not None:
            with open(base + '.json', 'w', encoding='utf-8') as f:
                json.dump(record, f, ensure_ascii=False, indent=1)
            print(f'기록 {base}.json')
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
