"""07-2 다짐판 시험: 블록을 뺀 자리를 찍고, 다짐판으로 두드린 뒤, 다시 찍어 얼마나 고르게 되고 내려갔는지 잰다.

실행 (로봇이 움직임. 옆에서 비상정지를 누를 수 있게. 다짐판은 거치대에 있고 그리퍼는 비어 있어야 함):
  ros2 run paving_inspect repair_tamp --ros-args -p cell:=12 -p dry_run:=true    # 다짐판을 집어 빈 자리 위에 떠 있기만
  ros2 run paving_inspect repair_tamp --ros-args -p cell:=12                     # 다지고 전후 비교
  ros2 run paving_inspect repair_tamp --ros-args -p cell:=12 -p replay:=자료.npz # 로봇 없이 저장한 깊이로 다질 수 있는지만 판정
  ros2 run paving_inspect repair_tamp --ros-args -p return_plate:=true           # 멈춘 뒤 쥐고 있는 다짐판을 거치대에 놓기만
  cell, area, pattern: repair_scrap 과 같음. dx, dy: 판이 치우쳐 보이면 BASE mm 로 더함 (dx + 는 줄 끝 쪽, dy + 는 바깥 경계석 쪽)

설정: config/repair_tamp.yaml, tamp_flat.yaml (거치대, 두드리기), repair_scrap.yaml.
기록: log_dir 의 tamp_*.json, 깊이 tamp_*_before.npz, tamp_*_after.npz
"""
import json
import os
import time

import numpy as np

from .depth_step import measure_aligned
from .depth_step_node import capture, go_home, load_hand_eye, param_text, plan_view, scene, wait_camera
from .repair_lift import compare, lift_level, unit_cells
from .repair_lift_node import change_lines, go_look
from .repair_scrap import ForceWatch, PushAbort, merge, put, rates, see_bed, view_line
from .repair_tamp import curb_mid, plan_line, plan_tamp, result_lines, run_tamp, setup, tamp_result, why_not, x_range
from .tcp_check import check_tcp


def main(args=None):
    import rclpy
    import yaml
    from ament_index_python.packages import get_package_share_directory
    from rclpy.signals import SignalHandlerOptions
    # Ctrl+C 때 정지 명령을 보내야 하므로 rclpy 가 먼저 닫지 않게 한다
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    share = os.path.join(get_package_share_directory('paving_inspect'), 'config')
    tmp = rclpy.create_node('paving_repair_tamp_param')

    def param(name, default):
        return tmp.declare_parameter(name, default).value
    names = (('config', 'repair_tamp.yaml'), ('scrap_config', 'repair_scrap.yaml'), ('lift_config', 'repair_lift.yaml'),
             ('tamp_config', 'tamp_flat.yaml'), ('depth_config', 'depth_step.yaml'), ('inspect_config', 'inspect.yaml'))
    paths = [param(k, os.path.join(share, f)) for k, f in names]
    area, cell, replay = param('area', 'upper'), int(param('cell', 0)), param('replay', '')
    dry_run, give_back = bool(param('dry_run', False)), bool(param('return_plate', False))
    shift = [float(param(k, 0.0)) for k in ('dx', 'dy')]
    pattern = param_text(tmp, 'pattern')
    tmp.destroy_node()
    node = robot = base = None
    record = {'area': area, 'cell': cell, 'dry_run': dry_run, 'shift': shift}
    try:
        got = []
        for p in paths:
            with open(p, encoding='utf-8') as f:
                got.append(yaml.safe_load(f))
        cfg, push, lift, flat, dcfg, insp = got
        if cell < 1 and not give_back:
            raise ValueError('뺀 칸 번호를 정해야 함: -p cell:=번호')
        # 공구 무게는 1차 다짐(tamp_flat.yaml)과 같게 설정한다. 12-28 10:42 실물: 비워 두어 set_tool 을 건너뛴 채 1차와 같은 자리·세기(49 N)로 두드리다 안전 정지
        scfg, r, cam = merge(push), {**insp['robot'], 'tool_name': flat['robot']['tool_name']}, dcfg['camera']
        node = rclpy.create_node('paving_repair_tamp', namespace=r['id'])
        log = node.get_logger()
        pattern = pattern or str(dcfg['layout']['pattern'])
        cells, frame, block = scene(insp, area, [], pattern, dcfg['layout'])
        gone = [] if give_back else [c.cell_id for c in unit_cells(cells, cell, block)[1]]
        record.update(pattern=pattern, gone=gone)

        def look(shot, last=None):
            res, placed = measure_aligned(*shot, cells, frame, block, dcfg['surface'], dcfg['joint'], lift_level(dcfg['level'], lift), dcfg['align'])
            if res['level']['reason'] == 'position':
                raise PushAbort('블록 묶음의 자리를 영상에서 못 맞춤')
            view = see_bed(*shot, placed, res, frame, block, gone, push, scfg, dcfg['level'], last)
            log.info(view_line(view))
            return view, res

        def decide(shot):
            view, res = look(shot)
            why = why_not(view, push['judge'])
            if why:
                raise PushAbort(f'다지지 않음. {why}')
            plan = plan_tamp(view, frame, cfg, push['pose']['offset_xy'], float(flat['areas'][area]['y']), shift, x_range(flat),
                              curb_mid(*shot, frame, view['gap']))
            log.info(plan_line(plan))
            record['plan'] = plan
            return view, res, plan
        if replay:
            with np.load(os.path.expanduser(replay), allow_pickle=False) as z:
                decide((list(z['depths']), z['K'], z['T']))
            return
        pose, v = plan_view(insp, frame, dcfg, load_hand_eye(cam['hand_eye'])), dict(dcfg['view'], vel=push['move']['vel'], acc=push['move']['acc'])
        topic = None if give_back else wait_camera(node, cam)
        from paving_common.geometry import Workspace
        from paving_common.robot_io import RobotIO

        from .rg2 import Rg2
        hand = Rg2(node)
        now, held = hand.connect(), cfg['plate']['held_mm']
        if give_back:
            if not held[0] <= now <= held[1]:
                raise ValueError(f'그리퍼 폭 {now:.1f} mm: 다짐판을 쥐고 있지 않음 (쥐었을 때 {held})')
        for (lo, hi), what in () if give_back else ((held, '다짐판이나 스크래퍼'), (lift['grip']['held_mm'], '블록')):
            if lo <= now <= hi:                              # 쥔 채 홈으로 가거나 그리퍼를 열면 안 된다
                raise ValueError(f'그리퍼가 {what} 폭({now:.1f} mm)으로 닫혀 있음: 쥔 것을 빼고 그리퍼를 벌린 뒤 다시')
        ws = Workspace(**{k: tuple(q) if isinstance(q, list) else q for k, q in insp['workspace'].items()})
        robot = RobotIO(node, ws, r['id'], r['model'])
        robot.setup(r.get('tool_name', ''), r.get('tcp_name', ''), r.get('set_autonomous', True))
        if give_back:
            check_tcp(robot, r)
            put(robot, hand, ForceWatch(robot), setup(cfg, push, flat), log)
            go_home(robot, r)
            return
        d = os.path.expanduser(cfg['log_dir'])
        os.makedirs(d, exist_ok=True)
        base = os.path.join(d, time.strftime('tamp_%Y%m%d_%H%M%S'))

        def shoot(name):
            go_look(robot, r, v, pose)
            shot = capture(node, cam, r['id'], topic)
            np.savez_compressed(f'{base}_{name}.npz', depths=np.stack(shot[0]), K=shot[1], T=shot[2], pattern=pattern)
            return shot
        view, res, plan = decide(shoot('before'))
        hand.ready(cfg['plate']['force_steps'])
        result = record['result'] = {}
        run_tamp(robot, hand, ForceWatch(robot), plan, cfg, push, flat, log, dry_run, out=result)
        if not dry_run:
            log.info('다지기 끝. 다시 찍어 비교')
            after, res2 = look(shoot('after'), view)
            rows = compare(res, res2, cfg['block_moved_mm'], gone)
            record['compare'] = c = tamp_result(view, after, rates(after['same']), result['plate_settle_mm'])
            c.update(moved_mm=after['moved_mm'], cells=rows)
            for line in [*result_lines(c), *change_lines(rows)]:
                log.info(line)
        go_home(robot, r)
    except KeyboardInterrupt:
        record['error'] = 'Ctrl+C'
        print('Ctrl+C: 중단. 다짐판을 쥐고 있을 수 있음')
        if robot is not None:
            try:
                robot._move_stop()
            except Exception as e:  # noqa: BLE001
                print(f'정지 명령 실패: {e} → 비상정지 확인')
    except PushAbort as e:
        record['error'], record['holding'] = str(e), e.holding
        print(f'다짐 시험 중단: {e}')
        if e.holding:
            print('다짐판을 쥔 채 멈춰 있음 → 펜던트 알람을 확인한 뒤 -p return_plate:=true (곧게 올린 다음 거치대에 놓음)')
    except Exception as e:  # noqa: BLE001
        record['error'] = str(e)
        print(f'다짐 시험 실패: {e}')
        if robot is not None:
            print('로봇은 그 자리에 있음. 펜던트 알람을 확인하고, 다짐판을 쥐고 있으면 -p return_plate:=true 로 놓을 것')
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
