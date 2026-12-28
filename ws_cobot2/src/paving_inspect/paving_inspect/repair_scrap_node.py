"""07-2 스크래퍼 시험: 블록을 뺀 자리를 찍어 다음에 할 일(밀기, 다짐판, 자갈 보충)을 정하고, 밀기면 X축과 나란히 왕복하며 고른 뒤 다시 찍는다.

실행 (로봇이 움직임. 옆에서 비상정지를 누를 수 있게. 스크래퍼는 받침에 꽂혀 있고 그리퍼는 비어 있어야 함):
  ros2 run paving_inspect repair_scrap --ros-args -p cell:=12 -p dry_run:=true    # 스크래퍼를 집어 자갈 위에 뜬 채 지나가기만
  ros2 run paving_inspect repair_scrap --ros-args -p cell:=12                     # 한 번 고르고 다음 할 일을 알림
  ros2 run paving_inspect repair_scrap --ros-args -p cell:=12 -p auto:=true       # 더 밀 필요가 없을 때까지 찍기 → 판정 → 밀기를 반복
  ros2 run paving_inspect repair_scrap --ros-args -p cell:=12 -p replay:=자료.npz # 로봇 없이 저장한 깊이로 판정만
  cell: 뺀 칸 번호 (가로면 같은 줄 3장이 모두 빠져 있어야 함). area, pattern: repair_lift 와 같음
  dx, dy: dry_run 에서 날이 치우쳐 보이면 BASE mm 로 더함 (dy 가 + 면 바깥 경계석 쪽)
  ros2 run paving_inspect repair_scrap --ros-args -p return_scraper:=true          # 멈춘 뒤 쥐고 있는 스크래퍼를 받침에 꽂기만
  -p touch:=true  옆 블록 윗면에 날을 대서 날끝 높이를 다시 잼 (스크래퍼나 받침이 바뀌었을 때만)

설정: config/repair_scrap.yaml (촬영은 depth_step.yaml, 로봇·작업 범위는 inspect.yaml).
판정은 repair_next.py. 다짐판, 보충, 덜어내기는 알리기만 하고 하지 않는다.
기록: log_dir 의 scrap_*.json, 깊이 scrap_*_before.npz, scrap_*_after1.npz (밀 때마다 after2, ...)
"""
import json
import os
import time

import numpy as np

from .depth_step import measure_aligned
from .repair_lift_node import go_look
from .depth_step_node import capture, go_home, load_hand_eye, param_text, plan_view, scene, wait_camera
from .repair_lift import lift_level, unit_cells
from .repair_next import NAMES, next_step
from .repair_scrap import ForceWatch, PushAbort, compare_push, merge, plan_lines, plan_push, put, run_push, see_bed, view_line


def result_lines(c):
    b, a = c['before'], c['after']
    return [f"구역 높이 차이 {b['flat_mm']:.1f} → {a['flat_mm']:.1f}, 솟은 곳 {b['high_mm']:.1f} → {a['high_mm']:.1f}, 파인 곳 {b['low_mm']:.1f} → {a['low_mm']:.1f} mm "
            + ('(기준 합격)' if c['accepted'] else '(아직 기준에 못 미침: 1.0, 2.5, 3.0 이하)'),
            f"계산과의 차이 {c['error_expected_mm']:.1f} mm (안 변했다고 볼 때 {c['error_unchanged_mm']:.1f}), 자갈 양 {c['volume_change_ml']:+.1f} mL"]


def main(args=None):
    import rclpy
    import yaml
    from ament_index_python.packages import get_package_share_directory
    from rclpy.signals import SignalHandlerOptions
    # Ctrl+C 때 정지 명령을 보내야 하므로 rclpy 가 먼저 닫지 않게 한다
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    share = os.path.join(get_package_share_directory('paving_inspect'), 'config')
    tmp = rclpy.create_node('paving_repair_scrap_param')

    def param(name, default):
        return tmp.declare_parameter(name, default).value
    names = (('config', 'repair_scrap.yaml'), ('lift_config', 'repair_lift.yaml'),
             ('depth_config', 'depth_step.yaml'), ('inspect_config', 'inspect.yaml'))
    paths = [param(k, os.path.join(share, f)) for k, f in names]
    area, cell, replay, dry_run = param('area', 'upper'), int(param('cell', 0)), param('replay', ''), bool(param('dry_run', False))
    touch, give_back = bool(param('touch', False)), bool(param('return_scraper', False))
    auto = bool(param('auto', False))
    shift = [float(param(k, 0.0)) for k in ('dx', 'dy')]
    pattern = param_text(tmp, 'pattern')
    tmp.destroy_node()
    node = robot = base = None
    record = {'area': area, 'cell': cell, 'dry_run': dry_run, 'touch': touch, 'auto': auto, 'shift': shift}
    try:
        got = []
        for p in paths:
            with open(p, encoding='utf-8') as f:
                got.append(yaml.safe_load(f))
        cfg, lift, dcfg, insp = got
        if cell < 1 and not give_back:
            raise ValueError('뺀 칸 번호를 정해야 함: -p cell:=번호')
        cfg['pose']['offset_xy'] = [a + b for a, b in zip(cfg['pose']['offset_xy'], shift)]
        scfg, r, cam = merge(cfg), insp['robot'], dcfg['camera']
        node = rclpy.create_node('paving_repair_scrap', namespace=r['id'])
        log = node.get_logger()
        pattern = pattern or str(dcfg['layout']['pattern'])
        cells, frame, block = scene(insp, area, [], pattern, dcfg['layout'])
        gone = [] if give_back else [c.cell_id for c in unit_cells(cells, cell, block)[1]]
        record.update(pattern=pattern, gone=gone)

        def measure(depths, K, T):
            return measure_aligned(depths, K, T, cells, frame, block, dcfg['surface'], dcfg['joint'], lift_level(dcfg['level'], lift), dcfg['align'])

        def judge(shot, last=None, done=()):
            """찍은 것 하나 → (view, 다음 할 일). last, done: 바로 앞의 view 와 지금까지 민 결과."""
            res, placed = measure(*shot)
            if res['level']['reason'] == 'position':
                raise PushAbort('블록 묶음의 자리를 영상에서 못 맞춤')
            view = see_bed(*shot, placed, res, frame, block, gone, cfg, scfg, dcfg['level'], last)
            log.info(view_line(view))
            if last is not None:
                done.append(compare_push(last['bed'], view['same'], last['expect'], scfg))
                for line in result_lines(done[-1]):
                    log.info(line)
            step = next_step(view, lambda: plan_push(view, frame, cfg, scfg), done, cfg, scfg['accept'])
            log.info(f"판정: {NAMES[step['action']]} - {step['why']}")
            for line in plan_lines(step['plan']) if step['action'] == 'SCRAPE' else ():
                log.info(line)
            record.setdefault('steps', []).append({**{k: q for k, q in view.items() if k not in ('bed', 'gap', 'same')},
                                                   **{k: q for k, q in step.items() if k != 'plan'}, 'compare': done[-1] if last is not None else None})
            return view, step
        if replay:
            with np.load(os.path.expanduser(replay), allow_pickle=False) as z:
                judge((list(z['depths']), z['K'], z['T']))
            return
        pose, v = plan_view(insp, frame, dcfg, load_hand_eye(cam['hand_eye'])), dict(dcfg['view'], vel=cfg['move']['vel'], acc=cfg['move']['acc'])
        topic = None if give_back else wait_camera(node, cam)
        from paving_common.geometry import Workspace
        from paving_common.robot_io import RobotIO

        from .rg2 import Rg2
        hand = Rg2(node)
        now, held = hand.connect(), cfg['scraper']['held_mm']
        if give_back:
            if not held[0] <= now <= held[1]:
                raise ValueError(f'그리퍼 폭 {now:.1f} mm: 스크래퍼를 쥐고 있지 않음 (쥐었을 때 {held})')
        for (lo, hi), what in () if give_back else ((held, '스크래퍼'), (lift['grip']['held_mm'], '블록')):
            if lo <= now <= hi:                              # 쥔 채 홈으로 가거나 그리퍼를 열면 안 된다
                raise ValueError(f'그리퍼가 {what} 폭({now:.1f} mm)으로 닫혀 있음: 쥔 것을 빼고 그리퍼를 벌린 뒤 다시')
        ws = Workspace(**{k: tuple(q) if isinstance(q, list) else q for k, q in insp['workspace'].items()})
        robot = RobotIO(node, ws, r['id'], r['model'])
        robot.setup(r.get('tool_name', ''), r.get('tcp_name', ''), r.get('set_autonomous', True))
        if give_back:
            put(robot, hand, ForceWatch(robot), cfg, log)
            go_home(robot, r)
            return
        d = os.path.expanduser(cfg['log_dir'])
        os.makedirs(d, exist_ok=True)
        base = os.path.join(d, time.strftime('scrap_%Y%m%d_%H%M%S'))

        def shoot(name):
            go_look(robot, r, v, pose)
            shot = capture(node, cam, r['id'], topic)
            np.savez_compressed(f'{base}_{name}.npz', depths=np.stack(shot[0]), K=shot[1], T=shot[2], pattern=pattern)
            return shot
        done = []
        view, step = judge(shoot('before'))
        while step['action'] == 'SCRAPE' and len(done) < (cfg['judge']['passes_max'] if auto else 1):
            plan = step['plan']
            if not done:
                hand.ready(cfg['scraper']['force_steps'])    # 그리퍼가 움직일 수 있어 높은 촬영 자세에서 부른다
            view['expect'] = expect = plan.pop('expect')
            result = {}
            record.setdefault('pushes', []).append({'plan': plan, 'result': result})
            run_push(robot, hand, ForceWatch(robot), plan, cfg, log, dry_run, touch, out=result)
            if dry_run:
                break
            log.info('밀기 끝. 다시 찍어 비교')
            last = view
            view, step = judge(shoot(f'after{len(done) + 1}'), last, done)
            np.savez_compressed(f'{base}_beds{len(done)}.npz', before=last['bed'], after=view['same'], expect=expect)
        go_home(robot, r)
    except KeyboardInterrupt:
        record['error'] = 'Ctrl+C'
        print('Ctrl+C: 중단. 스크래퍼를 쥐고 있을 수 있음')
        if robot is not None:
            try:
                robot._move_stop()
            except Exception as e:  # noqa: BLE001
                print(f'정지 명령 실패: {e} → 비상정지 확인')
    except PushAbort as e:
        record['error'], record['holding'] = str(e), e.holding
        print(f'밀기 시험 중단: {e}')
        if e.holding:
            print('스크래퍼를 쥔 채 멈춰 있을 수 있음 → 받침에 꽂다가 막힌 것이면 손으로 받치고 그리퍼를 열어 뺄 것')
    except Exception as e:  # noqa: BLE001
        record['error'] = str(e)
        print(f'밀기 시험 실패: {e}')
        if robot is not None:
            print('로봇은 그 자리에 있음. 펜던트 알람을 확인하고, 스크래퍼를 쥐고 있으면 -p return_scraper:=true 로 꽂을 것')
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
