"""06-1 깊이 단차 측정 실행. 로봇이 촬영 위치로 직접 간다. 블록에는 닿지 않고 그리퍼는 건드리지 않는다.

흐름: 카메라 확인 → TCP 확인 → 제자리에서 위로 → 홈 → 인도 위 촬영 위치 → 깊이 촬영·계산 → 홈

  ros2 run paving_inspect depth_step                                        # 위쪽 인도 전체
  ros2 run paving_inspect depth_step --ros-args -p move:=false              # 안 움직이고 지금 자세에서 (TCP 설정도 안 바꿈)
  ros2 run paving_inspect depth_step --ros-args -p pattern:=2               # 블록 배치 (설정 기본은 depth_step.yaml 의 layout.pattern)
  ros2 run paving_inspect depth_step --ros-args -p area:=lower -p cells:="[3,6]"
  ros2 run paving_inspect depth_step --ros-args -p watch:=true              # 측정·이동 없이 실시간 화면만 (q 로 끝)
  ros2 run paving_inspect depth_step --ros-args -p transport:=raw           # 압축 안 된 깊이로 (auto | raw | compressed)
  ros2 run paving_inspect depth_step --ros-args -p show:=false              # 측정 중 실시간 화면 끄기
  ros2 run paving_inspect depth_step --ros-args -p replay:=/경로/depth_....npz   # 저장한 깊이로 다시 계산 (로봇·카메라 없이)

결과: log_dir 의 depth_YYYYmmdd_HHMMSS.npz (깊이 원본, K, 카메라 자세), .json (판정), .png (위에서 본 그림)
"""
import json
import os
import time

import cv2
import numpy as np

from paving_common.geometry import AreaFrame, Workspace

from .depth_judge import judge_depth, judge_lines
from .depth_step import UNCERTAIN, camera_pose, measure_aligned, moved, result_lines, view_pose
from .depth_step_view import render, render_camera
from .layout import build_cells, grid_extent
from .pattern_cells import pattern_cells, pattern_code
from .repair_judge import load_limits
from .tcp_check import check_tcp


def decode_depth(msg):
    """sensor_msgs/Image (16UC1, mm) 또는 compressedDepth 의 CompressedImage → 배열."""
    if hasattr(msg, 'format'):
        if not msg.format.startswith('16UC1') or 'compressedDepth' not in msg.format:
            raise RuntimeError(f'압축 깊이 형식이 16UC1 compressedDepth 가 아님: {msg.format}')
        data = np.frombuffer(bytes(msg.data), np.uint8)[12:]      # 앞 12바이트는 compressed_depth_image_transport 의 설정값
        a = cv2.imdecode(data, cv2.IMREAD_UNCHANGED) if len(data) else None        # PNG 만. RVL 은 None 이 된다
        if a is None or a.dtype != np.uint16 or a.ndim != 2:
            raise RuntimeError(f'압축 깊이를 풀지 못함 (PNG 16비트가 아님): {msg.format}')
        return a
    if msg.encoding not in ('16UC1', 'mono16'):
        raise RuntimeError(f'깊이 형식이 16UC1 이 아님: {msg.encoding}')
    a = np.frombuffer(bytes(msg.data), '>u2' if msg.is_bigendian else '<u2').reshape(msg.height, msg.step // 2)
    a = a[:, :msg.width].astype(np.uint16)
    a[a > 10000] = 0                       # 10 m 넘는 값은 잘못된 깊이. 압축기(depth_max 10 m)와 똑같이 없음으로
    return a


def load_hand_eye(path):
    path = os.path.expanduser(path)
    if not os.path.exists(path):
        raise RuntimeError(f'카메라 보정 파일이 없음: {path}')
    m = np.load(path, allow_pickle=False)
    if m.shape != (4, 4) or not np.isfinite(m).all() or not np.allclose(m[:3, :3] @ m[:3, :3].T, np.eye(3), atol=1e-2):
        raise RuntimeError(f'카메라 보정 파일이 4x4 변환이 아님: {path}')
    return m


def scene(insp, area, ids, pattern='2', layout=None):
    """→ (칸 목록, 좌표계, 블록 크기). 패턴 2 는 inspect.yaml 의 격자, 나머지는 layout (depth_step.yaml) 의 인도 경계로 계산."""
    code = pattern_code(pattern)
    if insp['layout'].get('pattern', 'grid') != 'grid':
        raise ValueError('깊이 단차는 grid 배치만 지원합니다')
    offs = insp['area'].get('offset_y') or {'upper': 0.0}
    if area not in offs:
        raise ValueError(f'area 는 {sorted(offs)} 중 하나: {area}')
    o, p = ([q[0], q[1] + offs[area]] for q in (insp['area']['origin_xy'], insp['area']['x_axis_point_xy']))
    size = insp['area'].get('size_uv')
    frame = AreaFrame(tuple(o), tuple(p))
    if code == 'grid':
        cells = build_cells(insp['layout'], tuple(size) if size else None)
    else:
        cells = pattern_cells(code, layout['beds'][area], layout['gap_mm'], frame, insp['layout']['block'])
    if ids:
        unknown = set(ids) - {c.cell_id for c in cells}
        if unknown:
            raise ValueError(f'없는 칸 번호: {sorted(unknown)}')
        cells = [c for c in cells if c.cell_id in ids]
    return cells, frame, insp['layout']['block']


def area_level(level, area):
    """기준면 설정에서 그 인도 값 (by_area) 을 덮어쓴 것. 카메라가 보는 블록 면의 기울기가 인도마다 다르다 (12-28 아래쪽 X 0.006, 위쪽 0.029)."""
    return {**{k: v for k, v in level.items() if k != 'by_area'}, **(level.get('by_area') or {}).get(area, {})}


def plan_view(insp, frame, cfg, hand_eye):
    """인도 가운데를 보는 촬영 자세 (TCP posx). 작업 범위 밖이면 ValueError."""
    eu, ev = insp['area'].get('size_uv') or grid_extent(insp['layout'])
    v = cfg['view']
    pose = view_pose([*frame.to_base(eu / 2, ev / 2), cfg['surface']['expected_top_z']], v['distance_mm'], v['tool_orient'], hand_eye)
    ws = Workspace(**{k: tuple(q) if isinstance(q, list) else q for k, q in insp['workspace'].items()})
    why = ws.check(pose)
    if why:
        raise ValueError(f'촬영 위치가 작업 범위 밖: {why}')
    return pose


def go_home(robot, r):
    robot.movej(r['home_j'], r['home_vel'], r['home_acc'])


def go_view(robot, r, v, pose):
    """TCP 확인 → 제자리에서 위로 → 홈 → 촬영 자세. 어느 하나라도 실패하면 예외라 다음으로 안 간다."""
    check_tcp(robot, r)
    cur = list(robot.current_pos())
    if cur[2] < v['raise_z'] - 1.0:
        robot.movel([*cur[:2], v['raise_z'], *cur[3:6]], v['vel'], v['acc'])
    go_home(robot, r)
    robot.movel(pose, v['vel'], v['acc'])
    time.sleep(v['settle_s'])


def subscribe_depth(node, topic, callback, depth):
    """compressedDepth 토픽이면 압축, 아니면 원본으로 구독."""
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CompressedImage, Image
    if topic.endswith('/compressedDepth'):                 # 놓친 장을 다시 받느라 밀리지 않게. 다음 장이 곧 온다
        return node.create_subscription(CompressedImage, topic, callback, QoSProfile(depth=depth, reliability=ReliabilityPolicy.BEST_EFFORT))
    return node.create_subscription(Image, topic, callback, depth)


def wait_camera(node, cfg):
    """움직이기 전에 깊이 영상이 들어오는지 확인하고, 쓸 토픽을 돌려준다. auto 는 압축(무손실)을 먼저 보고 안 오면 원본."""
    import rclpy
    raw, mode = cfg['depth_topic'], cfg['transport']
    if mode not in ('auto', 'raw', 'compressed'):
        raise ValueError(f'camera.transport 는 auto | raw | compressed: {mode}')
    tries = [] if mode == 'raw' else [(raw + '/compressedDepth', cfg['compressed_wait_s'] if mode == 'auto' else cfg['timeout_s'])]
    if mode != 'compressed':
        tries.append((raw, cfg['timeout_s']))
    why = ''
    for topic, wait in tries:
        got = []
        sub = subscribe_depth(node, topic, got.append, 5)
        t_end = time.monotonic() + wait
        while not got and time.monotonic() < t_end:
            rclpy.spin_once(node, timeout_sec=0.1)
        node.destroy_subscription(sub)
        if got:
            try:
                decode_depth(got[0])
            except RuntimeError as e:                      # 풀 수 없는 형식이면 다음 토픽으로
                why = f' ({e})'
                node.get_logger().warn(f'{topic}: {e}')
                continue
            node.get_logger().info(f"깊이 토픽 {topic} ({len(got[0].data) / 1e6:.2f} MB/장)")
            return topic
    raise RuntimeError(f"깊이 영상이 안 들어옴{why} ({', '.join(t for t, _ in tries)}) → 로봇을 움직이지 않음. 카메라 확인")


class LiveView:
    """실시간 창. 화면이 없거나 창에 문제가 생기면 알리고 끈다. 측정은 계속한다."""
    NAME = 'depth_step'

    def __init__(self, log, draw):
        self.log, self.draw, self.on, self.quit = log, draw, bool(os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')), False
        if not self.on:
            log.warn('화면(DISPLAY)이 없음 → 실시간 창 없이 진행')

    def update(self, depths, K, T, title):
        if not self.on:
            return
        try:
            cv2.imshow(self.NAME, self.draw(depths, K, T, title))
            self.pump()
        except Exception as e:  # noqa: BLE001
            self.on = False
            self.log.warn(f'실시간 창을 끔: {e}')

    def pump(self):
        """창이 멈춰 보이지 않게 자주 부른다. q 나 Esc 를 누르면 quit."""
        if self.on and cv2.waitKey(1) & 0xFF in (ord('q'), 27):
            self.quit = True

    def close(self):
        if self.on:
            cv2.destroyAllWindows()
            cv2.waitKey(1)
            self.on = False


def flange_reader(node, cfg, robot_id):
    """플랜지 자세를 읽는 함수를 돌려준다."""
    import rclpy
    from dsr_msgs2.srv import GetCurrentToolFlangePosx
    cli = node.create_client(GetCurrentToolFlangePosx, f'/{robot_id}/dsr_controller2/aux_control/get_current_tool_flange_posx')
    if not cli.wait_for_service(timeout_sec=cfg['timeout_s']):
        raise RuntimeError(f'서비스 없음: {cli.srv_name} → bringup 확인')

    def flange():
        f = cli.call_async(GetCurrentToolFlangePosx.Request(ref=0))
        rclpy.spin_until_future_complete(node, f, timeout_sec=cfg['timeout_s'])
        if not f.done() or f.result() is None or not f.result().success:
            raise RuntimeError('플랜지 자세를 읽지 못함')
        return [float(v) for v in f.result().pos]
    return flange


def watch(node, cfg, robot_id, view, topic):
    """측정·이동·기록 없이 화면만. 로봇을 다른 방법으로 움직이면 멈춘 뒤의 영상부터 맞는다. q, Esc, Ctrl+C 로 끝."""
    import rclpy
    from sensor_msgs.msg import CameraInfo
    hand_eye = load_hand_eye(cfg['hand_eye'])
    flange = flange_reader(node, cfg, robot_id)
    got, info = [], []
    subscribe_depth(node, topic, got.append, 1)
    node.create_subscription(CameraInfo, cfg['info_topic'], info.append, 1)
    node.get_logger().info('실시간 화면만 (로봇은 안 움직임). 창에서 q 를 누르면 끝')
    n, last = 0, time.monotonic()
    while view.on and not view.quit:
        rclpy.spin_once(node, timeout_sec=0.05)
        view.pump()
        if got and info:
            m, now = got[-1], time.monotonic()
            got.clear()
            n += 1
            T = camera_pose(flange(), cfg['tcp_len_mm'], hand_eye)
            view.update([decode_depth(m)], np.array(info[-1].k, float).reshape(3, 3), T,
                        f'LIVE  frame {n}  ({now - last:.1f} s since last)  q: quit')
            last = now


def capture(node, cfg, robot_id, topic, view=None):
    """멈춘 자세에서 깊이 영상 여러 장. view 가 있으면 한 장 올 때마다 그린다 (최근 3장으로 계산해 늦어지지 않게). 반환 (깊이 목록, K, BASE→카메라)."""
    import rclpy
    from sensor_msgs.msg import CameraInfo
    hand_eye = load_hand_eye(cfg['hand_eye'])
    flange = flange_reader(node, cfg, robot_id)
    log = node.get_logger()
    log.info('플랜지 자세 읽는 중 (로봇은 안 움직임)')
    before = flange()                      # 자세를 읽은 뒤에 구독해야 그 뒤에 찍힌 영상만 모인다
    got, info = [], []

    def keep(m):                           # 너무 붙어서 찍힌 장은 노이즈가 비슷해 여러 장 쓰는 뜻이 없으므로 건너뛴다
        t = [q.header.stamp.sec + q.header.stamp.nanosec * 1e-9 for q in (*got[-1:], m)]
        if len(t) == 1 or t[0] == t[1] == 0 or t[1] - t[0] >= cfg['frame_gap_s']:
            got.append(m)
    subs = [subscribe_depth(node, topic, keep, 5),
            node.create_subscription(CameraInfo, cfg['info_topic'], info.append, 5)]
    log.info(f"깊이 영상 기다리는 중: {cfg['frames']}장, 최대 {cfg['frames_timeout_s']:.0f} s")
    t0, shown = time.monotonic(), 0
    while (len(got) < cfg['frames'] or not info) and time.monotonic() - t0 < cfg['frames_timeout_s']:
        rclpy.spin_once(node, timeout_sec=0.1)
        if len(got) != shown:
            shown = len(got)
            log.info(f"  깊이 {shown}장 ({time.monotonic() - t0:.0f} s)")
            if view is not None and info:
                view.update([decode_depth(m) for m in got[-3:]], np.array(info[-1].k, float).reshape(3, 3),
                            camera_pose(before, cfg['tcp_len_mm'], hand_eye), f"MEASURING  {shown}/{cfg['frames']}  {time.monotonic() - t0:.0f} s")
        if view is not None:
            view.pump()
    for s in subs:
        node.destroy_subscription(s)
    log.info(f"깊이 {len(got)}/{cfg['frames']}장 받음 ({time.monotonic() - t0:.1f} s)")
    if len(got) < cfg['min_frames'] or not info:
        raise RuntimeError(f"영상 부족: 깊이 {len(got)}장 (최소 {cfg['min_frames']}장), camera_info {'있음' if info else '없음'} "
                           f"({topic}, {cfg['info_topic']})")
    mm, deg = moved(before, flange())
    if mm > cfg['still_mm'] or deg > cfg['still_deg']:
        raise RuntimeError(f'촬영 중 로봇이 움직임: {mm:.2f} mm, {deg:.2f}°')
    depths = [decode_depth(m) for m in got[:cfg['frames']]]
    if depths[0].shape != (info[-1].height, info[-1].width):
        raise RuntimeError(f'깊이 {depths[0].shape} 와 camera_info ({info[-1].height}, {info[-1].width}) 크기가 다름')
    return depths, np.array(info[-1].k, float).reshape(3, 3), camera_pose(before, cfg['tcp_len_mm'], hand_eye)


def param_text(node, name):
    """-p pattern:=1 은 정수, -p pattern:=VVVHHH 는 문자열로 들어오므로 둘 다 받는다. 안 주면 ''."""
    from rcl_interfaces.msg import ParameterDescriptor
    v = node.declare_parameter(name, '', ParameterDescriptor(dynamic_typing=True)).value
    return '' if v is None else str(v)


def main(args=None):
    import rclpy
    import yaml
    from ament_index_python.packages import get_package_share_directory
    from rclpy.signals import SignalHandlerOptions
    # Ctrl+C 때 정지 명령을 보내야 하므로 rclpy 가 먼저 닫지 않게 한다
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    share = os.path.join(get_package_share_directory('paving_inspect'), 'config')
    tmp = rclpy.create_node('paving_depth_step_param')

    def param(name, default):
        return tmp.declare_parameter(name, default).value
    path, insp_path = (param(k, os.path.join(share, f)) for k, f in (('config', 'depth_step.yaml'), ('inspect_config', 'inspect.yaml')))
    area, replay, move = param('area', 'upper'), param('replay', ''), bool(param('move', True))
    pattern, transport = param_text(tmp, 'pattern'), param('transport', '')
    show, only_watch = bool(param('show', True)), bool(param('watch', False))
    ids = [int(i) for i in param('cells', [0]) if i > 0]
    tmp.destroy_node()
    node = robot = view = None
    try:
        with open(path, encoding='utf-8') as f:
            cfg = yaml.safe_load(f)
        with open(insp_path, encoding='utf-8') as f:
            insp = yaml.safe_load(f)
        max_recheck = load_limits(os.path.join(share, 'repair_judge.yaml'))['max_recheck']
        cfg['camera']['transport'] = transport or cfg['camera']['transport']
        r, base = insp['robot'], None
        node = rclpy.create_node('paving_depth_step', namespace=r['id'])     # 두산 함수가 이 이름공간의 서비스를 부른다
        log = node.get_logger()
        if replay and not pattern:                          # 옛 자료에는 패턴이 없다
            with np.load(os.path.expanduser(replay), allow_pickle=False) as z:
                pattern = str(z['pattern']) if 'pattern' in z else ''
        given = bool(pattern)
        pattern = pattern or str(cfg['layout']['pattern'])
        cells, frame, block = scene(insp, area, ids, pattern, cfg['layout'])
        whole = scene(insp, area, [], pattern, cfg['layout'])[0]
        log.info(f"패턴 {pattern} ({pattern_code(pattern)}). 실제 배치와 다르면 단차가 틀림 → -p pattern:=번호")
        if replay and not given:
            log.warn('저장 자료에 패턴이 없어 설정값을 씀')

        def judge(depths, K, T):
            return measure_aligned(depths, K, T, cells, frame, block, cfg['surface'], cfg['joint'], area_level(cfg['level'], area), cfg['align'], whole)

        def draw(depths, K, T, title):
            res, placed = judge(depths, K, T)
            if res['level']['reason'] in ('few_cells', 'no_level'):
                title += f"   NO BLOCKS FOUND HERE ({area}), colors not valid"
            return render_camera(depths[-1], K, T, placed, frame, block, res, title)
        if only_watch or (show and not replay):
            view = LiveView(log, draw)
        if only_watch:
            return watch(node, cfg['camera'], r['id'], view, wait_camera(node, cfg['camera']))
        if replay:
            with np.load(os.path.expanduser(replay), allow_pickle=False) as z:
                depths, K, T = list(z['depths']), z['K'], z['T']
        else:
            cam = cfg['camera']
            hand_eye = load_hand_eye(cam['hand_eye'])
            if not move:
                topic = wait_camera(node, cam)
            else:
                pose = plan_view(insp, frame, cfg, hand_eye)
                topic = wait_camera(node, cam)
                from paving_common.robot_io import RobotIO
                ws = Workspace(**{k: tuple(q) if isinstance(q, list) else q for k, q in insp['workspace'].items()})
                robot = RobotIO(node, ws, r['id'], r['model'])
                robot.setup(r.get('tool_name', ''), r.get('tcp_name', ''), r.get('set_autonomous', True))
                go_view(robot, r, cfg['view'], pose)
            depths, K, T = capture(node, cam, r['id'], topic, view)
            d = os.path.expanduser(cfg['log_dir'])
            os.makedirs(d, exist_ok=True)
            base = os.path.join(d, time.strftime('depth_%Y%m%d_%H%M%S'))
            np.savez_compressed(base + '.npz', depths=np.stack(depths), K=K, T=T, pattern=pattern)
        log.info(f'카메라 위치 (BASE) {T[:3, 3].round(1).tolist()}, 깊이 {len(depths)}장, {area} 인도')
        res, placed = judge(depths, K, T)
        if view is not None:
            view.update(depths, K, T, f'DONE  {len(depths)} frames')
        verdict = judge_depth(res, cfg['joint']['limit_mm'], max_recheck)
        for line in result_lines(res) + judge_lines(verdict):
            log.info(line)
        if res['level']['status'] == UNCERTAIN:
            log.warn('블록 면을 찾지 못함 → 블록이 절반 넘게 놓였는지, 카메라 고정과 촬영 자세가 평소와 같은지 확인 (config level.seen_*)')
        if base:
            with open(base + '.json', 'w', encoding='utf-8') as f:
                json.dump({'area': area, 'pattern': pattern, **res, 'judge': verdict, 'surface': cfg['surface'], 'joint': cfg['joint']}, f, ensure_ascii=False, indent=1)
            log.info(f'기록 {base}.npz / .json')
        try:                                               # 그림이 실패해도 홈 복귀는 한다
            png = (base or os.path.splitext(os.path.expanduser(replay))[0]) + '.png'
            if not cv2.imwrite(png, render(depths, K, T, placed, frame, block, res, cfg['surface']['edge_mm'])):
                raise OSError(f'저장 실패: {png}')
            log.info(f'그림 {png}')
        except Exception as e:  # noqa: BLE001
            log.warn(f'그림을 만들지 못함: {e}')
        if robot is not None:
            go_home(robot, r)
    except KeyboardInterrupt:
        print('Ctrl+C: 중단')
        if robot is not None:
            try:
                robot._move_stop()
            except Exception as e:  # noqa: BLE001
                print(f'정지 명령 실패: {e} → 비상정지 확인')
    except Exception as e:  # noqa: BLE001
        print(f'깊이 단차 측정 실패: {e}')
        if robot is not None:
            print('로봇은 그 자리에 있음. 이동 실패였으면 펜던트 알람 확인, 영상 실패였으면 move:=false 로 다시 재면 됨')
    finally:
        if view is not None:
            view.close()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
