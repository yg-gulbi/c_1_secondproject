"""F5-8: 무작위 쓸기 100개의 전체 길(받침 위 -> 옆으로 -> 내리기 -> 쓸기 -> 올리기 -> 받침 위)을 20 mm 마다 나눠 가상 로봇에게 관절 각도를 물어본다. 로봇은 움직이지 않는다."""
import os, sys, time
assert os.environ['ROS_DOMAIN_ID'] == '99' and 'lo' in open(os.environ['CYCLONEDDS_URI'][7:]).read(), '이 PC 안에서만 실행'
P = '/home/yg-gulbi/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten'; sys.path[:0] = [P, P + '/test']
import numpy as np, rclpy
from dsr_msgs2 import srv as S
from scipy.spatial.transform import Rotation, Slerp
from paving_flatten import gripper, planner, sand_sim as sim, site, stroke_node as sn
from paving_flatten.height_map import posx_to_matrix
from world import AREA, VIEW
print(time.strftime('%F %T'), flush=True)
rclpy.init(); n = rclpy.create_node('reach'); R = '/dsr01/dsr_controller2/'; C = {}
def ask(kind, path, /, **kw):
    c = C.get(path) or C.setdefault(path, n.create_client(kind, R + path)); assert c.wait_for_service(timeout_sec=5), path
    f = c.call_async(kind.Request(**kw)); rclpy.spin_until_future_complete(n, f, timeout_sec=60); return f.result()
VJ = np.array([-21.386, 37.004, 26.924, 0.307, 116.135, -21.147])
space = ask(S.GetSolutionSpace, 'aux_control/get_solution_space', pos=VJ.tolist()).sol_space
def between(a, b, d=20.0):
    A, B = posx_to_matrix(a), posx_to_matrix(b); k = max(2, int(np.ceil(max(np.linalg.norm(A[:3, 3] - B[:3, 3]) / d, np.degrees(Rotation.from_matrix(A[:3, :3].T @ B[:3, :3]).magnitude()) / 5))) + 1)
    t = np.linspace(0, 1, k); r = Slerp([0, 1], Rotation.from_matrix([A[:3, :3], B[:3, :3]]))(t)
    import warnings
    with warnings.catch_warnings():
        warnings.simplefilter('ignore'); e = r.as_euler('ZYZ', degrees=True)
    return [[*(A[:3, 3] + s * (B[:3, 3] - A[:3, 3])), *x] for s, x in zip(t, e)]
def path(act, area):
    a, b = gripper.from_stroke(act, area); up = lambda q: [*q[:2], sn.TRAVEL, *q[3:]]
    w = [VIEW, [*sn.PICK[:2], sn.TRAVEL, *sn.PICK[3:]], sn.PICK, [*sn.PICK[:2], sn.TRAVEL, *sn.PICK[3:]], up(a), a, b, up(b), [*sn.PICK[:2], sn.TRAVEL, *sn.PICK[3:]], VIEW]
    return [p for q, r in zip(w[:-1], w[1:]) for p in between(q, r)]
for name, area in [x for x in (('아래쪽(20:47 측정 위치)', AREA), ('위쪽(1차 배치값)', site.load(P + '/config/site.json', 'upper'))) if x[0].startswith(sys.argv[1])]:
    rng = np.random.default_rng(8); p = sim.Params(clear=sn.CLEAR); a = planner.candidates(rng, 22.5, n=1200); a = sim.limit(a, p=p)[sim.fits(a, p=p)]; a = a[np.hypot(a[:, 2] - a[:, 0], a[:, 3] - a[:, 1]) > 20][:100]
    fail, j6, jump, j5, lim, count = 0, [], 0.0, [], [], 0
    for act in a:
        last = VJ.copy()
        for q in path(act, area):
            r = ask(S.Ikin, 'motion/ikin', pos=[float(v) for v in q], sol_space=space, ref=0); count += 1
            j = np.array(r.conv_posj)
            if not r.success or not np.isfinite(j).all(): fail += 1; continue
            j = last + (j - last + 180) % 360 - 180; d = abs(j - last).max(); jump = max(jump, d); d > 20 and print('   큰 변화', round(d, 1), '쓸기', act.round(1).tolist(), '자세', np.round(q, 1).tolist(), flush=True); last = j; j6.append(j[5]); j5.append(j[4]); lim.append(j)
    lim = np.array(lim)
    print(f'{name}: 쓸기 {len(a)}개, 자세 {count}개, 실패 {fail}개, 이웃 자세 사이 최대 변화 {jump:.1f}도, 풀이 번호 {space}', flush=True)
    print('   축별 최소', lim.min(0).round(1).tolist(), '최대', lim.max(0).round(1).tolist(), flush=True)
rclpy.shutdown()
