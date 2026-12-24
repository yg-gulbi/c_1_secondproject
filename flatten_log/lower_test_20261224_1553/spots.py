"""여섯 자리에서 가상 영상으로 벽과 날을 찾고 간격 오차를 본다. 저장된 자리, 카메라 장착값, 쥔 날끝을 모두 틀리게 한다 (test_gap.case 와 같은 범위). 날을 180도 돌린 자세도 본다."""
import sys, time, numpy as np
B = "/home/yg-gulbi/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten"; sys.path[:0] = [B, B + "/test"]
from scipy.spatial.transform import Rotation
import scene
from paving_flatten import blade, gripper, walkway
from paving_flatten.height_map import posx_to_matrix
from paving_flatten.site import Area
print(time.strftime("%F %T"), "시작")
D = Area(304.79, 80.21, (508.4, -118.6), 0.23); A, B_ = walkway.inside(D); U, V = D.length / 2, D.width / 2
SPOTS = {"1 -Y벽 5": (U, V - B_ + 5 + 3.4, 90.), "2 -Y벽 1": (U, V - B_ + 1 + 3.4, 90.), "3 +Y벽 1": (U, V + B_ - 1 - 3.4, 90.), "4 가운데": (U, V, 0.), "5 로봇쪽": (U - A + 1 + 3.4, V, 0.), "6 먼쪽": (U + A - 1 - 3.4, V, 0.)}
for flip in (0, 180):
    for name, (u, v, yaw) in SPOTS.items():
        worst, bad = [], []
        for seed in range(6):
            r = np.random.default_rng(100 + seed); t = r.uniform(0, 2 * np.pi)
            real = Area(D.length, D.width, (D.center[0] + .7 * np.cos(t), D.center[1] + .7 * np.sin(t)), D.yaw + r.uniform(-.1, .1))      # 첫 사진으로 찾은 자리의 오차
            E = np.eye(4); E[:3, :3] = Rotation.from_rotvec(np.radians(r.uniform(-.3, .3, 3))).as_matrix(); E[:3, 3] = [*r.uniform(-1.5, 1.5, 2), gripper.CAMERA_HIGH + r.uniform(-.5, .5)]
            tip = np.array([r.uniform(-1.5, 1.5), r.uniform(-5, 0), gripper.BLADE + r.uniform(-1, 3), r.uniform(-4, 4), r.uniform(-.5, .5), r.uniform(-1, 1)])
            pose = posx_to_matrix(gripper.from_stroke((u + 1.4, v + 1.4, u + 1.4, v + 1.4, yaw + .5, 45., 45., 0.), D, side=blade.START[:2])[0])
            if flip: pose[:3, :3] = Rotation.from_euler("z", 180, degrees=True).as_matrix() @ pose[:3, :3]; pose[:2, 3] = D.to_base((u + 1.4, v + 1.4)) - (pose[:3, :3] @ np.array(blade.START[:3]))[:2]
            im = scene.draw(real, pose, scene.HANDEYE @ E, tip, high=gripper.CAMERA_HIGH, seed=seed)
            try:
                a, w = walkway.find(im, scene.K, pose @ scene.HANDEYE, D); p, b = blade.find(im, scene.K, scene.HANDEYE)
                worst.append(np.abs(blade.gaps(p, pose, a) - blade.gaps(tip, pose, real)).max()); n = (w["studs"], w["seen"])
            except ValueError as e: bad.append(str(e)[:70])
        print(f"뒤집기 {flip:3d} {name:8s} 간격 오차 최대 {max(worst, default=np.nan):.2f} mm, 성공 {len(worst)}/6, 돌기 {n if worst else '-'} {bad[:2]}", flush=True)
print(time.strftime("%F %T"), "끝")
