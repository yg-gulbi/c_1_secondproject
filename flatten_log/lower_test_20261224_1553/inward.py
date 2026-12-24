"""카메라가 날 옆의 벽 반대쪽(인도 안쪽)을 볼 때 간격이 왜 틀리는지 본다. 인도 위치 오차와 날끝 오차를 나눠 적고 그림을 남긴다."""
import sys, time, numpy as np, cv2
B = "/home/yg-gulbi/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten"; sys.path[:0] = [B, B + "/test"]
from scipy.spatial.transform import Rotation
import scene
from paving_flatten import blade, gripper, walkway
from paving_flatten.height_map import posx_to_matrix
from paving_flatten.site import Area
np.set_printoptions(precision=2, suppress=True); print(time.strftime("%F %T"), "시작")
D = Area(304.79, 80.21, (508.4, -118.6), 0.23); A, B_ = walkway.inside(D); U, V = D.length / 2, D.width / 2
for name, (u, v, yaw), flip in (("+Y벽 안쪽을 봄", (U, V + B_ - 4.4, 90.), 180), ("-Y벽 안쪽을 봄", (U, V - B_ + 4.4, 90.), 0), ("+Y벽 벽쪽을 봄", (U, V + B_ - 4.4, 90.), 0), ("-Y벽 벽쪽을 봄", (U, V - B_ + 4.4, 90.), 180)):
    for seed in range(12):
        r = np.random.default_rng(100 + seed); t = r.uniform(0, 2 * np.pi)
        real = Area(D.length, D.width, (D.center[0] + .7 * np.cos(t), D.center[1] + .7 * np.sin(t)), D.yaw + r.uniform(-.1, .1))
        E = np.eye(4); E[:3, :3] = Rotation.from_rotvec(np.radians(r.uniform(-.3, .3, 3))).as_matrix(); E[:3, 3] = [*r.uniform(-1.5, 1.5, 2), gripper.CAMERA_HIGH + r.uniform(-.5, .5)]
        tip = np.array([r.uniform(-1.5, 1.5), r.uniform(-5, 0), gripper.BLADE + r.uniform(-1, 3), r.uniform(-4, 4), r.uniform(-.5, .5), r.uniform(-1, 1)])
        pose = posx_to_matrix(gripper.from_stroke((u + 1.4, v + 1.4, u + 1.4, v + 1.4, yaw + .5, 45., 45., 0.), D, side=blade.START[:2])[0])
        if flip: pose[:3, :3] = Rotation.from_euler("z", 180, degrees=True).as_matrix() @ pose[:3, :3]; pose[:2, 3] = D.to_base((u + 1.4, v + 1.4)) - (pose[:3, :3] @ np.array(blade.START[:3]))[:2]
        im = scene.draw(real, pose, scene.HANDEYE @ E, tip, high=gripper.CAMERA_HIGH, seed=seed)
        try: a, w = walkway.find(im, scene.K, pose @ scene.HANDEYE, D); p, b = blade.find(im, scene.K, scene.HANDEYE)
        except ValueError as e: print(name, seed, "거절", str(e)[:80]); continue
        e = blade.gaps(p, pose, a) - blade.gaps(tip, pose, real)
        # 카메라 장착 오차가 만드는 공통 이동을 빼고 나눠 본다: 실제 카메라로 본 자리와 계산에 쓴 자리의 차이
        print(name, seed, "간격 오차", e, "| 실제 날끝", tip, "찾은 날끝", p, "윤곽 %.2f px" % b["miss_px"], "점", b["points"], "| 인도 이동", np.subtract(a.center, real.center), "각도", round(a.yaw - real.yaw, 2), "돌기", w["studs"], w["seen"], flush=True)
        if seed < 2 or np.abs(e).max() > 0.8: cv2.imwrite(f"in_{name[:3].strip('벽')}_{flip}_{seed}.png", blade.show(im, scene.K, scene.HANDEYE, pose, a, p, b))
print(time.strftime("%F %T"), "끝")
