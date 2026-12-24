"""PPO 실기에서 스크래퍼를 쥐고 찍은 사진마다, 스크래퍼에 가린 곳을 빼고 (PPO 방식) / 빼지 않고 (전의 lower_test 방식) 벽을 찾아 비교한다. 로봇에는 연결하지 않는다."""
import glob, json, os, sys
from concurrent.futures import ProcessPoolExecutor
code, logs = sys.argv[1:3]
sys.path[:0] = [code] + [p for p in os.environ.get("PYTHONPATH", "").split(":") if p]
import cv2
import numpy as np
from paving_flatten import blade, site, walkway
from paving_flatten.height_map import posx_to_matrix
cv2.setNumThreads(1)
H = np.load(f"{logs}/T_gripper2camera.npy")
area = site.register(site.load(f"{code}/config/site.json", "lower"), json.load(open(f"{logs}/real_ppo/bed_final4.json")))
Ks = [json.load(open(f))["K"] for f in glob.glob(f"{logs}/measure_gap/*/gap.json")]
K = np.array(Ks[0])
assert all(np.allclose(k, K) for k in Ks)

def one(folder):
    tcp = json.loads(open(folder + "/run.log").read().splitlines()[0].split("그리퍼 자세=")[1].split("]")[0] + "]")
    pose, image = posx_to_matrix(tcp), cv2.imread(folder + "/color_0.png")
    tip = np.array(blade.START[:3])
    u, v = area.to_local(np.array([pose[:3, :3] @ tip + pose[:3, 3]]))[0, :2]
    look = area.to_local(np.array([(pose @ H)[:3, 3]]))[0, :2] - (u, v)                    # 날끝에서 카메라 쪽
    row = [os.path.basename(folder), round(u), round(v), "로봇 쪽" if look[0] < -20 else "먼 쪽" if look[0] > 20 else "폭 방향"]
    row.append(round(u if look[0] < -20 else area.length - u if look[0] > 20 else 999))   # 카메라가 보는 끝 벽까지
    for hide in (blade.cover(K, H), None):
        try:
            f, i = walkway.find(image, K, pose @ H, area, hide=hide)
            row.append([round(float(x), 2) for x in (*f.center, f.yaw)] + [i["studs"], i["seen"]])
        except ValueError as e:
            row.append(str(e))
    return row

with ProcessPoolExecutor(6) as ex:
    rows = [r for r in ex.map(one, [f for f in sorted(glob.glob(f"{logs}/measure_gap/*")) if os.path.exists(f + "/color_0.png")])]
print("찍은 때 | 날끝 u, v | 카메라가 보는 쪽 | 그 끝 벽까지 mm | 가린 곳을 뺌: 가운데 x, y, 각도, 맞은 돌기, 보일 돌기 | 빼지 않음")
for r in sorted(rows, key=lambda r: r[4]):
    print(" | ".join(str(x) for x in (r[0][9:15], r[1:3], *r[3:])))
both = [r for r in rows if not isinstance(r[5], str) and not isinstance(r[6], str)]
print(f"사진 {len(rows)}장. PPO 방식 성공 {sum(not isinstance(r[5], str) for r in rows)}, 빼지 않음 성공 {sum(not isinstance(r[6], str) for r in rows)}. 둘 다 성공 {len(both)}장의 차이 최대 {max(np.abs(np.subtract(r[5][:2], r[6][:2])).max() for r in both):.2f} mm")
near = [r for r in rows if r[4] < 50]
print(f"끝 벽이 50 mm 안: {len(near)}장. PPO 방식 성공 {sum(not isinstance(r[5], str) for r in near)}, 빼지 않음 성공 {sum(not isinstance(r[6], str) for r in near)}")
