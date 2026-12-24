"""오전 실제 사진(스크래퍼를 잡기 전 전체 촬영)에서, 저장된 bed_lower.json 자리로 시작해도 인도를 찾는지 본다. 벽마다 보이는 돌기 수도 센다."""
import sys, json, time, numpy as np, cv2
B = "/home/yg-gulbi/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten"; sys.path[:0] = [B]
from paving_flatten import walkway, site, height_map as h
from paving_flatten.gripper import from_flange
print(time.strftime("%F %T"), "시작")
R = "/home/yg-gulbi/cobot2_ws/log/real_stroke_20261224_104501/"; K = np.array([[909.516, 0, 654.053], [0, 908.819, 367.821], [0, 0, 1]]); H = np.load(R + "config/T_gripper2camera.npy")
P = json.load(open("/home/yg-gulbi/cobot2_ws/log/critical_20261224/match.json"))["pose"]; print("자세가 기록된 사진", list(P))
area = site.load(B + "/config/site.json", "lower"); old = site.register(area, json.load(open(B + "/config/bed_lower.json"))); new = site.register(area, json.load(open(R + "config/bed_final2.json")))
for name in P:
    im = cv2.imread(R + f"process/photos/layout_{name}.png")
    if im is None: print(name, "사진 없음"); continue
    T = h.posx_to_matrix(from_flange(P[name])) @ H
    for label, a in (("12-23 자리", old), ("오늘 자리", new)):
        try:
            f, w = walkway.find(im, K, T, a); g = walkway.studs(f); print(f"{name:6s} {label}: 가운데 {np.round(f.center, 2).tolist()} 각도 {f.yaw:.2f} 돌기 {w['studs']}/{w['seen']} 어긋남 {w['miss']:.2f} mm 옮겨진 양 {w['moved']:.1f} mm")
        except ValueError as e: print(f"{name:6s} {label}: 거절 {e}")
print(time.strftime("%F %T"), "끝")
