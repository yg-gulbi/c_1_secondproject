"""저장된 실제 사진에 grasp.py 를 적용한다. 로봇과 연결하지 않는다."""
import glob, json, os, time, collections
import cv2, numpy as np
from paving_flatten import grasp, gripper; from paving_flatten.height_map import posx_to_matrix
H = os.path.expanduser("~"); O = os.path.dirname(os.path.abspath(__file__)); X = np.load(H + "/c1_logs/T_gripper2camera.npy"); PICK = [573.4, -222.3, 55.92, 170.6, 179.02, 82.32]
cam = lambda flange: posx_to_matrix(gripper.from_flange(flange)) @ X
K = np.array([[909.516, 0, 654.053], [0, 908.819, 367.821], [0, 0, 1]]); TOP = grasp.expected(PICK)[2] + gripper.CAMERA_HIGH; print(time.strftime("%F %T"), "TOP", round(TOP, 2), "시작 예상 윗면", grasp.expected(PICK).round(2), "SEEN", grasp.SEEN)
for r in ("live_height_20261223_204150", "live_height_20261223_204703"):
    D = H + "/cobot2_ws/log/" + r; L = json.load(open(D + "/live.json")); d = np.load(D + "/depth.npz")["depth"]; im = cv2.imread(D + "/color.jpg"); T = cam(L["flange"][:6]); t = time.time()
    for last in (True,):
        p, i = grasp.find([im], d, K, T, PICK, last=last); at = i.pop("at"); print(r, f"{time.time() - t:.1f}초", np.round(p, 2).tolist(), {k: np.round(v, 2).tolist() for k, v in i.items()})
    cv2.imwrite(f"{O}/real_{r[-6:]}.png", grasp.show(im, K, T, PICK, i["face_at"], i["top"], at))
def many(name, ims, T, top, c):
    t, R, bad, wide = time.time(), [], collections.Counter(), [(c[0] + a, c[1] + b, g) for a in (-4, 0, 4) for b in (-4, 0, 4) for g in (-6, 0, 6)]
    for im in ims:
        try: q, i = grasp.fine(im, [np.add(R[0][:3], (0, 0, g)) for g in (-3, 0, 3)] if R else wide, top, PICK, K, T); R.append([*q, i["miss_px"]]); last = im, q, i
        except ValueError as e: bad[str(e)] += 1
    R = np.array(R); print(name, f"{len(R)}/{len(ims)}장 찾음, 장당 {(time.time() - t) / len(ims):.2f}초, 실패", dict(bad), "가운데값", np.median(R, 0).round(2).tolist(), "표준편차", R.std(0).round(2).tolist(), "최대 벗어남", np.abs(R - np.median(R, 0)).max(0).round(2).tolist()); cv2.imwrite(f"{O}/real_{name}.png", grasp.show(last[0], K, T, PICK, last[1], top, last[2]["at"])); return np.median(R, 0)
runs = sorted(glob.glob(H + "/c1_logs/lower_test/*/bed/color_*.png")); far = [cv2.imread(f) for f in runs]; near = [cv2.imread(H + "/cobot2_ws/log/real_stroke_20261224_104501/process/photos/layout_above.png")]
Tf = posx_to_matrix([538.997, -206.02, 274.695, 148.35, 179.936, 148.86]) @ X; Tn = cam([577.1281, -227.4664, 409.8131, 170.371, 179.0026, 82.0931])
many("far", far, Tf, TOP, (574.9, -222.5))
for dx, dy in ((0, 0), (2, 3), (-3, 2), (3, -3), (-2, -3)):
    q = many("near", near, Tn, TOP, (573.1 + dx, -222.2 + dy))
W = posx_to_matrix(PICK)[:3, :3]; print("SEEN 값 (공구 x, y, 도)", (W[:2, :2].T @ (q[:2] - grasp.expected(PICK)[:2])).round(2), round(q[2], 2)); print(time.strftime("%F %T"), "끝")
