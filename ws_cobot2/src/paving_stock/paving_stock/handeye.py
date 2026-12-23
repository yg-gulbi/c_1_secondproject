"""카메라 보정값(hand-eye) 다시 맞추기 (rack-vision.md 1, 12-23 chan, 사용자 "카메라 보정값은 실시간으로").

작업 시작 때 (또는 카메라를 건드린 뒤) 맵이 보이는 자세 5장쯤 → 같은 점이 모든 사진에서 같은 BASE 좌표가 되게
X, Y 이동 + 회전 3개를 맞춤 (높이 이동은 이 방법으로 정하기 어려워 원래 값 유지 → 높이는 적재판 실측으로 매번 확인).
  - 그리퍼를 90° 가까이 돌린 사진, 위치를 옮긴 사진이 꼭 필요. 찍는 동안 맵을 움직이지 않음.
  - 사진 쌍 어긋남이 최대 MAX_GAP_MM 넘으면 저장 안 함 (다시 찍기).
  - 저장: ~/c1_logs/handeye/T_gripper2camera_live.npy (+ _report.json). stock_depth.load_handeye 가 이걸 먼저 씀.
매 측정 때는 stock_depth.measure_rack 이 적재판 높이를 실측해서 기준(11.0)과 4 mm 넘게 다르면 '보정 다시' 경고.

명령줄 (찍는 건 다른 노드/사람, 여기는 계산):
  python3 -m paving_stock.handeye <사진 폴더>   # *_color.jpg + *_depth.png(16bit mm) + *_meta.json {"K", "tcp"}
"""
import glob
import json
import os
import time

import numpy as np

from paving_stock.stock_depth import LIVE_HANDEYE, load_handeye, posx_to_T

MAX_GAP_MM = 2.0
AREA = (340, 700, 0, 45)        # 움직이지 않는 맵만 쓰는 BASE 범위 (x0, x1, z0, z1)


def match_points(a, b, T_g2c, area=AREA):
    """두 사진에서 같은 점을 찾아 카메라 좌표로. 사진 = {"gray", "depth", "K"(fx, fy, cx, cy), "posx"}."""
    import cv2
    sift = cv2.SIFT_create(6000, contrastThreshold=0.02)
    (ka, da), (kb, db) = (sift.detectAndCompute(s["gray"], None) for s in (a, b))
    if da is None or db is None:
        return None
    good = [m for m, n in cv2.BFMatcher().knnMatch(da, db, k=2) if m.distance < 0.7 * n.distance]
    if len(good) < 15:
        return None

    def cam(s, pts):
        fx, fy, cx, cy = s["K"]
        out = []
        for u, v in pts:
            w = s["depth"][max(0, int(v) - 3):int(v) + 4, max(0, int(u) - 3):int(u) + 4]
            z = float(np.median(w[w > 0])) if (w > 0).any() else 0.0
            out.append([(u - cx) * z / fx, (v - cy) * z / fy, z])
        return np.array(out)

    ca = cam(a, [ka[m.queryIdx].pt for m in good])
    cb = cam(b, [kb[m.trainIdx].pt for m in good])
    wa, wb = ((posx_to_T(s["posx"]) @ T_g2c @ np.c_[c, np.ones(len(c))].T)[:3].T for s, c in ((a, ca), (b, cb)))
    x0, x1, z0, z1 = area
    ok = ((ca[:, 2] > 0) & (cb[:, 2] > 0) & (np.linalg.norm(wa - wb, axis=1) < 30)
          & (wa[:, 0] > x0) & (wa[:, 0] < x1) & (wa[:, 2] > z0) & (wa[:, 2] < z1))
    if ok.sum() < 10:
        return None
    diff = (wa - wb)[ok]
    keep = np.nonzero(ok)[0][np.linalg.norm(diff - np.median(diff, 0), axis=1) < 4]   # 잘못 짝지은 점 제거
    return (ca[keep], cb[keep]) if len(keep) >= 10 else None


def refine_hand_eye(shots, T_g2c, area=AREA):
    """반환 (새 보정값, 사진 쌍마다 남은 어긋남 [mm])."""
    from scipy.optimize import least_squares
    from scipy.spatial.transform import Rotation
    pairs = []
    for i in range(len(shots)):
        for j in range(i + 1, len(shots)):
            m = match_points(shots[i], shots[j], T_g2c, area)
            if m:
                pairs.append((posx_to_T(shots[i]["posx"]), posx_to_T(shots[j]["posx"]), *m))
    if not pairs:
        raise RuntimeError("짝지은 점이 부족함 (맵이 보이는지, 자세가 너무 다르지 않은지)")

    def corrected(q):                       # q = X, Y 이동 [mm], 회전 3개 [0.01 rad]
        E = np.eye(4)
        E[:3, :3] = Rotation.from_rotvec(np.array(q[2:]) * 0.01).as_matrix()
        E[:2, 3] = q[:2]
        return T_g2c @ E

    def gaps(q):
        X = corrected(q)
        return [((A @ X @ np.c_[ca, np.ones(len(ca))].T) - (B @ X @ np.c_[cb, np.ones(len(cb))].T))[:3].T
                for A, B, ca, cb in pairs]

    fit = least_squares(lambda q: np.concatenate([(g * np.sqrt(100 / len(g))).ravel() / 2 for g in gaps(q)]),
                        np.zeros(5), loss="soft_l1")
    return corrected(fit.x), [float(np.linalg.norm(np.median(g, 0))) for g in gaps(fit.x)]


def refine_and_save(shots, T_g2c=None, path=LIVE_HANDEYE):
    """맞추고, 쌍 어긋남이 모두 MAX_GAP_MM 이하면 저장. 반환 (저장했는지, 보고 dict)."""
    T0 = load_handeye() if T_g2c is None else T_g2c
    T1, g = refine_hand_eye(shots, T0)
    rep = {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "shots": len(shots), "pair_gap_mm": [round(v, 2) for v in g],
           "max_gap_mm": round(max(g), 2), "moved_mm": round(float(np.linalg.norm(T1[:3, 3] - T0[:3, 3])), 2),
           "T": T1.round(6).tolist()}
    ok = max(g) <= MAX_GAP_MM
    rep["saved"] = ok
    os.makedirs(os.path.dirname(path), exist_ok=True)
    if ok:
        np.save(path, T1)
    with open(path.replace(".npy", "_report.json"), "w") as f:
        json.dump(rep, f, ensure_ascii=False, indent=1)
    return ok, rep


def load_shots(folder):
    import cv2
    shots = []
    for meta in sorted(glob.glob(os.path.join(folder, "*_meta.json"))):
        base = meta[:-len("_meta.json")]
        m = json.load(open(meta))
        c = cv2.imread(base + "_color.jpg")
        d = cv2.imread(base + "_depth.png", cv2.IMREAD_UNCHANGED)
        if c is None or d is None or "K" not in m or "tcp" not in m:
            continue
        shots.append({"gray": cv2.cvtColor(c, cv2.COLOR_BGR2GRAY), "depth": d.astype(np.float64),
                      "K": m["K"], "posx": m["tcp"]})
    return shots


def main():
    import sys
    if len(sys.argv) < 2:
        print(__doc__)
        return
    shots = load_shots(sys.argv[1])
    print(f"사진 {len(shots)}장")
    ok, rep = refine_and_save(shots)
    print(f"쌍 어긋남 {rep['pair_gap_mm']} mm, 최대 {rep['max_gap_mm']} mm, 이동 {rep['moved_mm']} mm → "
          + (f"저장 {LIVE_HANDEYE}" if ok else f"저장 안 함 ({MAX_GAP_MM} mm 넘음, 다시 찍기)"))


if __name__ == "__main__":
    main()
