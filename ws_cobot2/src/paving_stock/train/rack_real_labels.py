"""12-24 chan: jhk 실제 적재대 사진 22장(rack_real/) → OBB 학습·평가 데이터.

labels.csv 의 깊이 중심·각도·윗면 Z 를 75 x 24.5 mm 윗면 사각형으로 사진에 투영해 라벨을 만듦 (투영이 윗면에 맞는 것 확인).
사진마다 라벨은 집은 칸 하나뿐이라, 나머지 세 칸은 그대로 두면 '블록인데 배경'으로 배움 → 나머지 칸 자리를 적재판 색으로 칠함.
도로에 놓인 블록도 라벨이 없어서 적재판 둘레(RACK_AREA)만 잘라 씀.
  python3 rack_real_labels.py <rack_real 폴더> <출력 폴더> [--draw]
출력: images/*.jpg, labels/*.txt (YOLO-OBB, 클래스 0 normal), data.yaml, (--draw) check.jpg
"""
import argparse
import csv
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from paving_stock.stock_depth import RACK_CAPTURE, RACK_SLOTS, posx_to_T  # noqa: E402

K960 = (682.14, 681.62, 490.54, 275.87)      # README: 960x540 내부 값
BLOCK = (75.0, 24.5)
RACK_AREA = (190.0, 320.0, -30.0, 220.0)    # 잘라 쓸 BASE 범위 X0, X1, Y0, Y1 [mm] (적재판 + 둘레 조금)
SLOT_HALF = (30.0, 52.0)                     # 칠할 칸 반폭 [mm] (칸 간격 51 x 112 의 절반보다 조금 큼 X, 블록 길이 75 + 여유 Y)


def cam_T():
    g2c = np.load(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config", "T_gripper2camera.npy"))
    return np.linalg.inv(posx_to_T(RACK_CAPTURE) @ g2c)


def project(pts, z, Tcb, K=K960):
    out = []
    for x, y in pts:
        p = Tcb[:3, :3] @ np.array([x, y, z]) + Tcb[:3, 3]
        out.append([K[0] * p[0] / p[2] + K[2], K[1] * p[1] / p[2] + K[3]])
    return np.array(out)


def rect(x, y, ang, L, W):
    a = np.radians(ang)
    u, v = np.array([np.cos(a), np.sin(a)]) * L / 2, np.array([-np.sin(a), np.cos(a)]) * W / 2
    return [(x + s * u[0] + t * v[0], y + s * u[1] + t * v[1]) for s, t in ((1, 1), (1, -1), (-1, -1), (-1, 1))]


def build(src, out, draw=False):
    Tcb = cam_T()
    for d in ("images", "labels"):
        os.makedirs(os.path.join(out, d), exist_ok=True)
    tiles = []
    for r in csv.DictReader(open(os.path.join(src, "labels.csv"))):
        im = cv2.imread(os.path.join(src, "images", r["file"]))
        H, W = im.shape[:2]
        k = int(r["slot"])
        z = float(r["top_z"])
        box = project(rect(float(r["depth_x"]), float(r["depth_y"]), float(r["depth_angle_deg"]), *BLOCK), z, Tcb)
        # 적재판 색: 라벨 블록 둘레 바깥 고리에서 어두운 화소의 중앙값
        m = np.zeros((H, W), np.uint8)
        cv2.fillConvexPoly(m, np.round(box).astype(np.int32), 1)
        ring = cv2.dilate(m, np.ones((25, 25), np.uint8)) - cv2.dilate(m, np.ones((9, 9), np.uint8))
        px = im[ring > 0]
        px = px[px.sum(1) < np.percentile(px.sum(1), 40)]
        plate = np.median(px, 0) if len(px) else np.array([40, 40, 40])
        for j, (sx, sy) in RACK_SLOTS.items():              # 다른 칸: 적재판 높이(11)~블록 더미 높이까지 덮게 넉넉히 칠함
            if j == k:
                continue
            for zz in (11.0, 101.0):
                poly = project(rect(sx, sy, 0.0, 2 * SLOT_HALF[0], 2 * SLOT_HALF[1]), zz, Tcb)
                cv2.fillConvexPoly(im, np.round(poly).astype(np.int32), plate.tolist())
        noise = np.random.default_rng(len(tiles)).normal(0, 4, im.shape)
        im = np.clip(im + noise * (np.abs(im.astype(int) - plate).sum(2, keepdims=True) < 6), 0, 255).astype(np.uint8)
        a = RACK_AREA                                       # 적재판 둘레만 (판 높이와 더미 높이 투영을 모두 덮게)
        q = np.vstack([project([(a[0], a[2]), (a[1], a[2]), (a[1], a[3]), (a[0], a[3])], zz, Tcb) for zz in (11.0, 101.0)])
        x0, y0 = np.maximum(np.floor(q.min(0)).astype(int), 0)
        x1, y1 = np.minimum(np.ceil(q.max(0)).astype(int), [W, H])
        im, box = im[y0:y1, x0:x1].copy(), box - [x0, y0]
        H, W = im.shape[:2]
        name = os.path.splitext(r["file"])[0]
        cv2.imwrite(os.path.join(out, "images", name + ".jpg"), im, [cv2.IMWRITE_JPEG_QUALITY, 95])
        n = box / np.array([W, H])
        open(os.path.join(out, "labels", name + ".txt"), "w").write("0 " + " ".join(f"{v:.6f}" for v in n.ravel()) + "\n")
        if draw:
            d = im.copy()
            cv2.polylines(d, [np.round(box).astype(np.int32)], True, (0, 255, 0), 1, cv2.LINE_AA)
            tiles.append(cv2.resize(d, (int(W * 300 / H), 300)))
    open(os.path.join(out, "data.yaml"), "w").write(
        f"path: {os.path.abspath(out)}\ntrain: images\nval: images\nnames:\n  0: normal\n  1: defect\n")
    if draw and tiles:
        w = max(t.shape[1] for t in tiles)
        tiles = [cv2.copyMakeBorder(t, 0, 0, 0, w - t.shape[1], cv2.BORDER_CONSTANT) for t in tiles]
        while len(tiles) % 8:
            tiles.append(np.zeros_like(tiles[0]))
        cv2.imwrite(os.path.join(out, "check.jpg"), np.vstack([np.hstack(tiles[i:i + 8]) for i in range(0, len(tiles), 8)]))
    return len(tiles) if draw else None


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("src")
    ap.add_argument("out")
    ap.add_argument("--draw", action="store_true")
    a = ap.parse_args()
    print(build(a.src, a.out, a.draw))
