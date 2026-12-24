"""12-24 chan: OBB 모델을 jhk 실제 적재대 사진 22장(rack_real/)에 돌려 칸별 '크기 검사 통과율'과 깊이 결과와의 차이를 봄.
jhk 비교 문서(paving_stock_obb_compare.md)와 같은 계산: stock_depth.obb_pose + _size_ok, 윗면 Z·깊이 중심은 labels.csv.
  python3 rack_real_eval.py <rack_real 폴더> <가중치.pt> [<가중치2.pt> ...]
"""
import csv
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from paving_stock.stock_depth import RACK_CAPTURE, _size_ok, obb_pose, posx_to_T  # noqa: E402

K960 = (682.14, 681.62, 490.54, 275.87)


def run(src, weights):
    from ultralytics import YOLO
    g2c = np.load(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config", "T_gripper2camera.npy"))
    T = posx_to_T(RACK_CAPTURE) @ g2c
    m = YOLO(weights)
    rows = list(csv.DictReader(open(os.path.join(src, "labels.csv"))))
    per, used = {}, []
    for r in rows:
        im = cv2.imread(os.path.join(src, "images", r["file"]))
        res = m.predict(im, conf=0.25, verbose=False)[0]
        boxes = [(p.reshape(4, 2), int(c), float(s)) for p, c, s in
                 zip(res.obb.xyxyxyxy.cpu().numpy(), res.obb.cls.cpu().numpy(), res.obb.conf.cpu().numpy())]
        xy = (float(r["depth_x"]), float(r["depth_y"]))
        o = obb_pose(boxes, K960, T, float(r["top_z"]), xy)
        k = int(r["slot"])
        p = per.setdefault(k, [0, 0, 0])
        p[0] += 1
        if o is None:
            p[2] += 1
            continue
        if _size_ok(o):
            p[1] += 1
            da = (o["angle"] - float(r["depth_angle_deg"]) + 90) % 180 - 90
            used.append((o["x"] - xy[0], o["y"] - xy[1], da))
        else:
            print(f"  {r['file']} 칸{k} {r['direction']} 버림 {o['length']:.1f} x {o['width']:.1f}")
    ok = sum(v[1] for v in per.values())
    print(f"{os.path.basename(weights)}: 통과 {ok}/{len(rows)}  " +
          "  ".join(f"칸{k} {v[1]}/{v[0]}" + (f"(박스없음 {v[2]})" if v[2] else "") for k, v in sorted(per.items())))
    if used:
        d = np.array(used)
        print(f"  통과한 것 (박스-깊이) 평균 X {d[:, 0].mean():+.2f} Y {d[:, 1].mean():+.2f} 각 {d[:, 2].mean():+.2f}°, "
              f"절대 최대 X {abs(d[:, 0]).max():.2f} Y {abs(d[:, 1]).max():.2f} 각 {abs(d[:, 2]).max():.2f}°")
    return ok


if __name__ == "__main__":
    for w in sys.argv[2:]:
        run(sys.argv[1], w)
