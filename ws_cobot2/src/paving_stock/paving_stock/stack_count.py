"""맵 없이 깊이 사진 한 장에서 블록 기둥을 찾아 개수 세기 (2026-12-23 chan).

찍는 쪽(로봇 이동·촬영)은 다른 팀원 코드. 여기는 받은 사진으로 계산만 함:
  입력  깊이(컬러에 정렬, uint16 mm), K = (fx, fy, cx, cy), (있으면) 카메라 자세 T_base_cam 4x4 [mm]
  출력  기둥마다 {count, layers, pixel, size_mm, top_cam, top_base, base_h, ok, why}

알고리즘 (규칙 기반, 640x480 기준 수십 ms)
  1) 바닥 평면: 깊이 점들을 RANSAC → 가장 넓은 평면 = 바닥(작업대). 화면의 각 픽셀 높이 = 그 평면에서 카메라 쪽 거리
  2) 솟은 곳: 높이 > 블록 0.4 층 → 작은 구멍 메우기·잡티 지우기 → 덩어리(연결 요소)
  3) 덩어리 거르기: 실제 크기(깊이로 mm 환산)가 min_size~max_size 안인 것만 기둥
  4) 기둥 윗면: 덩어리 안 높은 쪽 점들로 RANSAC 평면 → 윗면 높이·기울기
     넓게 솟은 덩어리(받침판)는 그 윗면을 새 바닥으로 삼아 안에서 다시 찾음 (최대 3 단)
  5) 기둥 바닥(base): 그 기둥이 올라선 면 (작업대 또는 받침판) → 받침판 높이를 몰라도 됨
     base:="floor" 면 작업대(0) + plate_h 로 고정
  6) 개수 = round((윗면 − 바닥) / 블록 두께). 애매하면 ok=False + 이유 (층이 정수에서 0.3 넘게, 기울기 6° 넘게, 평면 맞는 점 60% 미만)
  7) T_base_cam 이 있으면 윗면 가운데를 로봇 BASE 좌표로 (집기 위치)

명령줄 시험:
  python3 -m paving_stock.stack_count depth.png --K 615 615 320 240 [--meta meta.json] [--color c.jpg] [--out vis.png]
  meta.json 에 "K", "T_base_cam" 가 있으면 그걸 씀 (block_capture meta 형식)
"""
import json
import math

import numpy as np

from paving_stock.stock_depth import fit_plane_ransac, median_depth

BLOCK_H = 15.0
MAX_FRAC = 0.3
MAX_TILT_DEG = 6.0
MIN_INLIER = 0.6


def backproject(depth, K, step=1):
    fx, fy, cx, cy = K
    h, w = depth.shape
    vs, us = np.mgrid[0:h:step, 0:w:step]
    z = depth[::step, ::step].astype(np.float64)
    m = z > 0
    return np.stack([(us[m] - cx) * z[m] / fx, (vs[m] - cy) * z[m] / fy, z[m]], 1)


def height_map(depth, K, n, d):
    """평면 n·p + d = 0 (n 은 카메라 쪽이 + 가 되게) 에서 각 픽셀의 높이 [mm]. 깊이 없으면 nan."""
    fx, fy, cx, cy = K
    h, w = depth.shape
    vs, us = np.mgrid[0:h, 0:w]
    z = depth.astype(np.float64)
    P = np.stack([(us - cx) * z / fx, (vs - cy) * z / fy, z], -1)
    hm = P @ n + d
    hm[z <= 0] = np.nan
    return hm


def count_stacks(depth, K, T_base_cam=None, block_h=BLOCK_H, max_stack=None, base="plane", plate_h=0.0,
                 min_size=35.0, max_size=250.0, rng=None):
    """depth: HxW uint16 [mm] 또는 N 장 리스트(중앙값). 반환 (기둥 목록, 정보 dict)."""
    import cv2
    rng = rng or np.random.default_rng(0)
    if isinstance(depth, (list, tuple)):
        depth = median_depth(depth)
    depth = np.asarray(depth, dtype=np.float64)
    fx, fy, cx, cy = K

    # 1) 바닥 평면 (점 수천 개로 충분)
    P = backproject(depth, K, step=4)
    if len(P) < 200:
        return [], {"why": "깊이 점이 너무 적음"}
    if len(P) > 6000:
        P = P[rng.choice(len(P), 6000, replace=False)]
    n, d, inl = fit_plane_ransac(P, iters=200, tol=3.0, rng=rng)
    if n is None:
        return [], {"why": "바닥 평면을 못 찾음"}
    if n @ np.array([0, 0, -1.0]) < 0:                    # 높이 + 가 카메라 쪽이 되게
        n, d = -n, -d
    hm = height_map(depth, K, n, d)
    floor_tilt = math.degrees(math.acos(min(1.0, abs(n[2]))))

    # 2) 솟은 곳 → 덩어리. 받침판처럼 넓게 솟은 덩어리는 그 면을 새 바닥으로 삼아 안에서 다시 찾음 (최대 3 단)
    def cam_points(sel):
        vs, us = np.nonzero(sel)
        z = depth[vs, us]
        ok = z > 0
        vs, us, z = vs[ok], us[ok], z[ok]
        return np.stack([(us - cx) * z / fx, (vs - cy) * z / fy, z], 1)

    def blobs(region, pn, pd):
        h = height_map(depth, K, pn, pd)
        m = (np.nan_to_num(h, nan=0.0) > 0.4 * block_h) & region
        m = cv2.morphologyEx(m.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        nl, lb, st, ce = cv2.connectedComponentsWithStats(m, connectivity=8)
        return [(lb == k, st[k], ce[k]) for k in range(1, nl)]

    found = []                                            # (덩어리, bbox, 가운데, 바닥 평면 n, d)

    def search(region, pn, pd, level):
        for comp, st, ce in blobs(region, pn, pd):
            z = depth[comp]
            z = z[z > 0]
            if len(z) < 30:
                continue
            mm = float(np.median(z)) / fx
            x, y, w, h, area = st
            size = (w * mm, h * mm)
            if max(size) < min_size or area * mm * mm < min_size ** 2 * 0.5:
                continue
            if min(size) > max_size or area * mm * mm > max_size ** 2:
                if level >= 3:
                    continue
                Pb = cam_points(cv2.erode(comp.astype(np.uint8), np.ones((9, 9), np.uint8)).astype(bool))
                if len(Pb) < 100:
                    continue
                if len(Pb) > 4000:
                    Pb = Pb[rng.choice(len(Pb), 4000, replace=False)]
                bn, bd, _ = fit_plane_ransac(Pb, iters=150, tol=3.0, rng=rng)   # 넓은 면 = 받침판 윗면
                if bn is None:
                    continue
                if bn @ pn < 0:
                    bn, bd = -bn, -bd
                search(comp, bn, bd, level + 1)
                continue
            found.append((comp, st, ce, pn, pd))

    search(np.ones(depth.shape, bool), n, d, 0)

    out = []
    for comp, (x, y, w, h, area), cen, bn, bd in found:
        mm = float(np.median(depth[comp][depth[comp] > 0])) / fx
        size = (w * mm, h * mm)
        r = {"pixel": [float(cen[0]), float(cen[1])], "bbox": [int(x), int(y), int(w), int(h)],
             "size_mm": [round(size[0], 1), round(size[1], 1)], "count": None, "layers": None,
             "top_h": None, "base_h": None, "tilt": None, "inlier": 0.0, "top_cam": None, "top_base": None,
             "ok": False, "why": ""}
        # 4) 윗면: 덩어리 안쪽(가장자리 섞임 빼려고 깎음)에서 높은 쪽 점으로 평면
        inner = cv2.erode(comp.astype(np.uint8), np.ones((7, 7), np.uint8)).astype(bool)
        if inner.sum() < 30:
            inner = comp
        hv = hm[inner]
        good = ~np.isnan(hv)
        if good.sum() < 30:
            r["why"] = "윗면 깊이 점이 적음"
            out.append(r)
            continue
        vs, us = np.nonzero(inner)
        vs, us = vs[good], us[good]
        z = depth[vs, us]
        Pt = np.stack([(us - cx) * z / fx, (vs - cy) * z / fy, z], 1)
        sel = hv[good] >= np.percentile(hv[good], 60) - 0.5 * block_h     # 윗면 근처 점만 (옆면 빼기)
        Pt = Pt[sel]
        if len(Pt) > 800:
            Pt = Pt[rng.choice(len(Pt), 800, replace=False)]
        nt, dt, inl_t = fit_plane_ransac(Pt, rng=rng)
        r["inlier"] = float(inl_t)
        if nt is None:
            r["why"] = "윗면 평면을 못 맞춤"
            out.append(r)
            continue
        if nt @ n < 0:
            nt, dt = -nt, -dt
        u0, v0 = r["pixel"]
        ray = np.array([(u0 - cx) / fx, (v0 - cy) / fy, 1.0])
        top_c = ray * (-dt / (nt @ ray))
        top_h = float(top_c @ n + d)                      # 바닥(작업대)에서 윗면 높이
        tilt = math.degrees(math.acos(min(1.0, abs(nt @ bn))))
        # 5) 기둥 바닥: 이 기둥이 올라선 면 (작업대 또는 받침판). base:="floor" 면 작업대 + plate_h 고정
        if base == "floor":
            base_h = float(plate_h)
            stack_h = top_h - base_h
        else:
            stack_h = float(top_c @ bn + bd)              # 올라선 면에서 윗면까지
            base_h = top_h - stack_h
        layers = stack_h / block_h
        cnt = int(round(layers))
        r.update(count=max(cnt, 0), layers=round(layers, 3), top_h=round(top_h, 2), base_h=round(base_h, 2),
                 tilt=round(tilt, 2), top_cam=[round(v, 2) for v in top_c.tolist()])
        if T_base_cam is not None:
            r["top_base"] = [round(v, 2) for v in (np.asarray(T_base_cam) @ np.array([*top_c, 1.0]))[:3].tolist()]
        why = []
        if inl_t < MIN_INLIER:
            why.append(f"평면 맞는 점 {inl_t * 100:.0f}%")
        if abs(layers - cnt) > MAX_FRAC:
            why.append(f"층 {layers:.2f} (정수에서 {abs(layers - cnt):.2f})")
        if tilt > MAX_TILT_DEG:
            why.append(f"윗면 기울기 {tilt:.1f}°")
        if max_stack is not None and cnt > max_stack:
            why.append(f"{cnt}개 > 최대 {max_stack}")
        r["ok"] = not why
        r["why"] = ", ".join(why)
        out.append(r)
    out.sort(key=lambda r: (round(r["pixel"][1] / 80), r["pixel"][0]))   # 위→아래, 왼→오른
    return out, {"floor_n": n.tolist(), "floor_d": float(d), "floor_inlier": float(inl), "floor_tilt": floor_tilt}


def draw(color_or_depth, stacks):
    import cv2
    img = color_or_depth
    if img.ndim == 2:
        v = img.astype(np.float32)
        v = (255 * (v - v[v > 0].min()) / max(np.ptp(v[v > 0]), 1)).clip(0, 255).astype(np.uint8) if np.any(v > 0) else v.astype(np.uint8)
        img = cv2.applyColorMap(v, cv2.COLORMAP_JET)
    img = img.copy()
    for i, r in enumerate(stacks, 1):
        x, y, w, h = r["bbox"]
        col = (0, 200, 0) if r["ok"] else (0, 0, 255)
        cv2.rectangle(img, (x, y), (x + w, y + h), col, 2)
        txt = f"#{i} {r['count']}" + ("" if r["ok"] else " ?")
        cv2.putText(img, txt, (x, max(15, y - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2)
    return img


def main():
    import argparse
    import cv2
    ap = argparse.ArgumentParser(description="깊이 사진 한 장에서 블록 기둥 개수 세기 (맵 없이)")
    ap.add_argument("depth")
    ap.add_argument("--K", type=float, nargs=4)
    ap.add_argument("--meta")
    ap.add_argument("--color")
    ap.add_argument("--out")
    ap.add_argument("--block_h", type=float, default=BLOCK_H)
    ap.add_argument("--base", default="plane", choices=["plane", "floor"])
    ap.add_argument("--plate_h", type=float, default=0.0)
    a = ap.parse_args()
    depth = cv2.imread(a.depth, cv2.IMREAD_UNCHANGED)
    K, T = a.K, None
    if a.meta:
        m = json.load(open(a.meta))
        K = K or m.get("K")
        T = m.get("T_base_cam")
    if K is None:
        ap.error("--K 또는 --meta(K 포함) 가 필요")
    stacks, info = count_stacks(depth, K, T, a.block_h, base=a.base, plate_h=a.plate_h)
    print(f"바닥 기울기 {info.get('floor_tilt', 0):.1f}°, 기둥 {len(stacks)}개")
    for i, r in enumerate(stacks, 1):
        print(f"#{i}: {r['count']}개 (층 {r['layers']}, 윗면 {r['top_h']} mm, 바닥 {r['base_h']} mm, 크기 {r['size_mm']} mm, "
              f"기울기 {r['tilt']}°)" + (f" BASE {r['top_base']}" if r["top_base"] else "") + ("" if r["ok"] else f" → 재확인: {r['why']}"))
    if a.out:
        bg = cv2.imread(a.color) if a.color else depth
        cv2.imwrite(a.out, draw(bg, stacks))
        print(f"그림: {a.out}")


if __name__ == "__main__":
    main()
