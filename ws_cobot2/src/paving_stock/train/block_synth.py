"""블록 불량 검출(YOLO)용 합성 데이터 만들기 (2026-12-23 chan).

스펀지(노란 판) 위에서 찍은 사진을 '크로마키'로 써서 블록을 오려내고, 여러 배경에 무작위로 붙여 라벨까지 자동으로 만듦.
블록이 실제로는 스펀지 위에 있지 않으니 배경을 다양하게 섞는 게 핵심 (어디서든 검출).

  python3 block_synth.py extract <사진 폴더> <작업 폴더>      # 1) 블록 오리기 + 원본 자동 라벨 + 배경 모으기
  python3 block_synth.py synth   <작업 폴더> --n 2000          # 2) 합성 이미지 + YOLO 라벨 + data.yaml
       옵션: --bg <실제 배경 사진 폴더> (여러 번 가능, 블록 없는 현장 사진이면 가장 좋음. 없으면 무작위 질감 배경만)
             --photo_bg (extract 가 자른 사진 배경도 씀: 라벨 없는 블록·지운 자리 얼룩이 섞일 수 있어 기본은 끔)
             --size 1280x720  --min 2 --max 10  --scale 0.85 1.15  --val 0.1  --seed 0
             --stack 0.5  (12-24: 이 비율의 그림에 '적재대 더미' 장면을 넣음. 0 이면 예전과 같음)

결과 (작업 폴더)
  cutouts/normal/*.png, cutouts/defect/*.png   오린 블록 (투명 배경, RGBA)
  backgrounds/*.jpg                            스펀지 밖 영역·블록 지운 스펀지에서 자른 배경
  real/images, real/labels, real/labels_obb    원본 사진 + 자동 라벨 (검증용으로 쓰기 좋음)
  synth/images/{train,val}, synth/labels/{train,val}       YOLO 박스 (class cx cy w h, 0~1)
  synth/labels_obb/{train,val}                             YOLO OBB (class x1 y1 ... x4 y4, 0~1)
  synth/data.yaml, synth/data_obb.yaml        names: 0 normal, 1 defect
  check.jpg                                   라벨을 그린 미리보기

12-24 chan (사용자 "틀어졌을 때 밑 블록까지 모양으로 잡아서 틀어짐 → 더미 장면 추가"):
  더미 장면 = 같은 자리에 2~4장을 겹쳐 붙이고, 아래 장은 조금씩 밀리고(짧은 변의 ±35%) 틀어지게(±12°) + 어둡게.
  라벨은 맨 위 한 장만 → 모델이 삐져나온 밑 블록은 빼고 맨 위 블록만 잡도록 배움.

판정: 오린 블록 안 빨간(또는 자홍) 픽셀 비율 > red_th(0.15) 이면 defect. 지금 사진은 정상 0.00, 불량 0.45~0.55.
"""
import argparse
import glob
import json
import os
import random

import cv2
import numpy as np

CLASSES = ["normal", "defect"]


# ------------------------------------------------------------------ 1) 스펀지 위 블록 오리기
def segment(im, foam_d=18.0, block_d=28.0):
    """스펀지(화면 가운데 색) 와 색이 많이 다른 덩어리 = 블록. 반환 [{mask, rect, area, red}], 스펀지 영역."""
    lab = cv2.cvtColor(cv2.GaussianBlur(im, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.float32)
    h, w = im.shape[:2]
    ref = np.median(lab[h // 2 - 150:h // 2 + 150, w // 2 - 150:w // 2 + 150].reshape(-1, 3), 0)
    dist = np.linalg.norm(lab - ref, axis=2)
    foam = cv2.morphologyEx((dist < foam_d).astype(np.uint8), cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    n, lab_, st, _ = cv2.connectedComponentsWithStats(foam)
    if n < 2:
        return [], np.zeros((h, w), np.uint8)
    k = 1 + int(np.argmax(st[1:, 4]))
    hull = cv2.convexHull(cv2.findNonZero((lab_ == k).astype(np.uint8)))
    region = np.zeros((h, w), np.uint8)
    cv2.fillConvexPoly(region, hull, 1)
    inner = cv2.erode(region, np.ones((21, 21), np.uint8))
    blk = ((inner > 0) & (dist >= block_d)).astype(np.uint8)
    blk = cv2.morphologyEx(blk, cv2.MORPH_CLOSE, np.ones((11, 11), np.uint8))
    blk = cv2.morphologyEx(blk, cv2.MORPH_OPEN, np.ones((7, 7), np.uint8))
    n, lab_, st, _ = cv2.connectedComponentsWithStats(blk)
    hsv = cv2.cvtColor(im, cv2.COLOR_BGR2HSV)
    out = []
    for i in range(1, n):
        if st[i, 4] < 1500:
            continue
        cnts, _ = cv2.findContours((lab_ == i).astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cnt = max(cnts, key=cv2.contourArea)
        m = np.zeros((h, w), np.uint8)
        cv2.drawContours(m, [cnt], 0, 1, -1)
        rect = cv2.minAreaRect(cnt)
        a, b = sorted(rect[1])
        if a < 10 or not 1.8 <= b / a <= 5.0:                 # 블록은 길쭉 (75 x 25 mm 쯤 → 3:1). 스펀지 가장자리 잡티 거르기
            continue
        if m.sum() / (a * b) < 0.8:                           # 직사각형을 꽉 채워야 블록 (들쭉날쭉한 잡티 거르기)
            continue
        H, S = hsv[..., 0][m > 0], hsv[..., 1][m > 0]
        red = float((((H >= 125) | (H <= 8)) & (S >= 60)).mean())
        out.append({"mask": m, "rect": rect, "area": int(m.sum()), "red": red})
    if out:                                                   # 크기가 다른 것보다 많이 다르면 버림
        med = np.median([o["area"] for o in out])
        out = [o for o in out if 0.6 * med <= o["area"] <= 1.8 * med]   # 블록은 크기가 같음 (높이 차 작음)
    return out, region


def yolo_box(pts, w, h):
    x0, y0 = pts.min(0)
    x1, y1 = pts.max(0)
    x0, x1 = max(0, x0), min(w - 1, x1)
    y0, y1 = max(0, y0), min(h - 1, y1)
    return ((x0 + x1) / 2 / w, (y0 + y1) / 2 / h, (x1 - x0) / w, (y1 - y0) / h)


def obb_line(c, pts, w, h):
    p = np.clip(pts, 0, [w - 1, h - 1]) / [w, h]
    return f"{c} " + " ".join(f"{v:.6f}" for v in p.reshape(-1))


def extract(src, work, red_th=0.15, bg_per_img=2, rng=None):
    rng = rng or random.Random(0)
    fs = sorted(glob.glob(os.path.join(src, "*.jpg")) + glob.glob(os.path.join(src, "*.png")))
    for d in ("cutouts/normal", "cutouts/defect", "backgrounds", "real/images", "real/labels", "real/labels_obb"):
        os.makedirs(os.path.join(work, d), exist_ok=True)
    stat = {"images": 0, "normal": 0, "defect": 0, "skipped": 0}
    for f in fs:
        im = cv2.imread(f)
        if im is None:
            continue
        h, w = im.shape[:2]
        blocks, region = segment(im)
        name = os.path.splitext(os.path.basename(f))[0]
        if not blocks:
            stat["skipped"] += 1
            continue
        stat["images"] += 1
        lines, olines = [], []
        allmask = np.zeros((h, w), np.uint8)
        for j, b in enumerate(blocks):
            c = 1 if b["red"] > red_th else 0
            pts = cv2.boxPoints(b["rect"])
            cx, cy, bw, bh = yolo_box(pts, w, h)
            lines.append(f"{c} {cx:.6f} {cy:.6f} {bw:.6f} {bh:.6f}")
            olines.append(obb_line(c, pts, w, h))
            allmask |= b["mask"]
            # 오리기: 가장자리 1 px 깎고 살짝 흐리게 (붙였을 때 테두리 티 안 나게)
            m = cv2.erode(b["mask"], np.ones((3, 3), np.uint8))
            x, y, bw_, bh_ = cv2.boundingRect(m)
            pad = 4
            x0, y0, x1, y1 = max(0, x - pad), max(0, y - pad), min(w, x + bw_ + pad), min(h, y + bh_ + pad)
            alpha = cv2.GaussianBlur((m[y0:y1, x0:x1] * 255).astype(np.uint8), (3, 3), 0)
            rgba = np.dstack([im[y0:y1, x0:x1], alpha])
            cv2.imwrite(os.path.join(work, "cutouts", CLASSES[c], f"{name}_{j}.png"), rgba)
            stat[CLASSES[c]] += 1
        cv2.imwrite(os.path.join(work, "real/images", name + ".jpg"), im)
        open(os.path.join(work, "real/labels", name + ".txt"), "w").write("\n".join(lines) + "\n")
        open(os.path.join(work, "real/labels_obb", name + ".txt"), "w").write("\n".join(olines) + "\n")
        # 배경: (1) 블록을 지운 사진 전체 (2) 스펀지 밖에서 자른 조각
        hole = cv2.dilate(allmask, np.ones((15, 15), np.uint8))
        clean = cv2.inpaint(im, hole, 7, cv2.INPAINT_TELEA)
        if rng.random() < 0.3:
            cv2.imwrite(os.path.join(work, "backgrounds", f"{name}_clean.jpg"), clean)
        outside = (region == 0).astype(np.uint8)
        for k in range(bg_per_img):
            for _ in range(20):
                cw, ch = rng.randint(w // 5, w // 2), rng.randint(h // 5, h // 2)
                x, y = rng.randint(0, w - cw), rng.randint(0, h - ch)
                if outside[y:y + ch, x:x + cw].mean() > 0.97:
                    cv2.imwrite(os.path.join(work, "backgrounds", f"{name}_out{k}.jpg"), clean[y:y + ch, x:x + cw])
                    break
    json.dump(stat, open(os.path.join(work, "extract_stat.json"), "w"), indent=1)
    return stat


# ------------------------------------------------------------------ 2) 합성
def procedural_bg(w, h, rng):
    """무작위 배경: 단색 / 그라데이션 / 잡음 질감 / 나뭇결 비슷한 줄무늬 / 자갈 비슷한 점."""
    kind = rng.choice(["solid", "grad", "noise", "stripe", "gravel"])
    base = np.array([rng.randint(30, 230) for _ in range(3)], np.float32)
    if kind == "solid":
        img = np.ones((h, w, 3), np.float32) * base
    elif kind == "grad":
        b2 = np.array([rng.randint(30, 230) for _ in range(3)], np.float32)
        t = np.linspace(0, 1, w if rng.random() < 0.5 else h)
        g = t[None, :, None] if len(t) == w else t[:, None, None]
        img = np.broadcast_to(base * (1 - g) + b2 * g, (h, w, 3)).astype(np.float32).copy()
    elif kind == "noise":
        s = rng.choice([4, 8, 16, 32])
        n = np.random.default_rng(rng.randint(0, 1 << 30)).normal(0, 25, (h // s + 1, w // s + 1, 1))
        img = base + cv2.resize(n, (w, h), interpolation=cv2.INTER_CUBIC)[..., None]
    elif kind == "stripe":
        f = rng.uniform(0.01, 0.08)
        yy = np.arange(h)[:, None] + np.random.default_rng(rng.randint(0, 1 << 30)).normal(0, 3, (h, w))
        img = base + 18 * np.sin(yy * f)[..., None]
        if rng.random() < 0.5:
            img = img.transpose(1, 0, 2)
            img = cv2.resize(img, (w, h))
    else:
        r = np.random.default_rng(rng.randint(0, 1 << 30))
        img = np.ones((h, w, 3), np.float32) * base
        for _ in range(rng.randint(300, 1500)):
            c = (base + r.normal(0, 35, 3)).clip(0, 255)
            cv2.circle(img, (int(r.integers(0, w)), int(r.integers(0, h))), int(r.integers(2, 9)), c.tolist(), -1)
        img = cv2.GaussianBlur(img, (3, 3), 0)
    return np.clip(img, 0, 255).astype(np.uint8)


def load_bg(paths, w, h, rng):
    if paths and rng.random() < 0.75:
        im = cv2.imread(rng.choice(paths))
        if im is not None:
            ih, iw = im.shape[:2]
            s = max(w / iw, h / ih) * rng.uniform(1.0, 1.6)
            im = cv2.resize(im, (int(iw * s) + 1, int(ih * s) + 1))
            y, x = rng.randint(0, im.shape[0] - h), rng.randint(0, im.shape[1] - w)
            im = im[y:y + h, x:x + w]
            if rng.random() < 0.5:
                im = cv2.flip(im, rng.choice([-1, 0, 1]))
            return im
    return procedural_bg(w, h, rng)


def jitter_color(bgr, rng, strength=1.0):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV).astype(np.float32)
    hsv[..., 0] = (hsv[..., 0] + rng.uniform(-5, 5) * strength) % 180
    hsv[..., 1] *= rng.uniform(0.75, 1.25) ** strength
    hsv[..., 2] *= rng.uniform(0.7, 1.3) ** strength
    return cv2.cvtColor(np.clip(hsv, 0, 255).astype(np.uint8), cv2.COLOR_HSV2BGR)


def rotate_rgba(rgba, ang, scale):
    h, w = rgba.shape[:2]
    M = cv2.getRotationMatrix2D((w / 2, h / 2), ang, scale)
    c, s = abs(M[0, 0]), abs(M[0, 1])
    nw, nh = int(h * s + w * c) + 2, int(h * c + w * s) + 2
    M[0, 2] += nw / 2 - w / 2
    M[1, 2] += nh / 2 - h / 2
    return cv2.warpAffine(rgba, M, (nw, nh), flags=cv2.INTER_LINEAR, borderValue=(0, 0, 0, 0))


def paste(canvas, rgba, x, y, rng, shadow=True):
    """알파 합성 + 그림자. 반환 블록 마스크 (캔버스 크기)."""
    H, W = canvas.shape[:2]
    h, w = rgba.shape[:2]
    x0, y0, x1, y1 = max(0, x), max(0, y), min(W, x + w), min(H, y + h)
    if x1 <= x0 or y1 <= y0:
        return None
    a = rgba[y0 - y:y1 - y, x0 - x:x1 - x, 3:4].astype(np.float32) / 255
    if shadow and rng.random() < 0.7:                         # 그림자: 아래·옆으로 조금 밀린 흐린 어둠
        dx, dy = rng.randint(-8, 8), rng.randint(2, 10)
        sh = np.zeros((H, W), np.float32)
        sx0, sy0, sx1, sy1 = max(0, x0 + dx), max(0, y0 + dy), min(W, x1 + dx), min(H, y1 + dy)
        if sx1 > sx0 and sy1 > sy0:
            sh[sy0:sy1, sx0:sx1] = a[sy0 - y0 - dy:sy1 - y0 - dy, sx0 - x0 - dx:sx1 - x0 - dx, 0]
            sh = cv2.GaussianBlur(sh, (0, 0), rng.uniform(3, 8)) * rng.uniform(0.25, 0.5)
            canvas[:] = (canvas.astype(np.float32) * (1 - sh[..., None])).astype(np.uint8)
    roi = canvas[y0:y1, x0:x1].astype(np.float32)
    fg = rgba[y0 - y:y1 - y, x0 - x:x1 - x, :3].astype(np.float32)
    canvas[y0:y1, x0:x1] = (fg * a + roi * (1 - a)).astype(np.uint8)
    m = np.zeros((H, W), np.uint8)
    m[y0:y1, x0:x1] = (a[..., 0] > 0.5)
    return m


def short_side(rgba):
    cnts, _ = cv2.findContours((rgba[..., 3] > 127).astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not cnts:
        return min(rgba.shape[:2])
    (_, _), (w, h), _ = cv2.minAreaRect(max(cnts, key=cv2.contourArea))
    return min(w, h)


def paste_side(canvas, r, x, y, rng, frac):
    """12-24 chan (jhk 비교 문서: 3·4번 칸은 옆면까지 덮어 박스 폭 29~34 mm): 비스듬히 본 블록 옆면.
    윗면 모양을 어둡게 해서 한쪽으로 조금씩 밀어 겹쳐 그림 (윗면은 그 위에 따로 붙임, 라벨은 윗면만).
    frac: 옆면 폭 / 짧은 변 (적재대 사진 3·4번 칸은 약 0.2~0.35). 반환 옆면 마스크."""
    L = frac * short_side(r)
    if L < 1.0:
        return None
    a = rng.uniform(0, 2 * np.pi)
    dark = darken(r, rng.uniform(0.35, 0.7))
    dark[..., :3] = cv2.GaussianBlur(dark[..., :3], (0, 0), 0.8)
    steps, m = max(2, int(L)), None
    for k in range(steps, 0, -1):                             # 먼 쪽부터 (마지막 장이 윗면 바로 밑)
        off = k / steps * L
        mk = paste(canvas, dark, x + int(round(off * np.cos(a))), y + int(round(off * np.sin(a))), rng, shadow=(k == steps))
        if mk is not None:
            m = mk if m is None else (m | mk)
    return m


def darken(rgba, f):
    out = rgba.copy()
    out[..., :3] = np.clip(out[..., :3].astype(np.float32) * f, 0, 255).astype(np.uint8)
    return out


def own_angle(rgba):
    """오린 블록이 사진에서 놓여 있던 각 (긴 변, 도, cv2 회전 방향과 같은 부호). 이만큼 빼고 돌려야 원하는 각이 됨."""
    cnts, _ = cv2.findContours((rgba[..., 3] > 127).astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not cnts:
        return 0.0
    (_, _), (w, h), a = cv2.minAreaRect(max(cnts, key=cv2.contourArea))
    return -(a if w >= h else a + 90.0)                       # minAreaRect 는 영상 좌표(y 아래) → cv2 회전(반시계 +)으로


def place_stack(canvas, occ, cut, load, rng, scale, W, H, side=0.0):
    """12-24: 적재대 더미 하나. 반환 (클래스, 맨 위 블록 마스크) 또는 None. 아래 장부터 붙이고 맨 위를 마지막에."""
    c = rng.randrange(2)
    top = load(rng.choice(cut[CLASSES[c]])).copy()
    top[..., :3] = jitter_color(top[..., :3], rng, 0.6)
    short = min(top.shape[:2])
    ang, sc = rng.uniform(0, 360), rng.uniform(*scale)
    rt = rotate_rgba(top, ang - own_angle(top), sc)          # 조각마다 원래 각을 빼서 맞춤 (안 하면 아래 장이 30~40° 틀어짐)
    h, w = rt.shape[:2]
    pad = int(short * 0.6)
    for _try in range(15):
        x = rng.randint(pad, max(pad + 1, W - w - pad))
        y = rng.randint(pad, max(pad + 1, H - h - pad))
        x0, y0, x1, y1 = max(0, x - pad), max(0, y - pad), min(W, x + w + pad), min(H, y + h + pad)
        if occ[y0:y1, x0:x1].mean() < 0.05:
            break
    else:
        return None
    cx, cy = x + w / 2, y + h / 2
    n = rng.randint(1, 3)                                     # 아래 장 수 (총 2~4장)
    for k in range(n, 0, -1):                                 # 맨 아래부터
        low = load(rng.choice(cut[CLASSES[rng.randrange(2)]])).copy()
        low[..., :3] = jitter_color(low[..., :3], rng, 0.6)
        low = darken(low, rng.uniform(0.55, 0.85) ** (0.5 + 0.5 * k))   # 아래일수록 어둡게 (그늘)
        rl = rotate_rgba(low, ang - own_angle(low) + rng.uniform(-12, 12), sc)
        dx, dy = (rng.uniform(-0.35, 0.35) * short * sc for _ in range(2))
        lh, lw = rl.shape[:2]
        lx, ly = int(cx + dx - lw / 2), int(cy + dy - lh / 2)
        if side > 0:
            ms = paste_side(canvas, rl, lx, ly, rng, rng.uniform(0, side))
            if ms is not None:
                occ |= ms
        m = paste(canvas, rl, lx, ly, rng)
        if m is not None:
            occ |= m
    if side > 0:
        ms = paste_side(canvas, rt, x, y, rng, rng.uniform(0, side))
        if ms is not None:
            occ |= ms
    m = paste(canvas, rt, x, y, rng, shadow=side <= 0)
    if m is None or m.sum() < 400:
        return None
    occ |= m
    return c, m


def synth(work, n=2000, size=(1280, 720), nmin=2, nmax=10, scale=(0.85, 1.15), val=0.1, bg_dirs=(), seed=0, photo_bg=False,
          stack=0.0, side=0.0, side_p=0.6, out_bg=False):
    rng = random.Random(seed)
    W, H = size
    cut = {c: sorted(glob.glob(os.path.join(work, "cutouts", c, "*.png"))) for c in CLASSES}
    if not all(cut.values()):
        raise SystemExit(f"오린 블록이 없음: {[(c, len(v)) for c, v in cut.items()]} (extract 먼저)")
    cache = {}

    def load(p):
        if p not in cache:
            cache[p] = cv2.imread(p, cv2.IMREAD_UNCHANGED)
        return cache[p]

    # 12-23: 사진에서 자른 배경은 기본으로 안 씀 — 지운 블록 자리가 얼룩으로 남고, 작업대 쪽엔 라벨 없는 진짜 블록(젠가 더미)이 찍혀 있어서
    #   모델이 '블록인데 배경'으로 배움. 블록 없는 현장 사진을 --bg 로 주는 게 가장 좋음. 꼭 쓰려면 --photo_bg
    bgs = glob.glob(os.path.join(work, "backgrounds", "*.jpg")) if photo_bg else []
    if out_bg and not photo_bg:                               # 12-24: 스펀지 밖(작업대·검은 판·레고 쪽) 조각만. 지운 블록 얼룩이 없음
        bgs = glob.glob(os.path.join(work, "backgrounds", "*_out*.jpg"))
    for d in bg_dirs:
        bgs += [p for e in ("jpg", "jpeg", "png") for p in glob.glob(os.path.join(d, "**", "*." + e), recursive=True)]
    out = os.path.join(work, "synth")
    for sub in ("images", "labels", "labels_obb"):
        for sp in ("train", "val"):
            os.makedirs(os.path.join(out, sub, sp), exist_ok=True)
    counts = {c: 0 for c in CLASSES}
    for i in range(n):
        sp = "val" if rng.random() < val else "train"
        canvas = load_bg(bgs, W, H, rng).copy()
        occ = np.zeros((H, W), np.uint8)
        lines, olines = [], []
        k = rng.randint(nmin, nmax)
        if stack > 0 and rng.random() < stack:                # 12-24: 더미 장면 1~3개 먼저 (맨 위만 라벨)
            for _ in range(rng.randint(1, 3)):
                got = place_stack(canvas, occ, cut, load, rng, scale, W, H, side if rng.random() < side_p else 0.0)
                if got is None:
                    continue
                c, m = got
                cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                pts = cv2.boxPoints(cv2.minAreaRect(max(cnts, key=cv2.contourArea)))
                cx, cy, bw, bh = yolo_box(pts, W, H)
                lines.append(f"{c} {cx:.6f} {cy:.6f} {bw:.6f} {bh:.6f}")
                olines.append(obb_line(c, pts, W, H))
                counts[CLASSES[c]] += 1
            k = max(0, k - 3)
        for _ in range(k):
            c = rng.randrange(2)
            rgba = load(rng.choice(cut[CLASSES[c]])).copy()
            rgba[..., :3] = jitter_color(rgba[..., :3], rng, 0.6)
            if rng.random() < 0.5:
                rgba = cv2.flip(rgba, rng.choice([0, 1]))
            ang, sc = rng.uniform(0, 360), rng.uniform(*scale)
            r = rotate_rgba(rgba, ang, sc)
            h, w = r.shape[:2]
            for _try in range(15):                            # 거의 안 겹치게 (가끔 조금 겹침 허용)
                x = rng.randint(-w // 4, W - 3 * w // 4)
                y = rng.randint(-h // 4, H - 3 * h // 4)
                x0, y0, x1, y1 = max(0, x), max(0, y), min(W, x + w), min(H, y + h)
                if x1 - x0 < w * 0.6 or y1 - y0 < h * 0.6:
                    continue
                if occ[y0:y1, x0:x1].mean() < 0.08:
                    break
            else:
                continue
            sd = side if side > 0 and rng.random() < side_p else 0.0
            ms = paste_side(canvas, r, x, y, rng, rng.uniform(0.05, sd)) if sd else None
            m = paste(canvas, r, x, y, rng, shadow=not sd)
            if m is None or m.sum() < 400:
                continue
            occ |= m
            if ms is not None:
                occ |= ms
            cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            pts = cv2.boxPoints(cv2.minAreaRect(max(cnts, key=cv2.contourArea)))
            cx, cy, bw, bh = yolo_box(pts, W, H)
            lines.append(f"{c} {cx:.6f} {cy:.6f} {bw:.6f} {bh:.6f}")
            olines.append(obb_line(c, pts, W, H))
            counts[CLASSES[c]] += 1
        # 화면 전체: 밝기·색·흐림·잡음
        canvas = jitter_color(canvas, rng, 0.5)
        if rng.random() < 0.3:
            canvas = cv2.GaussianBlur(canvas, (0, 0), rng.uniform(0.5, 1.5))
        if rng.random() < 0.4:
            canvas = np.clip(canvas + np.random.default_rng(i).normal(0, rng.uniform(2, 7), canvas.shape), 0, 255).astype(np.uint8)
        name = f"syn_{i:05d}"
        cv2.imwrite(os.path.join(out, "images", sp, name + ".jpg"), canvas, [cv2.IMWRITE_JPEG_QUALITY, rng.randint(80, 97)])
        open(os.path.join(out, "labels", sp, name + ".txt"), "w").write("\n".join(lines) + ("\n" if lines else ""))
        open(os.path.join(out, "labels_obb", sp, name + ".txt"), "w").write("\n".join(olines) + ("\n" if olines else ""))
    names = "\n".join(f"  {i}: {c}" for i, c in enumerate(CLASSES))
    open(os.path.join(out, "data.yaml"), "w").write(
        f"path: {os.path.abspath(out)}\ntrain: images/train\nval: images/val\nnames:\n{names}\n")
    # OBB 는 labels_obb 를 labels 로 보게 따로 폴더를 링크
    obb = os.path.join(work, "synth_obb")
    os.makedirs(obb, exist_ok=True)
    for sub, tgt in (("images", "images"), ("labels", "labels_obb")):
        link = os.path.join(obb, sub)
        if not os.path.lexists(link):
            os.symlink(os.path.join(os.path.abspath(out), tgt), link)
    open(os.path.join(obb, "data.yaml"), "w").write(
        f"path: {os.path.abspath(obb)}\ntrain: images/train\nval: images/val\nnames:\n{names}\n")
    return counts


def preview(img_dir, lab_dir, out, k=6, seed=0):
    rng = random.Random(seed)
    fs = sorted(glob.glob(os.path.join(img_dir, "*.jpg")))
    tiles = []
    for f in rng.sample(fs, min(k, len(fs))):
        im = cv2.imread(f)
        h, w = im.shape[:2]
        lab = os.path.join(lab_dir, os.path.splitext(os.path.basename(f))[0] + ".txt")
        for ln in open(lab).read().split("\n") if os.path.exists(lab) else []:
            if not ln.strip():
                continue
            c, cx, cy, bw, bh = ln.split()
            cx, cy, bw, bh = float(cx) * w, float(cy) * h, float(bw) * w, float(bh) * h
            col = (0, 0, 255) if c == "1" else (0, 220, 0)
            cv2.rectangle(im, (int(cx - bw / 2), int(cy - bh / 2)), (int(cx + bw / 2), int(cy + bh / 2)), col, 3)
            cv2.putText(im, CLASSES[int(c)], (int(cx - bw / 2), int(cy - bh / 2) - 4), 0, 0.8, col, 2)
        tiles.append(cv2.resize(im, (640, 360)))
    while len(tiles) % 2:
        tiles.append(np.zeros_like(tiles[0]))
    cv2.imwrite(out, np.vstack([np.hstack(tiles[i:i + 2]) for i in range(0, len(tiles), 2)]))


def main():
    ap = argparse.ArgumentParser(description="블록 불량 검출용 합성 데이터")
    sp = ap.add_subparsers(dest="cmd", required=True)
    e = sp.add_parser("extract")
    e.add_argument("src")
    e.add_argument("work")
    e.add_argument("--red_th", type=float, default=0.15)
    s = sp.add_parser("synth")
    s.add_argument("work")
    s.add_argument("--n", type=int, default=2000)
    s.add_argument("--size", default="1280x720")
    s.add_argument("--min", type=int, default=2)
    s.add_argument("--max", type=int, default=10)
    s.add_argument("--scale", type=float, nargs=2, default=[0.85, 1.15])
    s.add_argument("--val", type=float, default=0.1)
    s.add_argument("--bg", action="append", default=[])
    s.add_argument("--seed", type=int, default=0)
    s.add_argument("--photo_bg", action="store_true", help="extract 가 자른 사진 배경도 씀 (라벨 없는 블록이 섞일 수 있음)")
    s.add_argument("--stack", type=float, default=0.0, help="적재대 더미 장면을 넣을 그림 비율 (12-24, 맨 위 블록만 라벨)")
    s.add_argument("--side", type=float, default=0.0, help="옆면 폭 최대 (짧은 변 비율, 12-24 3차: 0.35). 라벨은 윗면만")
    s.add_argument("--side_p", type=float, default=0.6, help="옆면을 그릴 블록 비율")
    s.add_argument("--out_bg", action="store_true", help="extract 의 스펀지 밖 배경 조각(*_out*.jpg)만 배경으로 씀")
    a = ap.parse_args()
    if a.cmd == "extract":
        st = extract(a.src, a.work, a.red_th)
        print(f"사진 {st['images']}장에서 정상 {st['normal']}개, 불량 {st['defect']}개 오림 (블록 못 찾은 사진 {st['skipped']}장)")
        preview(os.path.join(a.work, "real/images"), os.path.join(a.work, "real/labels"), os.path.join(a.work, "check_real.jpg"))
        print(f"미리보기: {os.path.join(a.work, 'check_real.jpg')}")
    else:
        W, H = map(int, a.size.lower().split("x"))
        c = synth(a.work, a.n, (W, H), a.min, a.max, tuple(a.scale), a.val, a.bg, a.seed, a.photo_bg, a.stack, a.side, a.side_p, a.out_bg)
        out = os.path.join(a.work, "synth")
        preview(os.path.join(out, "images/train"), os.path.join(out, "labels/train"), os.path.join(a.work, "check_synth.jpg"))
        print(f"합성 {a.n}장: 정상 {c['normal']}개, 불량 {c['defect']}개 → {out}/data.yaml (OBB: {a.work}/synth_obb/data.yaml)")
        print(f"미리보기: {os.path.join(a.work, 'check_synth.jpg')}")


if __name__ == "__main__":
    main()
