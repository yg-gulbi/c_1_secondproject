"""적재대 판에 낱개로 놓인 블록을 사진에서 찾아 다시 집을 자리를 정함 (12-30 사용자 "위치를 기억할 게 아니고 어떤 블록을 써도 되니까 보고 집자"). ROS 없음.

기억한 자리는 어느 것부터 집을지 고르는 데만 쓴다. 12-30 12:07 실제: 놓은 자리와 사진의 자리가 약 10 mm 달랐음.
paving_stock.triple.find_groups 는 14 mm 떨어진 낱개들을 한 묶음으로 보므로 (12-30 12:13 사진) 낱개는 여기서 색과 높이로 하나씩 나눈다.
"""
import math

import numpy as np

from paving_stock import triple as TR
from paving_stock.defect import RgbDefect
from paving_stock.stock_depth import points_in_base

from .plate_spot import k4, middle, still_there
from .repair_lift import tool_rz

PX = 0.5                    # 위에서 본 그림의 한 점 mm
LONG, SHORT = (68.0, 80.0), (20.0, 29.0)        # 블록 한 장(75 x 24.5)으로 보는 크기
TOP_MM = 6.0                # 윗면이 판 + 두께에서 이만큼 넘게 다르면 한 층이 아님. 카메라는 늘 2~3 높게 읽음 (12-30 사진 28.1~30.0, 판 11 + 15)
FLAT_MM = 4.0               # 윗면이 스스로의 가운데 높이에서 이만큼 넘게 벗어나면 기운 것 (깊이 잡음 포함)


def _top_view(bgr, z, K, T, area):
    """높이 z 를 바로 위에서 본 그림. 열 = BASE X, 행 = BASE Y."""
    import cv2
    (x0, x1), (y0, y1) = area
    w, h = int((x1 - x0) / PX), int((y1 - y0) / PX)
    at = TR._pixels(np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]]), z, K, T)
    M = cv2.getPerspectiveTransform(np.array([[0, 0], [w, 0], [w, h], [0, h]], np.float32), at)
    return cv2.warpPerspective(bgr, M, (w, h), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP)


def _inside(P, x, y, deg, box):
    """가운데 (x, y), u 방향 deg 인 네모 (u0, u1, w0, w1) 안의 점."""
    t = math.radians(deg)
    dx, dy = P[..., 0] - x, P[..., 1] - y
    u, w = dx * math.cos(t) + dy * math.sin(t), -dx * math.sin(t) + dy * math.cos(t)
    return (u > box[0]) & (u < box[1]) & (w > box[2]) & (w < box[3])


def find_singles(bgr, depths, K, T, plate_z, cfg, area=TR.AREA):
    """낱개 블록들 [{x, y, angle, top_z}]. angle: 블록 두께 방향(u, 0~180). 손가락은 그 직각(길이 양 끝)으로 들어간다.
    한 층이고 평평하고, 빨간 표시가 없고, 손가락과 그리퍼 몸통 자리가 빈 것만."""
    import cv2
    K, d = k4(K), middle(depths)
    P, ok = points_in_base(d, K, T), d > 0
    c, f, top = cfg['place'], cfg['finger'], plate_z + cfg['place']['block_mm']
    light = cv2.cvtColor(_top_view(bgr, top, K, T, area), cv2.COLOR_BGR2LAB)[..., 0]
    _, m = cv2.threshold(cv2.GaussianBlur(light, (5, 5), 0), 0, 255, cv2.THRESH_BINARY | cv2.THRESH_OTSU)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((9, 9), np.uint8))
    out, red = [], RgbDefect()
    for line in cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0]:
        (cx, cy), (a, b), deg = cv2.minAreaRect(line)
        a, b = a * PX, b * PX
        if a > b:                                               # 짧은 변의 방향이 u
            a, b, deg = b, a, deg + 90.0
        if not (SHORT[0] < a < SHORT[1] and LONG[0] < b < LONG[1]) or cv2.contourArea(line) * PX ** 2 < 0.85 * a * b:
            continue
        x, y, deg = area[0][0] + cx * PX, area[1][0] + cy * PX, deg % 180.0
        face = P[_inside(P, x, y, deg, (-8, 8, -32, 32)) & ok][:, 2]
        mid = float(np.median(face)) if len(face) >= 200 else math.inf
        if abs(mid - top) > TOP_MM or np.mean(abs(face - mid) < FLAT_MM) < 0.9:
            continue
        floor = mid - c['block_mm']                             # 이 블록이 놓인 바닥
        end, side = cfg['grip']['open_mm'] / 2 + f['thick_mm'], f['half_u_mm']
        tips = _inside(P, x, y, deg, (-side, side, b / 2 + 6, end)) | _inside(P, x, y, deg, (-side, side, -end, -b / 2 - 6))
        body = _inside(P, x, y, deg, (-c['body_half_mm'][0], c['body_half_mm'][0], -c['body_half_mm'][1], c['body_half_mm'][1]))
        if (tips & ok).sum() < 0.7 * max(tips.sum(), 1) or np.mean(P[tips & ok][:, 2] > floor + c['finger_max_mm']) > 0.05:
            continue                                            # 손가락이 들어갈 자리가 막혔거나 안 보임
        if (P[body & ok][:, 2] > floor + c['tall_mm']).sum() > 30:
            continue
        spot = {'x': x, 'y': y, 'angle': deg, 'top_z': mid}
        if not red.check(bgr, dict(spot, angle=deg + 90.0), K, T)['defect']:
            out.append(spot)
    return out


def _threes(bgr, depths, K, T, plate_z, cfg):
    """나란히 붙은 세 장 묶음 (가로 줄). angle 은 블록 길이 방향이고 손가락은 그 직각."""
    top = plate_z + cfg['place']['block_mm']
    return [g for g in TR.find_groups(bgr, middle(depths), k4(K), T)
            if g['ok'] and g['layers'] == 1 and g['count'] == 3 and abs(g['top_z'] - top) < TOP_MM]


def find_off_plate(depths, K, T, spot, lifted, cfg, reach=45.0):
    """판이 아닌 곳(판 옆 책상)에 놓은 블록 한 장을 높이로 찾는다. 밝은 나무 바닥이라 색으로는 안 나뉜다 (12-30 15:33 실제: 판에서만 찾다가 못 찾아 멈춤).
    놓은 자리에서 reach 안에 블록 두께만큼 솟은 덩어리가 블록 한 장 크기일 때만 {x, y, angle}. 아니면 None."""
    import cv2
    d = middle(depths)
    P, (x0, y0) = points_in_base(d, k4(K), T), lifted['place_xy']
    near = (d > 0) & (abs(P[..., 0] - x0) < reach + 45) & (abs(P[..., 1] - y0) < reach + 45)
    if near.sum() < 500:
        return None
    z = P[near][:, 2]
    floor = float(np.percentile(z, 25))                         # 둘레 바닥. 그 높이의 기억 값은 틀렸을 수 있음
    p = P[near][abs(z - floor - cfg['place']['block_mm']) < TOP_MM]
    n = int(2 * (reach + 45))
    m = np.zeros((n, n), np.uint8)
    j, i = (p[:, 0] - x0 + n / 2).astype(int), (p[:, 1] - y0 + n / 2).astype(int)
    k = (i >= 0) & (i < n) & (j >= 0) & (j < n)
    m[i[k], j[k]] = 1
    m = cv2.morphologyEx(cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8)), cv2.MORPH_OPEN, np.ones((9, 9), np.uint8))
    best = None
    for line in cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0]:
        (cx, cy), (a, b), deg = cv2.minAreaRect(line)
        if a > b:
            a, b, deg = b, a, deg + 90.0
        x, y = x0 + cx - n / 2 + 0.5, y0 + cy - n / 2 + 0.5
        off = math.hypot(x - x0, y - y0)
        if SHORT[0] - 4 < a < SHORT[1] + 4 and LONG[0] - 6 < b < LONG[1] + 4 and off < reach and (best is None or off < best[0]):
            best = (off, {'x': x, 'y': y, 'angle': deg % 180.0, 'floor': floor})
    return best and best[1]


def pick_places(shot, plans, spots, lifts, cfg, log):
    """판에 둔 묶음마다 사진에서 찾은 것을 하나씩 정해 [(spot, lifted)] 로. 도로에 둔 것은 그대로. 못 정한 것은 None.
    기억한 자리에서 가까운 것부터 고르고, 그 블록이 없으면 판의 다른 블록을 쓴다 (어떤 블록이든 같음).
    붙어 있어 하나씩 안 나뉘면 기억한 자리에 그대로 있는지 확인해 그 자리를 쓴다."""
    out = [None if 'place' in s else (s, q) for s, q in zip(spots, lifts)]
    todo = [i for i, s in enumerate(spots) if s.get('place') == '판']
    beside = [i for i, s in enumerate(spots) if 'place' in s and i not in todo]
    seen, z = {'V': [], 'H': []}, None
    if todo:
        z = float(np.median([spots[i]['road_mm'] for i in todo]))
        seen = {'V': find_singles(*shot, z, cfg), 'H': _threes(*shot, z, cfg) if any(plans[i]['kind'] == 'H' for i in todo) else []}

    def far(i, g):
        return math.hypot(g['x'] - lifts[i]['place_xy'][0], g['y'] - lifts[i]['place_xy'][1])

    def use(i, g):
        s, rx, near = spots[i], cfg['pose']['orient_xy'], cfg['pose']['rz_near']
        xy = [round(g['x'], 1), round(g['y'], 1)]
        log.info(f"사진에서 찾음: {plans[i]['cells']}번 자리에 쓸 블록 X {xy[0]}, Y {xy[1]}, {g['angle']:.0f}도 (놓았던 자리에서 {far(i, g):.0f} mm)")
        out[i] = (dict(s, xy=xy, angle=round(g['angle'], 1), orient=[*rx, round(tool_rz(rx[0], g['angle'], near), 2)]), dict(lifts[i], place_xy=xy))
    for i in beside:
        g = find_off_plate(*shot[1:], spots[i], lifts[i], cfg) if plans[i]['kind'] == 'V' else None
        if g:
            use(i, g)
        elif still_there(*shot[1:], plans[i], spots[i], cfg):
            out[i] = (spots[i], lifts[i])
    pairs = sorted((far(i, g), i, k) for i in todo for k, g in enumerate(seen[plans[i]['kind']]))
    used = set()
    for limit in (25.0, math.inf):                              # 놓았던 블록부터, 그다음 남은 아무 블록
        if limit > 25.0:
            for i in todo:                                      # 하나로 안 나뉘어도 놓은 자리에 그대로면 그 자리를 씀
                if out[i] is None and 'angle' in spots[i] and still_there(*shot[1:], plans[i], spots[i], cfg):
                    log.info(f"{plans[i]['cells']}번은 하나로 안 나뉘지만 놓은 자리에 그대로 있음 → 그 자리에서 집음")
                    out[i] = (spots[i], lifts[i])
        for q, i, k in pairs:
            g = seen[plans[i]['kind']][k]
            taken = any(o is not None and 'place' in o[0] and math.hypot(g['x'] - o[0]['xy'][0], g['y'] - o[0]['xy'][1]) < 20.0 for o in out)
            if q <= limit and out[i] is None and (plans[i]['kind'], k) not in used and not taken:
                used.add((plans[i]['kind'], k))
                use(i, g)
    return out
