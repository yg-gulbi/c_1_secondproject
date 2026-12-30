"""07-2 빼낸 블록을 두 인도 사이 도로의 빈 곳에 내려놓기. 계산과 동작 순서이고 ROS 는 없다. 길이 mm.

find_spot 이 도로를 찍은 깊이 영상에서 평평하고 빈 자리를 고르고, put_on_road 가 힘을 보며 내려가 닿은 높이에서 놓는다.
높이는 '평소 보이는 블록 면'(depth_step.yaml 의 seen_z, seen_slope)이 0 이다. 두 사진의 카메라 높이와 기울기 오차가 같아서 서로 뺄 수 있다.
"""
import math

import cv2
import numpy as np

from .repair_scrap import height_map


class PlaceError(RuntimeError):
    """도로에 놓을 수 없음."""


def usual_face(T, level):
    """그 촬영 위치에서 평소 보이는 블록 면 (a, b, c). z = a x + b y + c"""
    a, b = level['seen_slope']
    return np.array([a, b, level['seen_z'] - a * T[0, 3] - b * T[1, 3]])


def _ratio(ok, half_u, v0, v1):
    """칸마다, 그곳에서 본 창 (u ± half_u, v0 ~ v1) 안의 ok 비율. 지도 밖은 아닌 것으로 센다."""
    hu, a, b = int(math.ceil(half_u)), int(math.floor(v0)), int(math.ceil(v1))
    p = max(hu, abs(a), abs(b)) + 1
    s = np.pad(ok, p).astype(np.int64).cumsum(0).cumsum(1)
    n, m = ok.shape
    i, j = np.mgrid[p:p + n, p:p + m]
    box = s[i + hu, j + b] - s[i - hu - 1, j + b] - s[i + hu, j + a - 1] + s[i - hu - 1, j + a - 1]
    return box / ((2 * hu + 1) * (b - a + 1))


def _biggest(mask, height, X, Y):
    """가장 넓게 솟은 물건이 어디 있는지 알리는 글."""
    n, lab, stat, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8))
    if n < 2:
        return ''
    m = lab == 1 + int(np.argmax(stat[1:, cv2.CC_STAT_AREA]))
    (x0, x1), (y0, y1) = (np.percentile(q[m], [1, 99]) for q in (X, Y))
    return f'. 가장 큰 물건: X {x0:.0f}~{x1:.0f}, Y {y0:.0f}~{y1:.0f}, 도로 위 {np.median(height[m]):.0f} mm → 치우고 다시'


def find_spot(depths, K, T, frame, kind, near_x, cfg, level):
    """도로에서 블록 묶음(가로 3장 또는 세로 1장)을 놓을 자리. 반환 {'xy', 'road_mm', 'free'}. 없으면 PlaceError."""
    c, g, f = cfg['place'], cfg['grip'], cfg['finger']
    (x0, x1), (y0, y1) = c['x_range'], c['y_range']
    body_u, body_v = c['body_half_mm']
    q = np.array([[x - frame.origin_xy[0], y - frame.origin_xy[1]] for x in (x0 - body_u, x1 + body_u) for y in (y0 - 10, y1 + 10)])
    a = math.radians(frame.yaw_deg)
    uv = np.stack([q[:, 0] * math.cos(a) + q[:, 1] * math.sin(a), -q[:, 0] * math.sin(a) + q[:, 1] * math.cos(a)], 1)
    rect = (*(int(v) for v in (math.floor(uv[:, 0].min()), math.ceil(uv[:, 0].max()))), *(int(v) for v in (math.floor(uv[:, 1].min()), math.ceil(uv[:, 1].max()))))
    h = height_map(depths, K, T, frame, usual_face(T, level), rect, 0.0)
    if h is None:
        raise PlaceError('도로가 화면에 다 안 들어옴')
    i, j = np.mgrid[:h.shape[0], :h.shape[1]]
    u, v = rect[0] + i + 0.5, rect[2] + j + 0.5
    X = frame.origin_xy[0] + u * math.cos(a) - v * math.sin(a)
    Y = frame.origin_xy[1] + u * math.sin(a) + v * math.cos(a)
    road_area = (X >= x0) & (X <= x1) & (Y >= y0) & (Y <= y1)
    seen = np.isfinite(h)
    if (seen & road_area).sum() < 0.5 * road_area.sum():
        raise PlaceError('도로의 깊이가 절반도 안 보임')
    hist, edge = np.histogram(h[seen & road_area], bins=np.arange(-30, 60, 1.0))
    top = int(np.argmax(np.convolve(hist, np.ones(3), 'same')))                       # 가장 넓은 면이 도로
    near = seen & road_area & (np.abs(h - edge[top] - 0.5) <= c['flat_mm'])
    road = float(np.median(h[near]))
    if not c['road_range_mm'][0] <= road <= c['road_range_mm'][1]:
        raise PlaceError(f"도로 높이가 이상함 (블록 면보다 {road:+.1f} mm, 정상 {c['road_range_mm']})")
    half_u, half_v = c['size_mm'][kind][0] / 2, c['size_mm'][kind][1] / 2
    end, gap = g['open_mm'] / 2 + f['thick_mm'] + c['margin_mm'], c['margin_mm']

    def solid(m):
        """한두 점 튀는 것만 뺀 물건 자리 (한 변 3 mm 이상)."""
        return cv2.morphologyEx((seen & m).astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)) > 0

    def empty(bad, *window):
        """창 안에 물건이 하나도 없고 깊이가 거의 다 보임."""
        return (_ratio(bad, *window) == 0) & (_ratio(seen, *window) >= c['min_seen'])
    flat = empty(solid(np.abs(h - road) > c['flat_mm']) | ~road_area, half_u + gap, -half_v - gap, half_v + gap)
    high, fu = solid(h > road + c['finger_max_mm']), f['half_u_mm'] + gap
    sides = empty(high, fu, half_v, end) & empty(high, fu, -end, -half_v)
    clear = _ratio(solid(h > road + c['tall_mm']), body_u, -body_v, body_v) == 0
    good = road_area & flat & sides & clear
    if not good.any():
        why = '블록이 들어갈 평평한 곳이 없음' if not flat.any() else '손가락이 내려갈 곳이 없음' if not (flat & sides).any() else '높은 물건이 그리퍼에 걸림'
        raise PlaceError(f'도로에 빈 자리가 없음: {why}{_biggest(high & road_area, h - road, X, Y)}')
    cost = np.where(good, np.abs(X - near_x) + 2.0 * np.abs(Y - (y0 + y1) / 2), np.inf)
    p, r = np.unravel_index(int(np.argmin(cost)), cost.shape)
    own = h[max(0, int(p - half_u)):int(p + half_u), max(0, int(r - half_v)):int(r + half_v)]
    return {'xy': [round(float(X[p, r]), 1), round(float(Y[p, r]), 1)], 'road_mm': round(float(np.nanmedian(own)), 2), 'free': int(good.sum())}


def plan_place(depths, K, T, frame, plan, top_ref, top_T, cfg, level):
    """plan: repair_lift.plan_lift 결과, top_ref·top_T: 인도 사진의 기준면과 카메라 자세. find_spot 결과에 놓을 높이를 더해 돌려준다."""
    spot, c = find_spot(depths, K, T, frame, plan['kind'], plan['xy'][0], cfg, level), cfg['place']
    p, dev, t = np.array([*plan['touch_xy'], 1.0]), plan['dev_mm'], plan['touch_cell']
    top = float((np.asarray(top_ref) - usual_face(top_T, level)) @ p) + dev[t]              # 손끝을 댈 블록의 윗면
    spot['road_from_top_mm'] = round(spot['road_mm'] - top, 2)
    spot['tcp_from_grip_mm'] = round(spot['road_mm'] - top + c['block_mm'] + dev[t] - min(dev.values()), 2)     # 가장 낮은 블록의 바닥이 닿는 높이
    ox, oy = cfg['pose']['offset_xy']
    spot['xy'] = [round(spot['xy'][0] + ox, 1), round(spot['xy'][1] + oy, 1)]
    return spot


def put_on_road(robot, hand, spot, z_grip, o, cfg, log):
    """쥔 블록을 도로에 내려놓는다. 그리퍼를 열기 전에 이상하면 옮길 높이로 올라와 PlaceError (블록은 쥔 채)."""
    c, m, g = cfg['place'], cfg['move'], cfg['grip']
    fast, slow = (m['vel'], m['acc']), (m['slow_vel'], m['slow_acc'])
    (x, y), z = spot['xy'], z_grip + spot['tcp_from_grip_mm']
    robot.movel([x, y, m['travel_z'], *o], *fast)
    stay = bool(c.get('stay'))                              # 닿으면 올라갔다 오지 않고 그 자리에서 바로 놓음 (12-28 사용자, take_three)
    ws = getattr(robot, 'ws', None)                         # 3장 옮기기의 로봇에는 작업 한계가 없음
    floor = ws.z_range[0] if ws else -math.inf
    low = max(z - c['below_mm'], floor) if z > floor else z - c['below_mm']      # 12-30 14:02 실제: 놓을 높이 4.9 는 괜찮은데 살펴볼 끝(-3.1)이 한계(-3)를 0.1 넘어 거절됐음
    q = robot.probe_z(x, y, z + c['above_mm'], low, o, dict(cfg['check'], stay=True) if stay else cfg['check'])
    log.info(f'도로에 내리기: {q.reason}' + (f', Z {q.z:.2f} (예상 {z:.2f})' if q.z is not None else f' (예상 {z:.2f})'))
    if not q.ok or q.z is None or abs(q.z - z) > c['touch_tol_mm']:
        robot.movel([x, y, m['travel_z'], *o], *fast)
        raise PlaceError(f'도로에 닿은 높이가 이상함 ({q.reason}' + (f', 예상보다 {q.z - z:+.1f} mm' if q.z is not None else '') + ')')
    if not stay:
        robot.movel([x, y, q.z, *o], *slow)
    w = hand.open(g['open_mm'])
    robot.movel([x, y, q.z + c['above_mm'], *o], *slow)
    robot.movel([x, y, m['travel_z'], *o], *fast)
    return {'place_xy': [x, y], 'place_z': round(q.z, 2), 'place_over_mm': round(q.z - z, 2), 'release_width': round(w, 1), 'done': True}


def placed_height(depths, K, T, frame, spot, level):
    """놓은 뒤 사진에서, 놓은 자리의 높이 - 놓기 전 도로 높이. 못 재면 None."""
    a, (dx, dy) = math.radians(frame.yaw_deg), (spot['xy'][k] - frame.origin_xy[k] for k in (0, 1))
    u, v = dx * math.cos(a) + dy * math.sin(a), -dx * math.sin(a) + dy * math.cos(a)
    h = height_map(depths, K, T, frame, usual_face(T, level), (int(u) - 8, int(u) + 8, int(v) - 8, int(v) + 8), 0.0)
    return None if h is None or not np.isfinite(h).any() else round(float(np.nanmedian(h)) - spot['road_mm'], 1)
