"""HMI 계획 -> 블록 자리 (ROS 의존 없음, BASE mm·도)."""
import math

import numpy as np

# HMI 패턴 번호 (jhk B, D). 끝줄은 항상 가로: 세로로 끝나면 12번이 X 649 라 팔이 다 펴짐 (가로 끝줄은 621).
# 2 = 12-24 chan (사용자 "1차 때 놓던 방식 패턴 2로"): 세로 12(C) → 가로 3장씩 4줄 (협동1 block_place_rows)
CODES = {"1": "VVVHHHVVVHHH", "2": "H" * 12, "3": "HHHVVVVVVHHH"}
SHORT_OK = 2.0                  # 패턴 2: 카메라로 잰 인도가 블록 길이 300 mm 보다 이만큼 짧아도 잰 오차로 보고 틈 0 으로 놓음 [mm]
L, W = 75.0, 24.0
GAP, MIN_GAP = 0.9, 0.3       # 블록 사이 틈. 길이가 모자라면 X 방향 틈을 고르게 줄임
YAW = 0.2                       # 인도 벽이 BASE X 와 이루는 각. 12-24 다시 잼: 아래쪽 0.15 (손끝이 멈춘 자리 X 420~620, 사진도 0.13), 위쪽 0.3 (경계석 두 줄).
#                                 전 1.2 (12-23) 로는 블록이 벽과 1° 틀어지고 벽 자리가 인도 양 끝에서 2 mm 넘게 틀렸음
# 인도마다: x 안쪽 벽 X, mid 폭의 가운데 선이 지나는 점, view 맵을 찍는 TCP X·Y. 아래쪽은 2026-12-23 사진 2장으로 자갈 높이에서 잼
# 12-24: mid 를 그날 잰 가운데 선으로 옮김 (전 154.2, -115.9 는 늘 1.4, 3.3 mm 틀렸음). 블록이 놓여 있어 못 잴 때 이 값을 그대로 쓰므로 맞아야 함
BEDS = {"upper": {"x": (355.0, 655.5), "mid": (417.8, 152.8), "view": (539.0, 73.0)},
        "lower": {"x": (357.5, 658.9), "mid": (510.0, -119.2), "view": (539.0, -206.0)}}
NAMES = {"upper": "위쪽 인도", "lower": "아래쪽 인도"}
HELD_BIAS_V = 1.2               # 세로는 따로 (2026-12-24 세로 3장: 쥔 사진 1.95, 0.25, 1.95 / 놓인 자리 +2.3, -1.0, +0.3)
HELD_BIAS = 4.75                # 쥔 블록 사진에서 늘 더 크게 나오는 치우침 [mm] (2026-12-24 가로 2장: 쥔 사진 3.1, 1.8 / 실제 놓인 자리 -1.7, -2.9)
HALF_WIDTH = 38.9               # 아래쪽 인도 폭의 절반


def areas(plan):
    a = plan.get("area", "upper")
    return ["upper", "lower"] if a == "both" else [a]


def cell_order(rows, cols, n_areas=1):
    """놓는 순서 -> HMI 칸 번호 (paving_hmi protocol.install_order 와 같음)."""
    return [a * rows * cols + r * cols + c for a in range(n_areas) for r in range(rows) for c in range(cols - 1, -1, -1)]


def pattern_code(plan, area="upper"):
    """계획에서 그 인도의 코드. 받을 수 없으면 ValueError(이유)."""
    if area not in BEDS:
        raise ValueError(f"모르는 설치 구역입니다 ({area})")
    p = (plan.get("patterns") or {}).get(area) or {"id": plan.get("pattern")}
    pid, sent = str(p.get("id")), p.get("code") or ""
    if pid not in CODES and pid != "custom":
        raise ValueError(f"{NAMES[area]} 패턴 {pid} 은(는) 없습니다 ({', '.join(CODES)} 중에서 고르세요)")
    code = CODES.get(pid) or sent
    if sent and sent != code:
        raise ValueError(f"{NAMES[area]} 패턴 {pid} 의 순서가 HMI 와 다릅니다. HMI 를 새로 빌드하세요")
    n = plan.get("rows", 4) * plan.get("cols", 3)
    if len(code) != n:
        raise ValueError(f"{NAMES[area]} 패턴 블록 수가 {len(code)}개입니다 ({n}개여야 함)")
    if not code.endswith("HHH"):
        raise ValueError(f"{NAMES[area]} 패턴은 가로 3장으로 끝나야 합니다 (끝에 세로로 놓으면 팔이 다 펴짐)")
    layout(code, area)
    return code


def layout(code, area="upper", bed_x=None, max_gap=GAP):
    """[{"x", "y", "angle", "dir", "area", "unit"}] 로봇 쪽부터. unit: 세로 1장 또는 가로 3장 묶음 번호."""
    bed_x, mid = bed_x or BEDS[area]["x"], BEDS[area]["mid"]
    if "H" in code.replace("HHH", "") or set(code) - {"V", "H"}:
        raise ValueError("패턴은 V 와 HHH 의 조합이어야 합니다")
    n_v, n_h = code.count("V"), code.count("H") // 3
    gap = min(max_gap, (bed_x[1] - bed_x[0] - n_v * W - n_h * L) / (n_v + n_h + 1))
    # 12-24 chan (사용자 "패턴 2만 틈 0 허용"): 가로 12 는 300 mm 라 잰 인도(위 300.5, 아래 301.4)에 틈 0.1~0.28 mm.
    #   1차처럼 틈 없이 놓고 옆으로 밀어 붙임. 다른 패턴은 최소 틈 그대로
    if code == CODES["2"] and gap < 0 and gap * (n_v + n_h + 1) >= -SHORT_OK:
        gap = 0.0
    if gap < (0.0 if code == CODES["2"] else MIN_GAP):
        raise ValueError(f"인도 길이가 모자랍니다 (블록 {n_v * W + n_h * L:.0f} mm, 인도 {bed_x[1] - bed_x[0]:.1f} mm)")
    t, x, i, out = math.radians(YAW), bed_x[0] + gap, 0, []

    def add(cx, off, d, row=0):
        y = mid[1] + (cx - mid[0]) * math.tan(t)
        out.append({"x": cx - off * math.sin(t), "y": y + off * math.cos(t), "angle": YAW + (90 if d == "V" else 0), "dir": d,
                    "area": area, "unit": unit, "row": row})

    unit = 0
    while i < len(code):
        if code[i] == "V":
            add(x + W / 2, 0.0, "V")
            x, i = x + W + gap, i + 1
        else:
            for k in (1, 0, -1):
                add(x + L / 2, k * (W + GAP), "H", 1 - k)
            x, i = x + L + gap, i + 3
        unit += 1
    for b in out:
        b["last"] = b["unit"] == unit - 1
    return out


def filled(occ):
    """앞에서부터 이어서 찬 자리 수. 중간에 빈 곳이 있는데 뒤가 찼으면 None (순서대로 놓인 것이 아님)."""
    n = next((i for i, o in enumerate(occ) if not o), len(occ))
    return None if any(occ[n:]) else n


def _inside(P, valid, b):
    """그 자리 안쪽 점들의 높이."""
    dx, dy = P[..., 0] - b["x"], P[..., 1] - b["y"]
    a = math.radians(b["angle"])
    u, v = dx * math.cos(a) + dy * math.sin(a), -dx * math.sin(a) + dy * math.cos(a)
    return P[..., 2][valid & (abs(u) < L / 2 - 6) & (abs(v) < W / 2 - 5)]


def occupied(P, valid, b, gravel):
    """그 자리에 이미 블록이 있으면 True, 깊이가 모자라면 None. P: 화소마다 BASE 좌표 (H, W, 3)."""
    z = _inside(P, valid, b)
    return None if len(z) < 100 else bool((z > gravel + 8).mean() > 0.15)


# 자갈보다 높은 양 [mm]: 가운데값, 높은 쪽(95 %). 실제 놓인 블록은 12.6 이상, 13.6 이상. 12-28 솟은 자갈은 4.1, 9.1
HEAP_MID, HEAP_TOP, BLOCK_MID = 7.0, 11.0, 10.5


def heap(P, valid, b, gravel):
    """occupied 인 자리가 블록인지 솟은 자갈인지: ("block" | "gravel" | "unsure", 가운데값, 높은 쪽)."""
    mid, top_ = (float(q) for q in np.percentile(_inside(P, valid, b) - gravel, [50, 95]))
    return "gravel" if mid < HEAP_MID and top_ < HEAP_TOP else "block" if mid >= BLOCK_MID else "unsure", mid, top_


def top(P, valid, b):
    """그 자리 가운데의 윗면 높이 (중간값)."""
    m = valid & (np.hypot(P[..., 0] - b["x"], P[..., 1] - b["y"]) < 8)
    return float(np.median(P[..., 2][m]))


def measure_bed_x(bgr, K, T, gravel):
    """인도 양 끝 벽의 안쪽 X. 벽과 자갈이 만나는 선을 자갈 높이에서 잰다 (벽 윗면에서 재면 4~5 mm 좁게 나옴)."""
    import cv2
    lab = cv2.GaussianBlur(cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB), (5, 5), 0)

    def edge(xs, y):
        q = []
        for k in range(-3, 4):
            c = (np.stack([xs, np.full(len(xs), y + k), np.full(len(xs), gravel)], 1) - T[:3, 3]) @ T[:3, :3]
            m = [(K[i, i] * c[:, i] / c[:, 2] + K[i, 2]).astype(np.float32)[None] for i in (0, 1)]
            q.append(cv2.remap(lab, m[0], m[1], 1)[0][:, 2].astype(float))
        q = np.median(q, 0)
        if np.percentile(q, 92) - np.median(q[:20]) < 25:       # 벽과 자갈의 색 차이가 없음 (블록이 놓였거나 가림)
            return np.nan
        return xs[np.nonzero(q > (np.median(q[:20]) + np.percentile(q, 92)) / 2)[0][0]]

    a = [edge(np.arange(340, 375, .25), y) for y in (170, 160, 150, 140, 135)]
    b = [edge(np.arange(670, 640, -.25), y) for y in (188, 182, 176, 170, 164)]
    if np.isnan(a).sum() > 2 or np.isnan(b).sum() > 2:
        return None
    return float(np.nanmedian(a)), float(np.nanmedian(b))


CURB_LEAN_MAX = 14.0             # 이보다 더 기울면 경계석(자갈보다 9~11 mm 위)에 걸친 정도가 아님 [mm]
CURB_LEAN, CURB_LEAN_W = 4.0, 6.0      # 경계석에 걸친 것으로 볼 양 끝 높이 차 [mm]: 긴 쪽(실제 걸침 6.6, 정상 9장 1.5 이하), 짧은 쪽(정상 3.1 이하)


def on_curb(P, valid, b, gravel):
    """블록 한쪽 끝이 경계석에 걸쳤으면 그쪽 ("+Y" | "-Y" | "+X" | "-X"), 아니면 None. 윗면의 기울기로 봄."""
    x, y = b.get("at") or (b["x"], b["y"])
    t = math.radians(YAW)
    dx, dy = P[..., 0] - x, P[..., 1] - y
    u, v = dx * math.cos(t) + dy * math.sin(t), dy * math.cos(t) - dx * math.sin(t)
    hu, hv = (L / 2, W / 2) if b["dir"] == "H" else (W / 2, L / 2)
    m = valid & (abs(u) < hu - 7.5 + 3.5 * (hu < 20)) & (abs(v) < hv - 7.5 + 3.5 * (hv < 20)) & (abs(P[..., 2] - gravel - 15.8) < 12)
    if m.sum() < 200:
        return None
    a = np.c_[u[m], v[m], np.ones(m.sum())]
    su, sv, _ = np.linalg.lstsq(a, P[..., 2][m] - gravel, rcond=None)[0]
    lean_u, lean_v = su * 2 * hu, sv * 2 * hv
    if max(abs(lean_u), abs(lean_v)) > CURB_LEAN_MAX:
        return None
    if abs(lean_v) > (CURB_LEAN if hv > 20 else CURB_LEAN_W):
        s = "+Y" if lean_v > 0 else "-Y"
        if b["dir"] == "V" or b["cell"] == (1 if lean_v > 0 else 3):        # 가로는 그 벽 옆 칸일 때만
            return s
    if abs(lean_u) > (CURB_LEAN if hu > 20 else CURB_LEAN_W):
        if (lean_u > 0 and b["last"]) or (lean_u < 0 and b["unit"] == 0):
            return "+X" if lean_u > 0 else "-X"
    return None


def outside_clear(P, valid, b, side, wall, gravel):
    """경계석 바깥에서 안으로 밀 때 손이 들어갈 자리가 비었는지. 손끝 좌우 35, 벽에서 바깥으로 14~65 mm 의 높이를 봄
    (2026-12-24: 아래쪽 인도 -Y 쪽 X 480~530 에 자갈보다 54~103 mm 높은 장비). 잘 안 보이면 막힌 것으로 봄."""
    x, y = b.get("at") or (b["x"], b["y"])
    i, s = "XY".index(side[1]), 1 if side[0] == "+" else -1
    out, along = s * (P[..., i] - wall), P[..., 1 - i] - (y, x)[i == 1]
    m = (out > 14) & (out < 65) & (abs(along) < 35)
    z = P[..., 2][m & valid]
    return bool(m.sum() and len(z) > 0.6 * m.sum() and np.percentile(z, 98) < gravel + 18)


def lying_high(P, valid, b, gravel, up):
    """높지만 서 있는 것이 아니라 누운 채 떠 있는지 (2026-12-24 실제: 12번이 자갈 위 20.8 mm 로 누워 있는데 "섬" 으로 봄).
    누우면 폭 24.5, 서면 15 이므로 가운데에서 양옆 8.5~10.5 mm 가 둘 다 높으면 누운 것. 선 블록 높이(24.5)에 가까우면 아니라고 봄 (사람이 확인)."""
    x, y = b.get("at") or (b["x"], b["y"])
    t = math.radians(YAW + (90 if b["dir"] == "V" else 0))
    dx, dy = P[..., 0] - x, P[..., 1] - y
    v = dy * math.cos(t) - dx * math.sin(t)
    m = valid & (abs(dx * math.cos(t) + dy * math.sin(t)) < L / 2 - 8)
    sides = [P[..., 2][m & (s * v > 8.5) & (s * v < 10.5)] - gravel for s in (1, -1)]
    return up < 23 and all(len(z) > 30 and np.median(z) > up - 7 for z in sides)


SEEN_MAX = 8.0      # 깊이에서 찾은 블록 가운데가 계산한 자리에서 이보다 멀면 잘못 찾은 것으로 보고 안 씀 [mm]


def seen(P, valid, b):
    """놓인 가로 블록 b 의 가운데를 깊이에서 찾은 옆면(높이가 윗면의 절반으로 떨어지는 곳)으로 고친 것 (걸침 확인용 사본). 옆이 자갈이 아니거나 못 찾으면 b 그대로.
    (2026-12-28 실제: 평평한 아래쪽 6번, 12번을 "걸침-Y" 로 봄. 깊이 속 블록이 계산보다 약 3 mm 벽 쪽이라 모서리까지 잼.
    색으로 찾은 옆면은 깊이와 약 3 mm 어긋나 12번을 못 거름 -> 기울기를 재는 깊이에서 가운데도 찾음)"""
    if b["dir"] != "H":
        return b
    x, y = b.get("at") or (b["x"], b["y"])
    s, t = -b.get("pack", 1), math.radians(YAW)                 # s: 다음 블록이 놓일 쪽
    dx, dy = P[..., 0] - x, P[..., 1] - y
    v = s * (dy * math.cos(t) - dx * math.sin(t))
    m = valid & (abs(dx * math.cos(t) + dy * math.sin(t)) < L / 2 - 7.5) & (v > 2) & (v < 22)
    v, z = v[m], P[..., 2][m]
    at = np.arange(3.0, 21.0, 0.5)
    z = np.array([np.median(z[abs(v - a) < 0.75]) if (abs(v - a) < 0.75).sum() >= 15 else np.nan for a in at]) - b["gravel"]
    z -= np.nanmax(np.r_[z[:10], 8.0]) / 2                       # 안쪽 윗면 높이의 절반 (기울면 안쪽이 낮아지므로 8 로 고정하면 가운데가 밀림)
    k = next((i for i in range(1, len(at)) if z[i - 1] > 0 >= z[i]), None)
    if k is None:
        return b
    off = s * (at[k - 1] + 0.5 * z[k - 1] / (z[k - 1] - z[k]) - 12.25)
    return b if abs(off) > SEEN_MAX else dict(b, at=(x, y + off))


def upset(P, valid, placed, gravel):
    """놓인 블록 중 제대로 누워 있지 않은 것 [(번호, "섬" | "빠짐" | "기욺")]. 윗면 자리의 높이가 정상(자갈 + 15.8)에서 5 mm 넘게 벗어난 점이 30 % 를 넘으면
    서 있거나(폭 24.5), 기울었거나, 없는 것. 잘 안 보이면 판단하지 않음."""
    bad = []
    for i, b in enumerate(placed):
        t = math.radians(YAW + (90 if b["dir"] == "V" else 0))
        dx, dy = P[..., 0] - b["x"], P[..., 1] - b["y"]
        m = valid & (abs(dx * math.cos(t) + dy * math.sin(t)) < L / 2 - 8) & (abs(dy * math.cos(t) - dx * math.sin(t)) < W / 2 - 5)
        z = P[..., 2][m]
        if len(z) > 200 and np.mean(abs(z - gravel - 15.8) < 5) < 0.7:
            up, wide = float(np.median(z)) - gravel, float(np.percentile(z, 85) - np.percentile(z, 15))
            kind = "빠짐" if up < 8 else "섬" if up > 20 and wide < 6 and not lying_high(P, valid, b, gravel, up) else "기욺"
            side = on_curb(P, valid, b, gravel) if kind == "기욺" else None
            bad.append((i, f"걸침{side}" if side else kind))
        else:
            side = on_curb(P, valid, b, gravel)
            if side:
                bad.append((i, f"걸침{side}"))
    return bad


def held_offset(bgr, K, g2c, d, b):
    """쥔 블록의 가운데가 손에서 +Y (놓는 자세의 BASE) 로 벗어난 거리 [mm]. 못 재면 None. 적재대를 보는 자세에서 찍은 사진에
    쥔 블록의 +Y 쪽 아래 모서리가 검은 도로 위로 보임. b: 손(TCP)에서 블록 바닥까지 위로 [mm].
    손 가까이는 카메라-손 보정이 어긋나 늘 같은 만큼 크게 나오므로 HELD_BIAS 를 뺌."""
    import cv2
    C, half = np.linalg.inv(g2c), 12.25 if d == "H" else L / 2
    lab = cv2.cvtColor(cv2.GaussianBlur(bgr, (3, 3), 0), cv2.COLOR_BGR2LAB).astype(np.float32)[..., 0]
    ys, got = np.arange(-9, 9.05, .1), []
    for x in (range(-26, 27, 4) if d == "H" else range(-7, 8, 2)):
        c = np.stack([np.full(len(ys), float(x)), half + ys, np.full(len(ys), -b)], 1) @ C[:3, :3].T + C[:3, 3]
        u, v = ((K[i, i] * c[:, i] / c[:, 2] + K[i, 2]).astype(np.float32)[None] for i in (0, 1))
        if u.min() < 1 or v.min() < 1 or u.max() > bgr.shape[1] - 2 or v.max() > bgr.shape[0] - 2:
            continue
        i, step = step_at(-cv2.remap(lab, u, v, 1)[0])          # 밝은 나무 -> 어두운 도로
        if step > 25 and 5 < i < len(ys) - 5:
            got.append(ys[i])
    if len(got) < 5 or np.std(got) > 0.6:
        return None
    return float(np.median(got)) - (HELD_BIAS if d == "H" else HELD_BIAS_V)


def step_at(q):
    """q 가 낮은 값에서 높은 값으로 바뀌는 칸 번호와 바뀐 크기 (계단을 하나 놓았을 때 가장 잘 맞는 곳)."""
    n, k = len(q), np.arange(1, len(q))
    s, total = np.cumsum(q)[:-1], q.sum()
    lo, hi = s / k, (total - s) / (n - k)
    i = int(np.argmax(np.where(hi > lo, k * (n - k) * (hi - lo) ** 2, -1.0)))
    return i + 1, float(hi[i] - lo[i])


def measure_front(bgr, K, T, x, y, d, gravel, reach=9.0):
    """앞 블록 뒷면(+X 쪽)의 X (y 에서). 나무(옅은 색)에서 자갈(진한 노랑)로 바뀌는 곳을 x ± reach 에서 찾음. 못 찾으면 None.
    d: 놓을 블록 방향. 세로는 폭 전체에서 가장 튀어나온 곳, 가로는 그 칸 앞만 봄.
    깊이로 재면 모서리가 뭉개져 최대 4 mm 틀리고, 색으로는 1 mm 안 (2026-12-23 사진의 실제 블록 9개)."""
    import cv2
    lab = cv2.GaussianBlur(cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB), (5, 5), 0)
    # 카메라가 뒷면보다 +X 에 있으면 옆면까지 보이므로 자갈과 만나는 아래쪽 모서리, 아니면 윗면 모서리가 경계로 보임
    z = gravel if T[0, 3] > x else gravel + 15.8
    ax, t, got = np.arange(-reach, reach, .1), math.tan(math.radians(YAW)), []
    for band in ((-27, 0, 27) if d == "V" else (0,)):
        e = []
        for dy in range(band - 7, band + 8, 2):
            xs = x - dy * t + ax
            c = (np.stack([xs, np.full(len(xs), y + dy), np.full(len(xs), z)], 1) - T[:3, 3]) @ T[:3, :3]
            u, v = ((K[i, i] * c[:, i] / c[:, 2] + K[i, 2]).astype(np.float32)[None] for i in (0, 1))
            if u.min() < 1 or v.min() < 1 or u.max() > bgr.shape[1] - 2 or v.max() > bgr.shape[0] - 2:
                continue
            i, step = step_at(cv2.remap(lab, u, v, 1)[0][:, 2].astype(float))
            if step >= 25 and 10 < i < len(ax) - 10:
                e.append(x + ax[i])
        if len(e) < 5 or np.percentile(e, 80) - np.percentile(e, 20) > 1.5:
            return None
        got.append(float(np.median(e)))
    return max(got)


def measure_side(bgr, K, T, x, y, gravel, reach=9.0, side=-1):
    """가로 블록의 -Y 쪽 (side=1 이면 +Y 쪽) 옆면 Y (가운데 x 에서). 나무에서 자갈로 바뀌는 곳을 y ± reach 에서 찾음. 못 찾으면 None."""
    import cv2
    got = [q for _, q in side_points(bgr, K, T, x, y, gravel, reach, side)]
    if len(got) < 8 or np.percentile(got, 80) - np.percentile(got, 20) > 2.5:
        return None
    return float(np.median(got))


def side_angle(bgr, K, T, x, y, gravel, side=-1):
    """가로 블록 옆면이 벽과 이루는 각 [deg] (measure_side 와 같은 경계). 못 재면 None. (12-24: 가운데를 밀다가 10번이 2° 돌아갔는데 모르고 11번을 넣음)"""
    p = np.array(side_points(bgr, K, T, x, y, gravel, 9.0, side))
    if len(p) < 8:
        return None
    keep = np.ones(len(p), bool)
    for _ in range(3):                                          # 자갈 알 때문에 튀는 점은 빼고 다시
        k = np.polyfit(p[keep, 0], p[keep, 1], 1)
        keep = np.abs(p[:, 1] - np.polyval(k, p[:, 0])) < 0.8
        if keep.sum() < 8 or np.ptp(p[keep, 0]) < 32:
            return None
    return math.degrees(math.atan(k[0]))


def side_points(bgr, K, T, x, y, gravel, reach, side):
    """가로 블록 옆면 경계: (가운데에서 X 로 떨어진 거리, 벽 방향으로 편 Y) 목록."""
    import cv2
    lab = cv2.GaussianBlur(cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB), (5, 5), 0)
    z = gravel if side * (T[1, 3] - y) > 0 else gravel + 15.8   # 카메라가 옆면 쪽이면 옆면까지 보이므로 아래 모서리
    ay, t, got = side * np.arange(-reach, reach, .1), math.tan(math.radians(YAW)), []
    for dx in range(-28, 29, 4):
        ys = y + dx * t + ay
        c = (np.stack([np.full(len(ys), x + dx), ys, np.full(len(ys), z)], 1) - T[:3, 3]) @ T[:3, :3]
        u, v = ((K[i, i] * c[:, i] / c[:, 2] + K[i, 2]).astype(np.float32)[None] for i in (0, 1))
        if u.min() < 1 or v.min() < 1 or u.max() > bgr.shape[1] - 2 or v.max() > bgr.shape[0] - 2:
            continue
        i, step = step_at(cv2.remap(lab, u, v, 1)[0][:, 2].astype(float))
        if step >= 25 and 10 < i < len(ay) - 10:
            got.append((dx, y + ay[i]))
    return got


GAP_FAR = 3.2       # 사진에서 나무 끝이 벽에서 이보다 멀면 띠가 안 보여도 빈틈 [mm]


def end_short(bgr, K, T, job):
    """놓인 블록의 벽 쪽(pack) 끝이 벽에 붙였을 때 자리(fy)보다 모자란 거리 [mm] (음수: 더 나감). 못 재면 None.
    2026-12-24 실제: side_gap 은 1.2~1.9 mm 떨어진 1·2번을 0.0~0.3 으로 재서 안 밀었음. 밀어 붙인 세로 블록은 이 값이 -0.1~0.2 (7번 중 6번)."""
    import cv2
    s, half, t = job["pack"], (37.5 if job["dir"] == "V" else 12.25), math.tan(math.radians(YAW))
    a, C, got = np.arange(-7.0, 9.0, .1), np.linalg.inv(T), []          # 나무 끝에서: 안쪽 -, 바깥 +
    lab = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB).astype(np.float32)
    for dx in np.arange(-9, 9.1, 1.5) if job["dir"] == "V" else np.arange(-28, 28.1, 4):
        c = np.stack([np.full(len(a), job["fx"] + dx), job["fy"] + s * (half + a) + dx * t, np.full(len(a), job["gravel"] + 15.8)], 1) @ C[:3, :3].T + C[:3, 3]
        u, v = ((K[i, i] * c[:, i] / c[:, 2] + K[i, 2]).astype(np.float32)[None] for i in (0, 1))
        if u.min() < 1 or v.min() < 1 or u.max() > bgr.shape[1] - 2 or v.max() > bgr.shape[0] - 2:
            continue
        m = cv2.remap(lab, u, v, 1)[0]
        q = np.linalg.norm((m - np.median(m[:25], 0)) * [.6, 1, 1], axis=1) > 22       # 나무색에서 벗어난 첫 자리
        k = np.nonzero(q[:-2] & q[1:-1] & q[2:])[0]
        if len(k):
            got.append(a[k[0]])
    return None if len(got) < 5 else -float(np.median(got))


def side_gap(bgr, K, T, job, wall=None):
    """놓인 블록과 맞추는 쪽(pack) 벽·옆 블록 사이의 빈틈 [mm]. 못 재면 None (12-24 사용자: 빈틈이 있을 때만 밀기).
    나무 끝 바로 밖의 어두운 띠의 폭. 띠 = 나무와 바깥 것 중 어두운 쪽 밝기의 절반보다 어두움 (12-24 실제: 떨어진 블록 0.36~0.45, 붙은 블록 0.56~0.8).
    wall: 벽 안쪽 면의 Y (블록 가운데 x 에서). 넓은 빈틈은 자갈이 보여 밝으므로, 벽에서 GAP_FAR 넘게 떨어진 것도 빈틈으로 봄
    (사진이 1° 쯤 틀어져 벽까지의 거리만으로는 2 mm 까지 틀림)."""
    import cv2
    x, y = job.get("at") or (job["x"], job["y"])
    s, half, t, r = job["pack"], (37.5 if job["dir"] == "V" else 12.25), math.tan(math.radians(YAW)), 6
    a = np.arange(-9.0, 11.0, 1 / r)                            # 나무 끝에서: 안쪽 - , 바깥 +
    dark, away = [], []
    for dx in np.arange(-8, 8.1, 2) if job["dir"] == "V" else np.arange(-28, 28.1, 2):
        X = np.add.outer(np.full(len(a), x + dx), np.linspace(-.5, .5, 5))
        Y = (y + s * (half + a))[:, None] + (X - x) * t
        c = (np.stack([X, Y, np.full(X.shape, job["gravel"] + 15.8)], -1) - T[:3, 3]) @ T[:3, :3]
        u, v = ((K[i, i] * c[..., i] / c[..., 2] + K[i, 2]).astype(np.float32) for i in (0, 1))
        if u.min() < 1 or v.min() < 1 or u.max() > bgr.shape[1] - 2 or v.max() > bgr.shape[0] - 2:
            continue
        p = cv2.remap(bgr, u, v, 1)
        b = p.max(2).mean(1).astype(float)
        dark.append((b[:-5 * r] < .5 * min(np.median(b[:3 * r]), np.median(b[-5 * r:]))).sum() / r)
        lab = cv2.cvtColor(p, cv2.COLOR_BGR2LAB).astype(float).mean(1)
        q = np.linalg.norm((lab - np.median(lab[:3 * r], 0)) * [.6, 1, 1], axis=1) > 22
        k = np.nonzero(q[:-2] & q[1:-1] & q[2:])[0]
        if wall is not None and len(k):
            away.append(s * (wall - y) - half - a[k[0]])
    if len(dark) < 5:
        return None
    gap = float(np.percentile(dark, 75))                        # 한쪽만 벌어진 쐐기꼴도 봄
    if len(away) >= 5 and np.median(away) > GAP_FAR:
        gap = max(gap, float(np.median(away)))
    return gap if gap < 8 else None


def measure_lower(bgr, K, T, gravel):
    """아래쪽 인도: ((왼쪽 X, 오른쪽 X), +Y 벽 [(x, y)], -Y 벽 [(x, y)]). 벽마다 색이 달라서 벽 색 -> 자갈 색의 중간을 찾고,
    자갈과 비슷한 노란 벽(색 차이 60 미만)은 버린다. 못 찾으면 None."""
    import cv2
    lab = cv2.GaussianBlur(cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB), (5, 5), 0)

    def edge(ax, across, along):
        q = []
        for k in range(-4, 5):
            P = np.full((len(ax), 3), float(gravel))
            P[:, along], P[:, 1 - along] = ax, across + k
            c = (P - T[:3, 3]) @ T[:3, :3]
            m = [(K[i, i] * c[:, i] / c[:, 2] + K[i, 2]).astype(np.float32)[None] for i in (0, 1)]
            q.append(cv2.remap(lab, m[0], m[1], 1)[0].astype(float))
        q = np.median(q, 0)
        a, w = np.median(q[:16], 0), np.median(q[-40:], 0) - np.median(q[:16], 0)
        if np.linalg.norm(w) < 60:
            return None
        return float(ax[np.nonzero((q - a) @ w / (w @ w) > .5)[0][0]])

    t, mid = math.tan(math.radians(YAW)), BEDS["lower"]["mid"]
    left = [e + (y - mid[1]) * t for y in (-148, -150, -152) if (e := edge(np.arange(347, 372, .25), y, 0))]
    right = [e + (y - mid[1]) * t for y in (-88, -97, -110, -125, -135, -145) if (e := edge(np.arange(674, 648, -.25), y, 0))]
    hi = [(x, e) for x in range(370, 650, 10) if (e := edge(np.arange(-66, -92, -.25), x, 1))]
    lo = [(x, e) for x in range(370, 650, 10) if (e := edge(np.arange(-167, -143, .25), x, 1))]
    if len(left) < 2 or len(right) < 3 or len(hi) < 6 or len(lo) < 6:
        return None
    return (float(np.median(left)), float(np.percentile(right, 20))), hi, lo


def center_lower(blocks, hi, lo):
    """폭이 좁아서(약 77 mm) 자리마다 양쪽 벽의 가운데로 Y 를 맞춤 (최대 1.5 mm). 반환: 벽이 기준선에서 벗어난 정도 [mm]."""
    t, mid = math.tan(math.radians(YAW)), BEDS["lower"]["mid"]
    line = lambda x: mid[1] + (x - mid[0]) * t
    for u in {b["unit"] for b in blocks}:
        g = [b for b in blocks if b["unit"] == u]
        xc, half = sum(b["x"] for b in g) / len(g), (W if g[0]["dir"] == "V" else L) / 2 + 8
        a = [y - line(x) for x, y in hi if abs(x - xc) < half]
        c = [y - line(x) for x, y in lo if abs(x - xc) < half]
        if a and c:
            for b in g:
                b["y"] += float(np.clip((min(a) + max(c)) / 2, -1.5, 1.5))
    return max(abs(float(np.median([y - line(x) for x, y in hi])) - HALF_WIDTH),
               abs(float(np.median([y - line(x) for x, y in lo])) + HALF_WIDTH))
