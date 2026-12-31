"""놓을 칸의 땅이 솟았거나 파였는지 보고, 그 자리만 스크래퍼로 고를 쓸기를 정한다 (05-8, 2026-12-24 사용자). ROS 의존 없음.

높이 지도의 칸, 모래 계산, 로봇 자세 변환은 paving_flatten (영광) 것을 그대로 쓴다.
인도 좌표 u: 로봇 쪽 벽에서 길이 방향, v: -Y 쪽 벽에서 폭 방향 [mm]. 높이는 모두 카메라로 잰 값.
가로 블록 자리는 가로(길이 방향)로, 세로 블록 자리는 세로(폭 방향)로 쓴다. 세로 칸이 통째로 파이거나 솟으면 세로로는
옮겨 올 자갈이 길 위에 없으므로, 그때만 가로로 끌어온다.
"""
import math
import os

import numpy as np
from paving_flatten import gripper, sand_sim as sim
from paving_flatten.site import Area
from scipy.ndimage import distance_transform_edt, uniform_filter

from . import plan as PL

HALF = {"V": (12.25, 37.5), "H": (37.5, 12.25)}         # 블록의 (u, v) 반 크기
OFF_MAX = 2.5           # 칸의 평균 높이가 설계보다 이만큼 넘게 높거나 낮으면 고름
TILT_MAX = 3.5          # 칸의 양 끝 높이가 이만큼 넘게 다르면 고름 (블록이 기욺)
HOLE_MAX = 2.5          # 칸 안에서 10 mm 크기로 이만큼 넘게 패인 자국도 메움 (12-24 사용자). 평범한 자갈은 대부분 2 안쪽, 손으로 판 곳은 4 안팎
RIM_MAX, RIM_GOAL = 3.5, 2.0            # 경계석 옆이 가운데보다 이만큼 넘게 높으면 고름, 쓸기 시작하면 이 안에 들 때까지 (12-28 사용자: 경계석 쪽에 돌이 쌓였는데 합격).
#                                         12-24 실제 지도: 고르게 편 뒤 0.4~2.0, 쌓인 채 4~6
RIM = (6.0, 12.0)       # 경계석 옆으로 볼 띠: 지도 끝에서 이만큼. 더 가까우면 깊이가 번져 평평해도 2~5 mm 높게 나옴
FAKE = 40.0             # 땅 지도에서 가운데 높이와 이보다 더 다르면 카메라가 잘못 잰 점 [mm] (블록 +15, 경계석 약 +12)
RIM_COST = 1.5          # 쓸기를 고를 때 띠의 무게
RIM_GAIN = 0.3          # 나란히 둔 쓸기로 이만큼은 나아져야 그것을 씀 (아니면 다른 방향도 비교)
CLEAR = 5.0             # 날과 벽 사이. 지도 폭 80 은 실제 안쪽 폭 77.8 보다 넓으므로 실제로는 약 4
BLOCK_CLEAR = 6.0       # 날과 놓인 블록 사이 (우리 코드가 직접 쓸 때)
PATCH_CLEAR = 3.0       # v2 메꾸기 때. 12-30 사용자: 6 이면 블록 바로 뒤 자갈이 안 긁혀 +2~4 mm 남음
V2_CLEAR = 2.4          # v2 가 블록에서 띄우는 거리 (paving_flatten robot.json clear)
DIG = 1.3               # 날이 제 높이보다 더 깊이 파는 양. 12-24 16:28 실제 마지막 줄에서 잰 값 1.2~1.5 (2.2 로는 첫 쓸기가 헛돎). 쓸 때마다 다시 맞춤 (learn)
GOAL = (1.5, 2.0, 2.0)  # 쓸기 시작하면 (높이, 양 끝 차이, 자국)이 이 안에 들 때까지 (12-24 사용자 "만족할 때까지 계속")
SHIFT_MAX = 3.0         # 자갈이 남거나 모자라면 목표 높이를 설계에서 이만큼까지 옮겨 우선 평평하게
LOWEST, HIGHEST = 19.0, 34.0            # 날 높이의 한계. 바닥 돌기 윗면이 16
PUSH_MAX = 15.0         # 한 번에 미는 자갈의 상한 [mL]
PICK = (573.37, -222.26, 55.83, 170.50, 179.01, 82.20)     # 받침에 꽂힌 스크래퍼를 쥐는 자세. 2026-12-24 오전 실제 쓸기 4번에서 읽은 값. 받침을 옮기면 다시 잴 것
PICK_LOWER, HIGH_GRIP = 1.0, (21.6, 24.5)      # 이 폭이면 손잡이 홈 위쪽을 문 것 -> 이만큼 낮춰 한 번 더 (12-30 실제 22.1~22.6 을 10번)
HELD, HELD_TOL = 19.6, 2.0              # 스크래퍼를 쥔 손끝 폭
HELD_RANGE = (17.5, 20.8)               # 켤 때 그리퍼가 이 폭이면 스크래퍼를 쥔 채 꺼졌던 것 (실제 18.3~19.6. 세로 블록은 23~24)
FORCE = 30.0            # 쓸거나 내려가다 힘이 이만큼 변하면 멈춤 [N]
CARRY = 182.0           # 스크래퍼를 들고 다니는 높이
TRIES = 10              # 한 자리에서 쓰는 횟수의 상한
STUCK = 3               # 이만큼 이어서 나아지지 않으면 그만
BLADE_SIDE = (-1.2, -3.9)               # 쥔 날끝이 그리퍼 기준점에서 벗어난 양 (공구 x, y). 2026-12-24 오전에 사진으로 잼
N = np.array(sim.SHAPE) * sim.CELL

# 다짐판 (ycs tamp_flat, 신유찬. 12-24 사용자: 쓸기는 어느 정도만 하고 두드려 마무리)
PATCH_SHIFT = 2.0       # v2 메꾸기의 목표를 남은 곳 평균에 맞출 때 설계에서 이만큼까지만 (OFF_MAX 안쪽이라 우리 검사와 안 어긋남)
SWEEPS = 3              # 다질 자리가 있으면 한 번에 이만큼까지만 쓸고 다짐
ROUNDS = 2              # 쓸기 + 다지기를 되풀이하는 횟수
PLATE = 70.0            # 판의 길이 방향 크기 (폭 방향 76, 인도 안쪽 78~80)
PLATE_CLEAR = 3.0       # 판 끝과 끝 벽(경계석) 사이
PLATE_CLEAR_BLOCK = 4.0 # 판 끝과 놓인 블록 사이. 블록은 닿으면 밀려나므로 벽보다 넉넉히 (12-24 실제로 건드림)
PLATE_STEP = 57.0       # 다지는 자리 사이 간격의 상한
PLATE_PICK = (289.03, -214.61, 41.26, 6.92, -179.05, 8.25)     # 거치대의 손잡이를 쥐는 자세 (12-15 교시를 TCP 228 로 옮긴 값). 12-24 depth: 손잡이 X 272~297, Y -204~-231, 윗면 73
# 다짐판을 놓는 자세 = 집은 자리·각도 그대로, 높이만 1.5 위. 12-31: 1.0 위는 바닥에 눌린 채 벌려 밀림. 4 위에서 각도 0.9도, X 0.8 mm 다르게 놓으니
# (사용자가 로봇을 세워 둔 자리) 14:17 사진에서 판이 거치대에 안 들어가고 약 15도 기울어 걸침
PLATE_PUT = (*PLATE_PICK[:2], PLATE_PICK[2] + 1.5, *PLATE_PICK[3:])
PLATE_OPEN = 60.0       # 집고 놓을 때 벌리는 폭
PLATE_HELD = (8.0, 50.0)                # 쥐었을 때 손끝 폭 (손잡이 폭은 안 재 봄. 비면 0~2)
PLATE_TCP = 35.0        # 판 바닥이 카메라 높이 h 에 닿을 때 TCP Z = h + 이 값 (ycs: 바닥 -25.5 에서 TCP 57.7, 그 바닥은 카메라로 약 22.7)
PLATE_ORI = (0.0, 180.0, 0.0)
# 판 가운데를 댈 Y: 부분 보수(paving_inspect tamp_flat.yaml areas)와 같은 값. 사진으로 잰 가운데는 같은 자리도 2 mm 씩 흔들리고
# 로봇과 1.4 mm 어긋나 아래쪽에서 경계석에 걸렸음 (12-29 사용자 "다지는 것도 보수와 같이")
PLATE_Y = {"upper": 153.11, "lower": -118.15}
CAM_DY = 1.4               # 카메라가 본 Y + 이 값 = 로봇 Y (repair_scrap.yaml pose.offset_xy)
PLATE_Y_WARN = 2.0         # 사진과 이보다 다르면 로그로 알림 (repair_tamp.yaml y_tol_mm)
TAPS, TAP_LIFT, TAP_DEPTH, TAP_VEL, TAP_ACC = 5, 10.0, 3.0, 50.0, 1000.0      # 유찬 tamp_flat.yaml 값 그대로 (12-24 사용자)
# 12-24 X 620 에서 강성 10000 으로 3.6 mm 눌려(약 36 N) 2번 관절 20.12 Nm -> 충돌 감지로 안전 정지. 20 Nm / 0.62 m = 32 N 이 한계
TAP_STIFF, TAP_ABORT = 10000, 30.0      # 강성은 유찬 값 [N/m]. 멈춤은 80 대신 30 N: X 620 에서는 약 32 N 이면 안전 정지. 안 걸린 자리의 최대가 28 N
TAP_EASE = 1.0          # 그 힘을 넘으면 다음부터 이만큼 덜 내려가서 횟수를 채움 (12-24 사용자 "5번을 두드려야")
PROBE_STIFF, PROBE_FROM = 200.0, 25.0   # 모래 높이를 잴 때 Z 강성 [N/m]·시작 높이 (ycs probe 값). 12-24 2000 으로 재다가 재는 동안 1~2 mm 눌렀음
PLATE_HIGH, PLATE_LOW = 2.0, 10.0        # 예상보다 이만큼 위에서 닿으면 경계석·블록에 걸친 것 (제대로 닿은 8번은 -1.5 ~ +1.7), 이만큼 아래까지 찾음
#                                          2.5 -> 2.0: 12-29 14:39 마지막 줄에서 +2.4 를 통과시켜 걸친 채 두드림 (최대 5 N)
PLATE_SHIFT = ((0.0, 0.0), (0.0, 1.2), (0.0, -1.2), (0.0, 2.4), (0.0, -2.4), (1.5, 0.0), (-1.5, 0.0), (1.5, 1.2), (-1.5, 1.2), (1.5, -1.2), (-1.5, -1.2))
#                                          걸치면 들었다가 (앞뒤, 옆) 으로 옮겨 다시 [mm]. 옆은 판 76, 안쪽 약 78 이라 한쪽 1 mm 뿐, 앞뒤는 벽 3, 블록 4 mm 여유
PLATE_GRIP = (17.0, 20.5)                # 똑바로 쥐었을 때 손끝 폭 (12-22~29 에 18.6~18.8. 22.2, 22.4 는 비뚤게 쥔 것)
PLATE_HIGH_WHOLE = 1.2                   # 쓸고 난 인도 전체를 다질 때. 정상은 -0.9 ~ +0.5, 경계석을 두드린 것은 +1.9 (12-29)
PLATE_SOFT_Y = 500.0                     # 내려가고 두드리는 동안 폭 방향 강성 [N/m]. 옆이 경계석에 스치면 밀려나 가운데로 들어가게
TAP_WHOLE = 1.5         # 인도 전체를 다질 때: 닿은 높이에서 이만큼 아래까지 (강성 10000 이라 약 15 N. 3 mm 는 30 N 이라 먼 쪽에서 안전 정지에 걸림)
# 인도 전체를 다질 때 양 끝 자리: 홈 안에서 X 로 살살 밀어 끝 경계석을 찾고 거기에 붙여 두드림 (12-30 사용자). None 이면 전처럼 벽에서 3~4 mm 띄운 채
#   up_mm 땅에서 든 높이 (경계석은 땅 위 약 9 라 홈에서 안 빠짐), push_n 이만큼 막히면 경계석, off_mm 닿은 뒤 떼는 거리
END_TOUCH = {"up_mm": 3.0, "reach_mm": 8.0, "vel": 3.0, "push_n": 4.0, "stiffness": [2000, 500, 3000, 200, 200, 200], "off_mm": 0.5}
EDGE_STEP = 58.0        # 카메라로 붙여 다질 때 (ycs plate_cover) 자리 사이 간격의 상한. 벽 틈 0.5 로 양 끝에 붙여도 5자리
TAMP_FROM = -1.0        # 설계보다 이보다 낮은 칸이 있으면 안 다짐 (다지면 1 mm 쯤 더 내려감)
MARK = os.path.expanduser("~/.ros/paving_tamper_in_hand")      # 다짐판을 쥐고 있는 동안만 있는 파일 (껐다 켜도 스크래퍼와 헷갈리지 않게)


def tamp_spots(bed, jobs, front_x):
    """다짐판 가운데를 댈 자리 [(X, Y)]. front_x: 사진으로 잰 놓인 블록 뒷면 (없으면 벽) X. 판이 안 들어가면 []."""
    lo, hi = front_x + PLATE / 2 + PLATE_CLEAR_BLOCK, bed["x"][1] - PLATE / 2 - PLATE_CLEAR
    if hi < lo:
        return []
    end = min(hi, max(lo, max(j["fx"] + HALF[j["dir"]][0] for j in jobs) + 2.0 - PLATE / 2))
    if end - lo <= 10.0:                # 자리가 빠듯하면 (마지막 줄) 블록과 벽 사이 가운데 한 번
        lo = end = (lo + end) / 2
    n = math.ceil((end - lo) / PLATE_STEP - 1e-9) + 1 if end - lo > 1.0 else 1
    return [(x, PLATE_Y[jobs[0]["area"]]) for x in np.linspace(lo, end, n).tolist()]


def plate_method(log):
    """다짐판을 대는 방법 (부분 보수와 같은 plate_edge.yaml): ("touch", 값) 살살 대 보고 맞춤 / ("camera", 값) ycs / ("fixed", None) 정해 둔 자리에서 한 번."""
    try:
        import yaml
        from ament_index_python.packages import get_package_share_directory
        with open(os.path.join(get_package_share_directory("paving_inspect"), "config", "plate_edge.yaml"), encoding="utf-8") as f:
            c = yaml.safe_load(f)
        return c["method"], {"touch": c.get("touch"), "camera": c}.get(c["method"])
    except Exception as e:                                      # noqa: BLE001
        log.warn(f"plate_edge.yaml 을 못 읽음 ({e!r}) -> 다짐은 정해 둔 자리에서")
        return "fixed", None


def edge_spots(bed, area, gap):
    """벽 양 끝까지 붙여 다질 자리 [(X, Y)] (인도 전체, 12-30 ycs). gap: 벽과 남길 틈. 끝은 카메라로 다시 맞춘다."""
    lo, hi = bed["x"][0] + PLATE / 2 + gap, bed["x"][1] - PLATE / 2 - gap
    return [(x, PLATE_Y[area]) for x in np.linspace(lo, hi, math.ceil((hi - lo) / EDGE_STEP - 1e-9) + 1).tolist()]


def tap_low(hit, sand, gravel):
    """두드릴 때 내려갈 TCP Z. 모래 높이에서 TAP_DEPTH 아래까지, 설계 바닥보다는 더 안 내려감. 누를 것이 없으면 None.
    hit: 판이 닿아 멈춘 Z (재면서 이미 1~2 mm 눌려 있음), sand: 카메라로 잰 모래 높이의 TCP Z, gravel: 설계 바닥 (카메라 높이).
    12-24 실제: 닿은 Z - 3 은 모래에서 4.5 mm 아래라 두 번 다 첫 타격에 안전 정지. 땅은 TCP 57.5 (설계 바닥) 근처부터 딱딱함"""
    low = max(max(hit, sand) - TAP_DEPTH, gravel + PLATE_TCP)
    return low if low <= hit - 0.3 else None


def area_of(bed):
    """놓을 자리 계산에 쓰는 인도(cells.bed) -> 쓸기 계산의 구역. 가운데를 맞춘다."""
    x = (bed["x"][0] + bed["x"][1]) / 2
    return Area(float(N[0]), float(N[1]), (x, bed["mid"][1] + (x - bed["mid"][0]) * math.tan(math.radians(PL.YAW))), PL.YAW)


def height_map(P, valid, area):
    """화소마다 BASE 좌표 P 에서 2 mm 칸의 높이 (중간값). 빈 칸은 가까운 칸 값. 너무 많이 비면 None."""
    q = area.to_local(P[valid].reshape(-1, 3))
    i, j = (np.floor(q[:, k] / sim.CELL).astype(int) for k in (0, 1))
    m = (i >= 0) & (i < sim.SHAPE[0]) & (j >= 0) & (j < sim.SHAPE[1])
    if m.any():                                                 # 자갈·블록·경계석일 수 없는 높이는 버림 (12-28 18:19: 경계석 빛 반사로 +228 mm 인 점이 평평한 7번 칸을 "31 mm 쌓임"으로 만듦)
        m &= np.abs(q[:, 2] - np.median(q[m, 2])) < FAKE
    k, h = i[m] * sim.SHAPE[1] + j[m], q[m, 2]
    o = np.lexsort((h, k))
    k, h = k[o], h[o]
    n = np.bincount(k, minlength=sim.SHAPE[0] * sim.SHAPE[1])
    z = np.full(len(n), np.nan)
    first = np.cumsum(n) - n
    ok = n >= 2
    z[ok] = h[first[ok] + n[ok] // 2]
    z = z.reshape(sim.SHAPE)
    if np.isnan(z).mean() > 0.25:
        return None
    near = distance_transform_edt(np.isnan(z), return_distances=False, return_indices=True)
    return z[tuple(near)]


def spot(area, job):
    """그 칸 블록의 가운데 (u, v)."""
    return area.to_local(np.array([[job["fx"], job["fy"], 0.0]]))[0, :2]


def box(u0, u1, v0, v1):
    """그 네모 안에 가운데가 드는 칸."""
    u, v = ((np.arange(n) + 0.5) * sim.CELL for n in sim.SHAPE)
    return np.ix_((u > u0) & (u < u1), (v > v0) & (v < v1))


def cell_box(area, job, inset=6.0):
    """inset: 가장자리에서 빼는 폭. 벽·옆 블록과 만나는 곳은 깊이가 번져 5 mm 까지 높게 나옴."""
    (u, v), (a, b) = spot(area, job), HALF[job["dir"]]
    return box(u - a + inset, u + a - inset, v - b + inset, v + b - inset)


def check(z, area, job):
    """칸 하나의 땅: off 설계보다 높은 양, tilt 양 끝 높이 차이, hole 가장 깊은 작은 자국, bad 고치기 전에는 놓으면 안 되는지, dent 자국만 있는지."""
    h = z[cell_box(area, job)]
    ends = [abs(np.median(q[:max(len(q) // 3, 1)]) - np.median(q[-max(len(q) // 3, 1):])) for q in (h, h.T)]
    off, tilt = float(np.median(h)) - job["gravel"], float(max(ends))
    hole = float(np.median(h) - uniform_filter(z, 5, mode="nearest")[cell_box(area, job)].min())
    side = rim(z, area, job)
    bad = abs(off) > OFF_MAX or tilt > TILT_MAX or side > RIM_MAX
    return {"off": off, "tilt": tilt, "hole": hole, "rim": side, "bad": bad, "dent": not bad and hole > HOLE_MAX}


def rim_bands(area, job):
    """그 칸이 닿는 경계석 옆 띠 (폭 방향 칸 범위). 가로 블록 가운데 칸은 없음."""
    v, half = spot(area, job)[1], HALF[job["dir"]][1]
    a, b = (int(q / sim.CELL) for q in RIM)
    return [s for s, near in ((slice(a, b), v - half < RIM[1]), (slice(sim.SHAPE[1] - b, sim.SHAPE[1] - a), v + half > N[1] - RIM[1])) if near]


def rim(z, area, job):
    """경계석 옆 띠가 같은 자리의 가운데보다 높은 양 [mm] (경계석을 따라 약 24 mm 씩 평균 낸 것 중 가장 높은 곳). 닿는 경계석이 없으면 0."""
    u, half = spot(area, job)[0], HALF[job["dir"]][0]
    rows = box(u - half, u + half, 0, N[1])[0].ravel()
    parts = np.array_split(rows, max(round(len(rows) * sim.CELL / 24), 1))
    return max([0.0] + [float(z[p, s].mean() - np.median(z[p, 8:-8])) for s in rim_bands(area, job) for p in parts])


def ahead(z, area, rest):
    """이 칸들 다음이 마지막 줄이고 거기 자갈이 솟았으면 그 칸들, 아니면 []. 마지막 줄 차례에는 앞은 블록, 뒤는 벽이라 남는 자갈이
    갈 데가 없으므로, 앞쪽이 비어 있을 때 함께 넓게 폄 (12-28 실제 21 mL: 차례에 쓸면 5번에도 불합격, 미리 펴면 1~2번에 합격. 계산)."""
    return list(rest) if 0 < len(rest) <= 3 and any(check(z, area, j)["off"] > OFF_MAX for j in rest) else []


def amount(z, area, jobs):
    """그 칸들을 설계 높이로 만들려면 더 넣어야 하는 자갈 [mL]. 음수면 걷어 낼 양."""
    return sum(float((j["gravel"] - z[cell_box(area, j, 0.0)]).sum()) for j in jobs) * sim.CELL ** 2 / 1000


def score(got):
    """목표에서 벗어난 정도의 합. 0 이면 만족. got: check 결과들."""
    return sum(max(abs(c["off"]) - GOAL[0], 0) + max(c["tilt"] - GOAL[1], 0) + max(c["hole"] - GOAL[2], 0) + max(c["rim"] - RIM_GOAL, 0) for c in got)


def region(area, jobs, front):
    """고를 자리의 u 범위."""
    u, half = [spot(area, j)[0] for j in jobs], HALF[jobs[0]["dir"]][0]
    return max(front, min(u) - half), min(N[0], max(u) + half)


def rect(area, u0, u1, width):
    """길이 방향 u0~u1 의 네모 (BASE 의 가운데·길이·폭·각도)."""
    x, y = area.to_base(np.array([[(u0 + u1) / 2, N[1] / 2]]))[0][:2]
    return {"center": [round(float(x), 2), round(float(y), 2)], "length": round(float(u1 - u0), 2), "width": width, "yaw": area.yaw}


def row_area(area, jobs, back):
    """이번에 놓을 줄의 네모. 여기가 합격이면 v2 는 나머지가 남아도 끝냄 (12-30). 24 mm 네모로 판정할 수 있게 뒤로 조금 넓힘."""
    lo, hi = region(area, jobs, back)
    hi = min(max(hi, lo + 36.0), float(N[0]))
    return rect(area, min(lo, hi - 36.0), hi, float(N[1]))


def patch_area(z, area, jobs, back):
    """v2 에 줄 (고를 네모, 피할 블록 네모들, 우리 사진에서의 목표 높이). back: 놓인 블록 뒷면 u (없으면 0). 네모는 BASE 의 가운데·길이·폭·각도."""
    keep = back + PATCH_CLEAR - V2_CLEAR if back > 0 else 0.0   # v2 는 블록에서 2.4 만 띄우므로, PATCH_CLEAR 가 되게 넓혀 알림
    lo, hi = max(back, keep), float(N[0])                       # 12-30 사용자: 놓을 줄만이 아니라 블록 안 놓은 곳 전체 (줄만 고르면 남는 자갈이 옆에 쌓임)
    # v2 가 받는 가장 좁은 영역이 24 mm. 마지막 줄은 블록 쪽으로 넓힘 (exclude 가 덮어 쓸지는 않음)
    lo = min(lo, hi - 26.0)
    g = jobs[0]["gravel"]                                       # 자갈을 밖으로 버릴 데가 없으므로 남은 곳의 평균에 맞춤
    goal = g + float(np.clip(z[box(lo, hi, 2, N[1] - 2)].mean() - g, -PATCH_SHIFT, PATCH_SHIFT))
    return rect(area, lo, hi, float(N[1])), [rect(area, -10.0, keep, 100.0)] if back > 0 else [], goal


def target(z, area, jobs, front):
    """맞출 높이. 설계 높이가 기본이고, 뒤가 막힌 자리에서 자갈이 남거나 모자라면 그 자리의 평균 (그래야 깎아서 메울 수 있음)."""
    g, (lo, hi) = jobs[0]["gravel"], region(area, jobs, front)
    if N[0] - hi > 40:                                          # 뒤에 빈 자리가 있으면 남는 것을 밀어 내거나 끌어올 수 있음
        return g
    return g + float(np.clip(z[box(lo, hi, 2, N[1] - 2)].mean() - g, -SHIFT_MAX, SHIFT_MAX))


def plan(z, area, jobs, front, rng, dig=DIG):
    """다음 쓸기 하나. 길이·폭 방향을 모두 비교해 더 나은 쪽 (12-24 yg-gulbi flatten-repair 의 choose).
    반환: (act 8개 값 또는 None, 예상 지도)."""
    d, (lo, hi) = jobs[0]["dir"], region(area, jobs, front)
    tight = N[0] - hi <= 40 and hi - lo < 100                   # 앞은 블록, 뒤는 벽: 가로로는 20~30 mm 밖에 못 움직임
    if any(rim(z, area, j) > RIM_MAX for j in jobs):            # 경계석 옆에 쌓임: 날을 경계석과 나란히 두고 끌어내는 쓸기부터 (12-28 사용자 "곧게")
        act, out, gain = search(z, area, jobs, front, rng, "R", dig)
        if act is not None and gain > RIM_GAIN:
            return act, out
    way = d + "X" if tight else "VH"
    act, out, _ = search(z, area, jobs, front, rng, way, dig)
    if act is None:                                             # 높은 곳을 깎으면 경계석 옆에 조금 쌓이는 쓸기뿐일 때: 일단 깎고, 쌓인 것은 다음에 걷어 냄
        act, out, _ = search(z, area, jobs, front, rng, way, dig, side_cost=0.0)
    return act, out


def search(z, area, jobs, front, rng, way, dig, n=600, side_cost=None):
    """jobs: 이어서 놓을 같은 방향의 칸들 (땅을 고를 자리). front: 이미 놓인 블록의 뒷면 u (없으면 0).
    way: 쓰는 방향. "H" 길이 방향, "V" 폭 방향, "X" 비스듬히 아무 쪽이나. 여러 글자면 모두. 반환: (act, 예상 지도, 나아지는 정도)."""
    g, t = jobs[0]["gravel"], target(z, area, jobs, front)
    p = sim.Params(clear=CLEAR, dig=dig)
    before, z = z, z.copy()
    z[box(-1, front + 1, -1, 999)] = t                          # 놓인 블록 자리는 계산에서 뺌 (날도 안 들어감)
    walls = np.full(4, g + 9.5)
    lo, hi = region(area, jobs, front)
    want, rest = np.zeros(sim.SHAPE, bool), np.zeros(sim.SHAPE, bool)
    want[box(lo, hi, 2, N[1] - 2)] = True
    rest[box(hi, N[0], 2, N[1] - 2)] = True                     # 뒤쪽 빈 자리: 너무 망가뜨리지 않게만 봄
    want_w = want / want.sum() + (0.25 * rest / rest.sum() if rest.any() else 0.0)
    boxes = [cell_box(area, j) for j in jobs]
    r0, r1 = int(lo / sim.CELL), max(int(hi / sim.CELL), int(lo / sim.CELL) + 1)
    sides = {(s.start, s.stop) for j in jobs for s in rim_bands(area, j)}

    def cost(q):
        e = uniform_filter(q - t, (1,) * (q.ndim - 2) + (5, 5), mode="nearest")      # 10 mm 폭으로 고른 높이
        dent = sum(np.maximum(b.mean((-2, -1)) - b.min((-2, -1)) - 1.0, 0) for b in (e[(..., *k)] for k in boxes))       # 작은 자국은 평균에 묻히므로 따로
        pile = sum(np.sqrt((np.maximum(uniform_filter(q[..., r0:r1, s0:s1].mean(-1) - t, (0,) * (q.ndim - 2) + (12,), mode="nearest") - 1.0, 0) ** 2).mean(-1))
                   for s0, s1 in sides)                         # 경계석 옆에 쌓인 것. 폭이 좁아 평균에 묻히므로 따로
        return np.sqrt((e ** 2 * want_w).sum((-2, -1))) + 0.3 * dent + (RIM_COST if side_cost is None else side_cost) * pile

    piled = [s for s in sorted(sides) if max(before[p, s[0]:s[1]].mean() - np.median(before[p, 8:-8])
                                             for p in np.array_split(np.arange(r0, r1), max(round((r1 - r0) * sim.CELL / 24), 1)) if len(p)) > RIM_GOAL]

    def tries(k, w):
        a = np.zeros((k, 8))
        if w == "R":                                            # 돌이 쌓인 경계석 바로 옆에서 시작해 안으로만 끌어냄. 날은 경계석과 나란히
            if not piled:
                return a[:0]
            low = np.array([s[0] * sim.CELL < N[1] / 2 for s in piled])[rng.integers(len(piled), size=k)]
            edge, pull = CLEAR + p.half_thick + 0.1 + rng.uniform(0, 1.5, k), rng.uniform(15, 60, k)
            a[:, 4] = 90.0
            a[:, 0] = a[:, 2] = rng.uniform(lo, min(hi + 40, N[0]), k)
            a[:, 1], a[:, 3] = np.where(low, edge, N[1] - edge), np.where(low, edge + pull, N[1] - edge - pull)
        elif w == "H":                                          # 날을 비스듬히 두고 길이 방향으로
            a[:, 4] = rng.choice([-1, 1], k) * rng.uniform(27, 40, k)
            a[:, 0], a[:, 2] = rng.uniform(lo, min(hi + 90, N[0]), (2, k))
            a[:, 1] = a[:, 3] = N[1] / 2 + rng.uniform(-6, 6, k)
        elif w == "V":                                          # 날을 길이 방향으로 두고 폭 방향으로
            a[:, 4] = 90 + rng.uniform(-4, 4, k)
            a[:, 0] = a[:, 2] = rng.uniform(lo, min(hi + 40, N[0]), k)
            a[:, 1], a[:, 3] = rng.uniform(0, N[1], (2, k))
        else:
            a[:, 4] = rng.choice([-1, 1], k) * rng.uniform(25, 70, k)
            a[:, 0], a[:, 2] = rng.uniform(lo, min(hi + 20, N[0]), (2, k))
            a[:, 1], a[:, 3] = rng.uniform(0, N[1], (2, k))
        a[:, 5] = a[:, 6] = t + dig + rng.uniform(-2.0, 1.5, k)
        return a

    def around(near, k):
        a = near + rng.normal(size=(k, 8)) * [8, 4, 8, 4, 0, .5, 0, 0]
        if near[1] == near[3]:
            a[:, 3] = a[:, 1]
        if near[0] == near[2]:
            a[:, 2] = a[:, 0]
        a[:, 6] = a[:, 5]
        return a

    def fit(a):
        """벽과 놓인 블록을 피하게 옮기고, 안 되는 것은 뺌."""
        q = np.radians(a[:, 4])
        half = p.blade / 2 * np.abs(np.sin(q)) + p.half_thick * np.abs(np.cos(q))
        a = sim.limit(a, p=p)
        if front > 0:
            for i in (0, 2):
                a[:, i] = np.maximum(a[:, i], front + BLOCK_CLEAR + half)
        same = np.abs(sim.limit(a, p=p) - a).max(1) < 0.01
        far = np.hypot(a[:, 2] - a[:, 0], a[:, 3] - a[:, 1])
        return a[same & sim.fits(a, p=p) & (far > 12) & (a[:, 5] >= LOWEST) & (a[:, 5] <= HIGHEST)]

    def rate(a):
        out, push = sim.sweep(z, a, p)
        return np.where(push <= PUSH_MAX, cost(out), np.inf)

    bed = sim.Bed(z, walls, p)
    a = np.concatenate([fit(tries(n, w)) for w in way])
    if not len(a):
        return None, before, 0.0
    c = rate(a)
    for near in a[np.argsort(c)[:6]]:
        b = fit(around(near, 40))
        if way == "R" and len(b):                               # 다듬으면서도 안쪽으로만
            b = b[(np.sign(b[:, 3] - b[:, 1]) == np.sign(near[3] - near[1])) & (abs(b[:, 1] - near[1]) < 3)]
        if len(b):
            a, c = np.concatenate([a, b]), np.concatenate([c, rate(b)])
    top = [i for i in np.argsort(c)[:5] if np.isfinite(c[i])]
    if not top:
        return None, before, 0.0
    best = [bed.push(a[i]).z for i in top]
    k = int(np.argmin([cost(q) for q in best]))
    gain = float(cost(z) - cost(best[k]))
    if gain < 0.1:                                              # 더 쓸어도 거의 안 나아짐
        return None, before, gain
    return a[top[k]], best[k], gain


def learn(before, after, act, front, dig):
    """방금 쓴 앞뒤 사진으로 날이 실제로 판 깊이를 다시 맞춤. 덜 팠으면 작아져서 다음 날이 더 내려감. 바뀐 것이 없으면 0 쪽으로."""
    m = np.zeros(sim.SHAPE, bool)
    m[box(front + 3, N[0], 2, N[1] - 2)] = True
    z = before.copy()
    z[box(-1, front + 1, -1, 999)] = float(np.median(before[m]))
    walls = np.full(4, float(np.median(before[m])) + 9.5)
    digs = np.arange(0.0, 3.6, 0.5)
    miss = [np.abs(sim.Bed(z, walls, sim.Params(clear=CLEAR, dig=float(k))).push(act).z - after)[m].mean() for k in digs]
    new = float(digs[int(np.argmin(miss))])
    return float(np.clip((new + dig) / 2 if abs(new - dig) < 1 else new, 0.0, 3.5))


def poses(act, area):
    """쓸기 하나의 시작·끝 그리퍼 자세 posx (TCP GripperDA_v1)."""
    return gripper.from_stroke(act, area, side=BLADE_SIDE)
