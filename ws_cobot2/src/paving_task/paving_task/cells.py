"""블록 놓을 자리 (block_place_stock.py 의 ROW1·ROW4·AREA_DY 고정 좌표를 대신함). ROS 의존 없음.

1차에서 티칭한 값은 '벽에서 얼마나 떨어진 곳에 놓고 민다'는 거리로만 쓰고, 벽 자체는 카메라로 잰 값을 쓴다.
u: 로봇 쪽 벽에서 먼 쪽으로, v: 인도 가운데 선에서 +Y 쪽으로 [mm]. BASE 로 바꿀 때 인도가 틀어진 각(YAW)만큼 돌림.
"""
import math

import numpy as np

from paving_task.plan import BEDS, CODES, GAP, HALF_WIDTH, YAW, L, W, layout

PITCH = {"H": 76.0, "V": 24.7}      # 밀어 붙인 블록이 차지하는 길이 (1차 로그: 24.7)
HALF = {"H": L / 2, "V": W / 2}
GAP_X = 22.9                        # 앞 블록·벽에서 이만큼 떨어뜨려 놓고 민다 (1차 1줄: 415.0 - 37.5 - 354.6)
GAP_LINE = 0.5                      # 줄 사이 목표 틈. 0.9 면 끝 벽까지 0.8 mm 만 남아 마지막 줄이 빠듯함 (실제 틈은 붙일 때 닿는 곳에서 정해짐)
LAST_GAP_X = 11.0                   # 마지막 줄: 먼 쪽 벽에 걸쳐 놓고 민다 (1차 4줄: 약 10)
FAR_CLEAR = 2.0                     # 마지막이 아니면 먼 쪽 벽에 걸치지 않게 남기는 거리
WALL_TO_1, WALL_TO_2 = 18.82, 43.5  # 가로 1·2번: +Y 벽에서 놓는 자리까지 (1차 193.96 - 175.14, - 150.46)
USUAL_1, PITCH_Y = 12.32, 24.7      # 다 밀린 뒤 1번 가운데까지의 거리, 칸 간격
PACK_SHIFT = 1.5                    # 가로 줄 전체를 가운데에서 맞추는 벽 쪽으로 옮기는 거리 (벽 옆 블록과 벽 사이 약 0.25 mm 남음)
PACK_SHIFT_V = 1.2                  # 세로 블록은 벽까지 1.4 mm
PACK_ROOM = 2.0                     # 벽 옆 칸을 놓을 때 그 자리에서 더 띄우는 거리
GRAVEL = 23.2                       # 자갈 윗면 Z (카메라, 2026-12-23)
PLACE_FROM_GRAVEL = -15.7           # PLACE_Z = 자갈 + 이 값. 보통 PLACE_Z 보다 약 6 mm 위에서 닿음 (1차 로그 +3~+8.4)


def bed(area, x=None, shift=0.0, gravel=GRAVEL):
    """인도 하나의 위치. x: 양 끝 벽 안쪽 X (가운데 선에서), shift: 가운데 선이 기준에서 +Y 로 옮겨진 거리."""
    return {"area": area, "x": tuple(x or BEDS[area]["x"]), "mid": (BEDS[area]["mid"][0], BEDS[area]["mid"][1] + shift),
            "gravel": gravel, "place_z": gravel + PLACE_FROM_GRAVEL}


def to_base(b, u, v):
    t = math.radians(YAW)
    x = b["x"][0] + u * math.cos(t)
    y = b["mid"][1] + (x - b["mid"][0]) * math.tan(t)
    return x - v * math.sin(t), y + v * math.cos(t)


def put_order(jobs):
    """놓는 순서 (칸 번호 목록, 0부터). 아래쪽 인도의 가로 줄은 -Y 벽 쪽(6번)부터 거꾸로 6 -> 5 -> 4 (12-24 사용자: 4번부터 놓으면 줄이 안 맞음)."""
    return sorted(range(len(jobs)), key=lambda k: (jobs[k]["area"] != jobs[0]["area"], jobs[k]["unit"],
                                                  jobs[k]["cell"] * (-1 if jobs[k].get("pack") == -1 else 1)))


def cells(code, b, old_way=False):
    """칸 번호대로 목록 (놓는 순서는 put_order). pack: 맞추는 쪽 벽 (위쪽 인도 +1: +Y, 아래쪽 -1: -Y), nth: 그 벽에서 몇 번째 칸 (0~2, 세로는 2). x, y: 블록을 놓을 자리(가운데). side: 내려갈 때 Y 로 비킬 거리 (가로 2·3번은 앞서 놓은 +Y 쪽 블록에서).
    far_x: 그 칸 앞의 먼 쪽 벽 X. rest, rows_left: 이 줄부터 끝까지 블록 길이의 합과 줄 수. found: 앞 블록을 사진으로 재서 x 를 고쳤는지.
    tight: 줄 사이에 남는 틈이 없어 (패턴 2) 한 장마다 뒤에서 밀어 붙여야 함.
    old_way: 1차 방식 자리 (멀리 놓고 밀어 붙임)."""
    if old_way:
        return old_cells(code, b)
    shift = b["mid"][1] - BEDS[b["area"]]["mid"][1]
    out, got = [], layout(code, b["area"], b["x"], GAP_LINE)
    sizes = {c["unit"]: 2 * HALF[c["dir"]] for c in got}
    for c in got:
        x, y, row = c["x"], c["y"] + shift, c["row"]
        pack = -1 if b["area"] == "lower" else 1                # 도로 반대쪽 벽에 맞춤 (12-24 사용자: 아래쪽 -Y, 위쪽 +Y)
        if c["dir"] == "H":
            w = row if pack > 0 else 2 - row                    # 맞추는 벽에서 몇 번째 칸
            side = -pack * (0.0, 3.0, 1.2)[w]
            fy = y + pack * PACK_SHIFT                          # 벽에 붙인 자리 (칸 간격 24.9 = 실제 폭 24.5 + 0.4)
            y = fy - pack * (PACK_ROOM if w == 0 else 0.0)      # 벽 옆 칸은 경계석에 안 걸치게 떨어뜨려 놓고, 누른 뒤 밀어 붙임
        else:
            w, side, fy = 2, 0.0, y + pack * PACK_SHIFT_V       # 세로는 폭 가운데에 놓고, 누른 뒤 벽으로 밂
        out.append({"area": b["area"], "dir": c["dir"], "unit": c["unit"], "cell": row + 1, "last": c["last"], "x": x, "y": y, "fx": x, "fy": fy,
                    "side": side, "pack": pack, "nth": w,
                    "far_x": b["x"][1] - ((W + GAP) * (1 - row) if c["dir"] == "H" else 0.0) * math.sin(math.radians(YAW)),
                    "near_x": b["x"][0], "rest": sum(v for k, v in sizes.items() if k >= c["unit"]), "rows_left": len(sizes) - c["unit"], "shift": shift, "found": False, "direct": False, "tight": code == CODES["2"], "place_z": b["place_z"], "gravel": b["gravel"], "angle": c["angle"]})
    return out


def old_cells(code, b):
    """1차 방식. x, y: 내려놓는 자리 / fx, fy: 다 밀렸을 때 블록 가운데 / front_x: 앞 블록·벽의 면."""
    out, u, i, unit = [], 0.0, 0, 0
    end = (b["x"][1] - b["x"][0]) / math.cos(math.radians(YAW))
    while i < len(code):
        d = code[i]
        n = 1 if d == "V" else 3
        last = i + n >= len(code)
        u_final = u + HALF[d] + 0.3
        if last:
            u_put = u + LAST_GAP_X + HALF[d]
        else:
            u_put = min(u + GAP_X, end - FAR_CLEAR - 2 * HALF[d]) + HALF[d]
        for c in range(n):
            if d == "V":
                vp = vf = 0.0
            else:
                vf = HALF_WIDTH - USUAL_1 - PITCH_Y * c
                # 3번: 1·2번이 벽에 붙은 뒤 남은 자리의 가운데
                vp = (HALF_WIDTH - WALL_TO_1, HALF_WIDTH - WALL_TO_2, (HALF_WIDTH - 2 * PITCH_Y - HALF_WIDTH) / 2)[c]
            x, y = to_base(b, u_put, vp)
            fx, fy = to_base(b, u_final, vf)
            out.append({"area": b["area"], "dir": d, "unit": unit, "cell": c + 1, "last": last, "x": x, "y": y, "fx": fx, "fy": fy,
                        "front_x": to_base(b, u, vf)[0], "end_x": to_base(b, end, vf)[0], "place_z": b["place_z"], "gravel": b["gravel"],
                        "angle": YAW + (90.0 if d == "V" else 0.0)})
        u, i, unit = u + PITCH[d], i + n, unit + 1
    if u - PITCH[code[-1]] + 2 * HALF[code[-1]] > end:
        raise ValueError(f"인도 길이가 모자랍니다 (블록 {u:.0f} mm, 인도 {end:.0f} mm)")
    return out


def wall_at(job, side):
    """블록 가운데에서 본 그쪽 벽 안쪽 면의 X 또는 Y (side: "+Y" "-Y" "+X" "-X")."""
    if side == "+X":
        return job.get("end_x", job.get("far_x"))              # 1차 방식은 end_x, 지금 방식은 far_x (12-24 실제: 12번이 끝 벽에 걸렸을 때 KeyError)
    if side == "-X":
        return job.get("front_x", job.get("near_x"))
    x, y = job.get("at") or (job["x"], job["y"])
    mx, my = BEDS[job["area"]]["mid"]
    return my + job["shift"] + (x - mx) * math.tan(math.radians(YAW)) + (HALF_WIDTH if side == "+Y" else -HALF_WIDTH)


def side_shift(P, valid, area):
    """옆 벽 두 개를 높이로 찾아 가운데 선이 기준에서 옮겨진 거리 [mm]. 못 찾으면 None.
    깊이는 모서리에서 둥글게 나와 벽 위치 자체는 1~2 mm 어긋나지만, 양쪽이 같은 만큼이라 가운데는 맞는다."""
    got = side_mids(P, valid, area)
    return float(np.median([m for _, m in got])) if len(got) >= 4 else None


def side_line(P, valid, area):
    """X 마다 폭의 가운데 BASE Y 를 돌려주는 함수 (인도가 조금 틀어진 것까지). 못 재면 None (12-29 다짐판 자리 맞추기)."""
    got = np.array(side_mids(P, valid, area))
    if len(got) < 6:
        return None
    x, m = got[abs(got[:, 1] - np.median(got[:, 1])) < 1.5].T
    if len(x) < 6 or np.ptp(x) < 120:
        return None
    k, c = np.polyfit(x, m, 1)
    if abs(k) > 0.01:                                   # 0.6도 넘게 틀어져 보이면 잘못 잰 것
        return None
    mx, my = BEDS[area]["mid"]
    return lambda q: float(my + (q - mx) * math.tan(math.radians(YAW)) + k * q + c)


def side_mids(P, valid, area):
    """25 mm 마다 (X, 가운데가 기준에서 옮겨진 거리)."""
    x0, x1 = BEDS[area]["x"]
    mx, my = BEDS[area]["mid"]
    off = P[..., 1] - my - (P[..., 0] - mx) * math.tan(math.radians(YAW))
    near = valid & (abs(off) < 52)
    got = []
    for xc in np.arange(x0 + 25, x1 - 24, 25):
        m = near & (abs(P[..., 0] - xc) < 10)
        o, z = off[m], P[..., 2][m]
        floor = z[abs(o) < 25]
        if len(floor) < 200:
            continue
        floor, e = np.median(floor), []
        for s in (1, -1):
            prof = [np.median(z[k]) if (k := abs(o * s - q) < 1.5).sum() > 5 else np.nan for q in range(28, 50)]
            top = np.nanmax(prof) if not np.isnan(prof).all() else np.nan
            if not 5 < top - floor < 16:
                break
            half, k = (top + floor) / 2, int(np.argmax(np.array(prof) > (top + floor) / 2))
            back = (prof[k] - half) / (prof[k] - prof[k - 1]) if k and prof[k - 1] < half else 0.0      # 1 mm 칸 사이의 자리
            e.append(s * (28 + k - back))
        if len(e) == 2:
            got.append((float(xc), sum(e) / 2))
    return got


CURB_BAND = (6.0, 10.0)             # 경계석 안쪽 면에서 바깥으로 이 띠만 잼. 6 mm 안쪽은 깊이가 뭉개져 2~3 mm 틀림 (12-28 저장된 사진 12장)
CURB_DOWN = 8.9                     # 맞출 자갈 높이 = 경계석 윗면 - 이 값. 같은 사진에서 놓인 블록으로 구한 높이와의 차이 8.6~9.2 (flatten-v2 계획은 7.5)
CURB_AGREE = 1.5                    # 양쪽 경계석이 이보다 다르면 안 씀


def curb_ground(P, valid, area, shift=0.0):
    """경계석 윗면에서 구한, 맞출 자갈 높이. 양쪽이 다 잘 보이고 서로 비슷할 때만, 아니면 None (12-28, flatten-v2 계획의 '연석 윗면 - d')."""
    x0, x1 = BEDS[area]["x"]
    mx, my = BEDS[area]["mid"]
    q = P[valid]
    q = q[(q[:, 2] > 25) & (q[:, 2] < 40) & (q[:, 0] > x0 + 12) & (q[:, 0] < x1 - 12)]
    off = (q[:, 1] - my - shift - (q[:, 0] - mx) * math.tan(math.radians(YAW))) * math.cos(math.radians(YAW))
    a, b = (HALF_WIDTH + k for k in CURB_BAND)
    z = [q[(s * off > a) & (s * off < b), 2] for s in (1, -1)]
    if min(map(len, z)) < 500:
        return None
    hi = [float(np.median(k)) for k in z]
    return None if abs(hi[0] - hi[1]) > CURB_AGREE else sum(hi) / 2 - CURB_DOWN


def gravel_z(P, valid, area):
    """인도 안쪽 자갈 높이. 블록이 많이 덮여 있으면 None."""
    x0, x1 = BEDS[area]["x"]
    mx, my = BEDS[area]["mid"]
    off = P[..., 1] - my - (P[..., 0] - mx) * math.tan(math.radians(YAW))
    z = P[..., 2][valid & (abs(off) < 25) & (P[..., 0] > x0 + 15) & (P[..., 0] < x1 - 15)]
    z = z[(z > 12) & (z < 31)]
    return float(np.median(z)) if len(z) > 3000 else None
