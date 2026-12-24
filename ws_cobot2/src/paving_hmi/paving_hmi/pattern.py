"""포설 패턴 1·2·3과 블록 자리 계산 (12-23 chan, ROS·Qt 의존 없음, mm·도).

패턴 규칙과 자리 계산은 jhk 브랜치 paving_vision/bed.py (PATTERNS B·D, layout) 를 따른다.
paving_vision 이 설치돼 있으면 그 layout 을 그대로 부르고, 없으면 아래 같은 내용의 복사본을 쓴다.
  패턴 1 = B  VVVHHHVVVHHH   (세로 3 → 가로 3 → 세로 3 → 가로 3)
  패턴 2 = 1차  HHHHHHHHHHHH (가로 3장씩 4줄, 협동1 block_place_rows 방식). 12-23 세로 12(C)를 뺐다가 12-24 사용자 "1차 방식 패턴 2로" 넣음
  패턴 3 = D  HHHVVVVVVHHH   (가로 3 → 세로 6 → 가로 3)
  끝줄은 항상 가로 3장. 세로로 끝나면 마지막 블록이 멀어 팔이 다 펴짐 (12-23 jhk)
  사용자 정의 = V(세로 1장)와 HHH(가로 3장 묶음)를 로봇 쪽부터 마음대로 이어 붙임
V: 블록 긴 변이 인도 폭 방향(BASE Y), H: 긴 변이 인도 길이 방향(BASE X). 인도 경계는 로봇 쪽 벽 x0, 먼 쪽 벽 x1, y0 < y1.
"""
import math

try:                                            # jhk 패키지가 있으면 규칙을 한 곳에서만 (bed.py)
    from paving_vision import bed as _bed
    BLOCK_L, BLOCK_W, GAP = _bed.BLOCK_L, _bed.BLOCK_W, _bed.GAP
    _layout = _bed.layout
    SOURCE = "paving_vision.bed"
except ImportError:
    _bed, _layout = None, None
    BLOCK_L, BLOCK_W, GAP = 75.0, 24.0, 0.7    # bed.py 와 같은 값 (블록 75 x 24, 벽·블록 사이 틈 0.7)
    SOURCE = "paving_hmi.pattern (bed.py 복사본)"

N_BLOCKS = 12                                   # 인도 한 곳 블록 수 (자르지 않고 12장)
BLOCK_T = 15.0                                  # 블록 두께 (그림용)

# 번호 → (이름, 코드, 설명). jhk patterns.md 의 B·D
PATTERNS = {
    "1": ("패턴 1 (B)", "VVVHHHVVVHHH", "세로 3 → 가로 3 → 세로 3 → 가로 3"),
    "2": ("패턴 2 (1차)", "H" * 12, "가로 3장씩 4줄 (협동1 방식, 틈 없이 밀어 붙임)"),     # 12-24 사용자 "1차 방식 패턴 2로"
    "3": ("패턴 3 (D)", "HHHVVVVVVHHH", "가로 3 → 세로 6 → 가로 3"),
}
CUSTOM = "custom"

# 인도 안쪽 경계 (x0, x1, y0, y1) BASE mm. 실제 자리는 2차 포설 노드가 깊이로 경계를 다시 찾는다 (bed.find_bed).
#   upper: jhk bed.UPPER (1차 실측 벽 354.6 / 659.4 / 193.96, -Y 쪽 카메라 측정)
#   lower: 12-23 맵 사진에서 위쪽 인도와 같은 오차로 보정한 추정값. 아직 재지 않음
BEDS = {"upper": (355.0, 659.0, 115.0, 194.0), "lower": (357.0, 661.0, -167.0, -87.0)}
BED_MEASURED = {"upper": True, "lower": False}


def count(code):
    """(전체 장수, 가로 장수, 세로 장수)."""
    return len(code), code.count("H"), code.count("V")


def code_of(pid, custom=""):
    return PATTERNS[pid][1] if pid in PATTERNS else custom


def units(code):
    """코드를 놓는 단위로 나눔: ["V", "HHH", ...]. 잘못된 코드면 ValueError."""
    out, i = [], 0
    while i < len(code):
        if code[i] == "V":
            out.append("V"); i += 1
        elif code[i:i + 3] == "HHH":
            out.append("HHH"); i += 3
        else:
            raise ValueError("패턴은 V(세로 1장)와 HHH(가로 3장)의 조합이어야 합니다")
    return out


def used_length(code):
    """로봇 쪽 벽부터 쓰는 길이 (틈 포함, 마지막 틈 빼고)."""
    return sum((BLOCK_W if u == "V" else BLOCK_L) + GAP for u in units(code))


def check(code, area="upper"):
    """(남는 길이 mm, 문제 문구 또는 None). 12장이 아니거나 길이·폭이 모자라면 문구."""
    x0, x1, y0, y1 = BEDS[area]
    try:
        units(code)
    except ValueError as e:
        return None, str(e)
    left = (x1 - x0) - used_length(code)
    if len(code) != N_BLOCKS:
        return left, f"블록 {len(code)}장 (인도 한 곳 {N_BLOCKS}장이어야 함)"
    if units(code)[-1] != "HHH":
        return left, "끝줄은 가로 3장이어야 합니다 (끝에 세로로 놓으면 팔이 다 펴짐)"
    if left < 0:
        return left, f"길이가 {-left:.1f} mm 모자랍니다"
    if "H" in code and (y1 - y0) < 3 * (BLOCK_W + GAP) + GAP:
        return left, "폭이 가로 3장에 모자랍니다"
    return left, None


def bed_of(area, yaw=0.0):
    x0, x1, y0, y1 = BEDS[area]
    return {"x0": x0, "x1": x1, "y0": y0, "y1": y1, "yaw": yaw}


def layout(code, area="upper", bed=None):
    """블록 자리 [{"x", "y", "angle", "dir": "V"|"H", "order"}]. order 는 1부터 (로봇 쪽부터 놓는 순서)."""
    bed = bed or bed_of(area)
    if _layout is not None:
        out = _layout(bed, code)
    else:
        out = _layout_copy(bed, code)
    for k, (b, d) in enumerate(zip(out, code)):
        b["dir"], b["order"] = d, k + 1
        b["x"], b["y"], b["angle"] = round(float(b["x"]), 2), round(float(b["y"]), 2), round(float(b["angle"]), 2)
    return out


def _layout_copy(bed, pattern):
    """jhk paving_vision/bed.py layout() 복사본 (6f461f3). 고칠 때는 bed.py 와 같이."""
    x, y1, y0 = bed["x0"] + GAP, bed["y1"], bed["y0"]
    out, i = [], 0
    while i < len(pattern):
        if pattern[i] == "V":
            out.append({"x": x + BLOCK_W / 2, "y": (y0 + y1) / 2, "angle": 90.0})
            x, i = x + BLOCK_W + GAP, i + 1
        elif pattern[i:i + 3] == "HHH":
            for k in range(3):
                out.append({"x": x + BLOCK_L / 2, "y": y1 - GAP - BLOCK_W / 2 - k * (BLOCK_W + GAP), "angle": 0.0})
            x, i = x + BLOCK_L + GAP, i + 3
        else:
            raise ValueError("pattern 은 V 와 HHH 의 조합")
    if x - GAP > bed["x1"]:
        raise ValueError(f"X 방향 길이 부족: {x - GAP - bed['x1']:.1f} mm")
    if y1 - 3 * (BLOCK_W + GAP) < y0:
        raise ValueError("Y 방향 폭 부족")
    yaw = bed.get("yaw", 0.0)
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    cx, cy = (bed["x0"] + bed["x1"]) / 2, (y0 + y1) / 2
    for b in out:
        dx, dy = b["x"] - cx, b["y"] - cy
        b.update(x=cx + c * dx - s * dy, y=cy + s * dx + c * dy, angle=b["angle"] + yaw)
    return out


def corners(b, z=0.0):
    """블록 윗면 꼭짓점 4개 (BASE). angle 0 = 긴 변이 X."""
    a = math.radians(b["angle"])
    ux, uy = math.cos(a) * BLOCK_L / 2, math.sin(a) * BLOCK_L / 2      # 긴 변 방향 반
    vx, vy = -math.sin(a) * BLOCK_W / 2, math.cos(a) * BLOCK_W / 2     # 짧은 변 방향 반
    x, y = b["x"], b["y"]
    return [(x + ux + vx, y + uy + vy, z), (x + ux - vx, y + uy - vy, z),
            (x - ux - vx, y - uy - vy, z), (x - ux + vx, y - uy + vy, z)]
