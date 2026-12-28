"""시공 패턴 → 깊이 단차용 칸 (작업 영역 u, v 좌표). 로봇 없이 동작.

순서·번호·자리는 jhk 브랜치 paving_vision/bed.py 의 layout() 과 paving_hmi/pattern.py 의 번호를 따른다. 그쪽이 바뀌면 여기도 고칠 것.
  1 = VVVHHHVVVHHH   2 = 가로 12 (1차 배치: inspect.yaml 의 layout 을 그대로 씀)   3 = HHHVVVVVVHHH
V: 긴 변이 인도 폭 방향(Y) 1장. HHH: 긴 변이 인도 길이 방향(X) 3장, 바깥쪽(+Y)부터. 칸 번호 = 놓는 순서.
"""
import math
from dataclasses import dataclass

PATTERNS = {'1': 'VVVHHHVVVHHH', '2': 'grid', '3': 'HHHVVVVVVHHH'}


@dataclass
class PatternCell:
    cell_id: int
    center_uv: tuple
    size_uv: tuple        # (u 길이, v 길이)


def cell_size(cell, block):
    """칸의 (u 길이, v 길이). 1차 배치의 Cell 은 모두 가로."""
    return getattr(cell, 'size_uv', None) or (block['length'], block['width'])


def pattern_code(name):
    """패턴 번호 또는 V/HHH 를 이어 붙인 코드 → 코드 ('grid' 는 1차 배치)."""
    code = PATTERNS.get(str(name), str(name))
    if code != 'grid' and (not code or code.replace('HHH', 'V').strip('V')):
        raise ValueError(f"pattern 은 {sorted(PATTERNS)} 또는 V 와 HHH 의 조합: {name}")
    return code


def pattern_cells(code, bed, gap, frame, block):
    """bed: 인도 안쪽 경계 (x0, x1, y0, y1) BASE. 넘치면 ValueError."""
    L, W = block['length'], block['width']
    x0, x1, y0, y1 = bed
    a = math.radians(frame.yaw_deg)

    def uv(x, y):
        dx, dy = x - frame.origin_xy[0], y - frame.origin_xy[1]
        return dx * math.cos(a) + dy * math.sin(a), -dx * math.sin(a) + dy * math.cos(a)
    out, x, i = [], x0 + gap, 0
    while i < len(code):
        if code[i] == 'V':
            out.append(PatternCell(len(out) + 1, uv(x + W / 2, (y0 + y1) / 2), (W, L)))
            x, i = x + W + gap, i + 1
        else:
            for k in range(3):
                out.append(PatternCell(len(out) + 1, uv(x + L / 2, y1 - gap - W / 2 - k * (W + gap)), (L, W)))
            x, i = x + L + gap, i + 3
    if x - gap > x1 + 1e-6:
        raise ValueError(f'패턴 {code} 길이가 인도보다 {x - gap - x1:.1f} mm 깁니다')
    return out
