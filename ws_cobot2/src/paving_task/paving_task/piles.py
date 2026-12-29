"""3장씩 나란히 쌓은 적재대에서 다음에 할 일 정하기 (12-28 사용자). ROS·카메라 없음, 길이 mm.

묶음(pile): 사진에서 찾은 블록 더미 하나 (paving_stock.triple.find_stacks) 에 장수·불량·놓인 곳을 더한 것
  {x, y, angle, top_z, layers, lines, blocks: [{x, y, angle, top_z, defect}], total, known, where: "rack" | "road"}
한 층뿐인 묶음은 '꺼내 둔 블록' 으로 봄. 자리를 따로 외우지 않으므로 노드를 다시 켜도 이어짐.

규칙 (12-28, 12-29 사용자):
  불량은 더미에서 그 한 장만 바로 집어 버림 (전에는 3장을 다 꺼내 두고 버림).
  세 칸을 놓을 때: 맨 위가 붙은 3장이면 3장, 붙은 2장이면 2장을 한 번에 놓고 남은 칸은 다음에 한 장. 떨어진 2장이나 한 장이면 한 장씩.
  한 장만 필요할 때: 꺼내 둔 것부터. 없으면 더미 맨 위에서 성한 것 한 장만, 양 끝 것부터 (전에는 3장을 꺼내 두고 한 장씩).
  판·도로에 있는 낱장은 3장 이상 모였거나, 마지막 줄이거나, 더미가 없으면 먼저 씀.
"""
import math

WID, LAYER = 24.5, 15.0
# 한 번에 잡는 모양. U: 나란한 3장 (폭 방향), D: 붙은 2장 (폭 방향), H: 한 장 (긴 변 양 끝). width: 물었을 때 폭
WIDTH = {"U": 74.5, "D": 49.0, "H": 74.5}
SIZE = {"U": (75.0, 74.0), "D": (75.0, 49.0), "H": (24.5, 75.0)}     # 내려놓을 때 차지하는 크기 (손가락이 벌어지는 방향의 직각, 그 방향)


def describe(stacks, inspect, where="rack"):
    """find_stacks 결과에 불량과 장수를 더함. inspect(block) -> True | False | None."""
    out = []
    for s in stacks:
        blocks = [dict(b, defect=inspect(b)) for b in s["blocks"]]
        one = s["layers"] <= 1
        total = len(blocks) if one else s["total"]
        out.append(dict(s, blocks=blocks, where=where, known=total is not None, total=len(blocks) if total is None else total))
    return out


def bad(b):
    return b["defect"] is True


def side_by_side(blocks):
    """붙어 있는지 (이웃한 가운데 사이가 모두 블록 폭)."""
    return all(math.hypot(p["x"] - q["x"], p["y"] - q["y"]) < 1.3 * WID for p, q in zip(blocks, blocks[1:]))


def loose(piles):
    """꺼내 둔 블록들. (블록, 그 묶음). 묶음의 양 끝 것부터 (가운데를 먼저 빼지 않게), 더미에서 먼 것부터."""
    stacks = [p for p in piles if p["layers"] > 1]

    def far(b):
        return min((math.hypot(b["x"] - s["x"], b["y"] - s["y"]) for s in stacks if s["where"] == b["where"]), default=0.0)
    out = []
    for p in piles:
        if p["layers"] <= 1:
            n = len(p["blocks"])
            out += [(0 if i in (0, n - 1) else 1, dict(b, where=p["where"]), p) for i, b in enumerate(p["blocks"])]
    out.sort(key=lambda t: (t[0], t[1]["where"] != "rack", -far(t[1])))
    return [(b, p) for _, b, p in out]


def usable(piles):
    """쓸 수 있는 장수: 전체에서 보이는 불량을 뺌."""
    return sum(p["total"] - sum(bad(b) for b in p["blocks"]) for p in piles)


def text(piles):
    if not piles:
        return "블록을 못 찾음"
    out = []
    for p in piles:
        n = sum(bad(b) for b in p["blocks"])
        name = ("도로에 " if p["where"] == "road" else "") + ("꺼내 둔 것" if p["layers"] <= 1 else "더미")
        out.append(f"{name} {p['total']}장" + (f" (줄별 {'·'.join(map(str, p['lines']))}층)" if p["layers"] > 1 and p["lines"] else "")
                   + ("" if p["known"] else " (아래층은 못 셈)") + (f" 불량 {n}장" if n else ""))
    return ", ".join(out)


def decide(piles, need, last_row=False):
    """다음에 할 일 (이름, 블록들, 묶음). 없으면 None. need: 이어서 놓을 빈칸 수 (1~3).
    discard: 그 한 장을 버림 / take: 한 번에 잡아 바로 깖 (need 보다 적을 수 있음)."""
    free = loose(piles)
    b = next(((b, p) for b, p in free if bad(b)), None)
    if b:
        return "discard", [b[0]], b[1]
    whole = [p for p in piles if p["layers"] <= 1 and len(p["blocks"]) == 3 and side_by_side(p["blocks"])]
    rest = [(b, p) for b, p in free if not any(p is w for w in whole)]
    stacks = sorted((p for p in piles if p["layers"] > 1), key=lambda p: -p["top_z"])
    first = free if need < 3 else rest if len(rest) >= 3 or last_row or not (whole or stacks) else []
    if first:
        pair = next((p for _, p in rest if len(p["blocks"]) == 2 and side_by_side(p["blocks"])), None)
        if need >= 2 and pair:
            return "take", pair["blocks"], pair
        b, p = (rest or free)[0]
        return "take", [b], p
    if whole:
        return "take", whole[0]["blocks"], whole[0]
    if not stacks:
        return None
    s = stacks[0]
    top = s["blocks"]
    good = [top[i] for i in sorted(range(len(top)), key=lambda i: i not in (0, len(top) - 1)) if not bad(top[i])]
    if len(good) < len(top) and (need == 3 or len(top) < 3 or not good):      # 긴 변 양 끝을 잡으므로 옆 블록이 붙어 있어도 한 장만 집힘
        return "discard", [next(b for b in top if bad(b))], s
    if 2 <= len(top) <= need and side_by_side(top):
        return "take", top, s
    return "take", good[:1], s


def grab(blocks):
    """한 번에 잡을 자리 {kind, x, y, across (손가락이 벌어지는 방향), top_z}."""
    n = len(blocks)
    kind = {1: "H", 2: "D", 3: "U"}[n]
    a = blocks[0]["angle"]
    return {"kind": kind, "x": sum(b["x"] for b in blocks) / n, "y": sum(b["y"] for b in blocks) / n,
            "across": a if n == 1 else a + 90.0, "top_z": sum(b["top_z"] for b in blocks) / n}
