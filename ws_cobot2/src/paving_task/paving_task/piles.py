"""3장씩 나란히 쌓은 적재대에서 다음에 할 일 정하기 (12-28 사용자). ROS·카메라 없음, 길이 mm.

묶음(pile): 사진에서 찾은 블록 더미 하나 (paving_stock.triple.find_stacks) 에 장수·불량·놓인 곳을 더한 것
  {x, y, angle, top_z, layers, lines, blocks: [{x, y, angle, top_z, defect}], total, known, where: "rack" | "road"}
한 층뿐인 묶음은 '꺼내 둔 블록' 으로 봄. 자리를 따로 외우지 않으므로 노드를 다시 켜도 이어짐.

규칙 (12-28 사용자):
  가로 줄: 3장을 한 번에. 3장에 불량이 있으면 3장 다 꺼내 두고 불량만 버림. 남은 것이 3장 이상 모이면 그 줄은 한 장씩.
           마지막 줄은 남은 것부터 한 장씩.
  세로 칸: 꺼내 둔 것부터 한 장. 없으면 3장을 꺼내 두고 한 장씩.
  맨 위층이 한두 장뿐이면 그것만 (붙은 2장은 한 번에) 꺼내 둠. 세로 칸이면 바로 씀.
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


def decide(piles, want, last_row=False):
    """다음에 할 일 (이름, 블록들, 묶음). 없으면 None. want: "row" (가로 한 줄) | "one" (한 장).
    discard: 그 한 장을 버림 / take: 한 번에 잡아 바로 깖 / aside: 한 번에 잡아 꺼내 둠 / singles: 이 줄은 한 장씩 깔 것."""
    free = loose(piles)
    b = next(((b, p) for b, p in free if bad(b)), None)
    if b:
        return "discard", [b[0]], b[1]
    whole = [p for p in piles if p["layers"] <= 1 and len(p["blocks"]) == 3 and side_by_side(p["blocks"])]
    rest = [(b, p) for b, p in free if not any(p is w for w in whole)]
    stacks = sorted((p for p in piles if p["layers"] > 1), key=lambda p: -p["top_z"])
    if want == "row":
        if len(rest) >= 3 or (last_row and rest):
            return "singles", [], None
        if whole:
            return "take", whole[0]["blocks"], whole[0]
    elif rest or free:
        b, p = (rest or free)[0]
        return "take", [b], p
    if not stacks:
        return None
    s = stacks[0]
    top = s["blocks"]
    if len(top) >= 3 and side_by_side(top):
        return ("take" if want == "row" and not any(map(bad, top)) else "aside"), top, s
    b = next((b for b in top if bad(b)), None)
    if b:                                                       # 한두 장만 남은 층은 양 끝을 바로 잡을 수 있음
        return "discard", [b], s
    if want == "one":
        return "take", top[:1], s
    return "aside", (top if len(top) == 2 and side_by_side(top) else top[:1]), s


def grab(blocks):
    """한 번에 잡을 자리 {kind, x, y, across (손가락이 벌어지는 방향), top_z}."""
    n = len(blocks)
    kind = {1: "H", 2: "D", 3: "U"}[n]
    a = blocks[0]["angle"]
    return {"kind": kind, "x": sum(b["x"] for b in blocks) / n, "y": sum(b["y"] for b in blocks) / n,
            "across": a if n == 1 else a + 90.0, "top_z": sum(b["top_z"] for b in blocks) / n}
