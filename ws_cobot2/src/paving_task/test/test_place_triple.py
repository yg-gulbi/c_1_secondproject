"""3장씩 쌓은 적재대(stack:=triple)로 block_place_stock 을 끝까지 돌려 봄. 인도 쪽 흉내는 test_block_place 의 것을 그대로 씀."""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(__file__))
from test_block_place import T, WALL, Answers, World, check, run      # noqa: E402

from paving_task import piles as PI      # noqa: E402
from paving_task import plan as PL       # noqa: E402

FLOOR, ROAD_Z = 11.0, 24.0


def on_road(x, y):
    return 395 < x < 685 and -45 < y < 60


class Triple(World):
    """rack: 블록 목록 {id, x, y, z(밑면), a(긴 변의 각)}. 더미는 블록 길이가 X, 줄은 Y 로 나란함."""
    def __init__(self, lines=(10, 10, 10), bad=(), at=(258.0, 150.0), plate_free=True, **kw):
        super().__init__(**kw)
        self.rack = [{"id": (k, i), "x": at[0], "y": at[1] + (k - 1) * 24.5, "z": FLOOR + T * i, "a": 0.0, "where": "rack"} for k in range(3) for i in range(lines[k])]
        self.bad_ids, self.plate_free, self.did, self.shots, self.miss = set(bad), plate_free, [], 0, 0
        self.floor_err, self.tips, self.bites, self.cols = 0.0, [], [], []

    # ---- 카메라
    def piles(self, tcp, road=False):
        import numpy as np
        assert np.allclose(tcp[:3], (540, -68, 275) if road else (320, 15, 275), atol=.5)
        self.shots += 1
        out, left = [], [b for b in self.rack if b["where"] == ("road" if road else "rack")]
        while left:                                             # 가까운 것끼리 한 묶음 (긴 변이 같은 방향이고 폭으로 이어진 것)
            g, more = [left.pop(0)], True
            while more:
                more = [b for b in left if any(math.hypot(b["x"] - c["x"], b["y"] - c["y"]) < 30 for c in g)]
                g += more
                left = [b for b in left if b not in more]
            t = math.radians(g[0]["a"])
            w = [round(-math.sin(t) * b["x"] + math.cos(t) * b["y"], 1) for b in g]
            cols = sorted(set(w))
            n = [w.count(c) for c in cols]
            layers = max(n)
            top = max(b["z"] for b in g) + T
            blocks = [{"x": b["x"], "y": b["y"], "angle": b["a"], "top_z": top, "id": b["id"]} for c in cols for b, q in zip(g, w) if q == c and b["z"] == top - T]
            out.append({"x": sum(b["x"] for b in g) / len(g), "y": sum(b["y"] for b in g) / len(g), "angle": g[0]["a"], "top_z": top, "layers": layers,
                        "lines": n if len(n) == 3 else None, "total": sum(n) if len(n) == 3 else None, "blocks": blocks})
        return PI.describe(sorted(out, key=lambda s: -s["top_z"]), lambda b: b["id"] in self.bad_ids, "road" if road else "rack")

    def put_spot(self, kind, near, road=False):
        x, y, z = (510.0, 15.0, ROAD_Z) if road else (245.0, 30.0, FLOOR)
        if not road and (not self.plate_free or any(b["where"] == "rack" and math.hypot(b["x"] - x, b["y"] - y) < 80 for b in self.rack)):
            return None
        if road and any(b["where"] == "road" for b in self.rack):
            return None
        return {"x": x, "y": y, "angle": 90.0 if not road else 0.0, "z": z}

    def plate(self):
        return {"x": 150.0, "y": 260.0 + 40.0 * len(self.junk), "z": 10.0}, ""

    def held_offset(self, d, b):
        raise AssertionError("새 방식은 쥔 사진을 안 씀")

    # ---- 바닥
    def block_motion(self, old, want):
        x, y, z = want
        if self.held and self.held.get("ids") and (x < 330 or on_road(x, y)):
            low = (ROAD_Z if x > 330 else FLOOR) + self.floor_err - self.held["b"]
            under = [b["z"] + T for b in self.rack if math.hypot(b["x"] - x, b["y"] - y) < 20]
            return [x, y, max([z, low] + [t - self.held["b"] for t in under])]
        return super().block_motion(old, want)

    # ---- 손
    def grip(self, w):
        x, y, z = self.p[:3]
        axis = (self.p[3] - self.p[5]) % 180
        area = x < 330 or on_road(x, y)
        if w == "close" and self.held is None and area and not self.tool and abs(y) < 250 and self.w > 40:
            assert self.w == 95, self.w
            self.sleep(.5)
            hit = []
            top = max((b["z"] + T for b in self.rack if math.hypot(b["x"] - x, b["y"] - y) < 20), default=None)
            if top is not None and not self.miss:
                hit = [b for b in self.rack if b["z"] == top - T and math.hypot(b["x"] - x, b["y"] - y) < 26]
            if not hit:
                self.miss = max(self.miss - 1, 0)
                self.w = 1.4
                return self.w
            along = abs((axis - hit[0]["a"] + 90) % 180 - 90) < 3
            if along:                                           # 긴 변 양 끝: 한 장
                hit = [min(hit, key=lambda b: math.hypot(b["x"] - x, b["y"] - y))]
            c = [sum(b[k] for b in hit) / len(hit) for k in "xy"]
            assert math.hypot(c[0] - x, c[1] - y) < 1.5, (c, x, y)
            bite = top - (z - 2.77 + (6.3 if len(hit) == 2 else 15.54))
            assert 3.0 < bite < 10.5, (bite, len(hit))
            self.bites.append((len(hit), round(bite, 1)))
            for b in hit:
                self.rack.remove(b)
            bad = [b for b in hit if b["id"] in self.bad_ids]
            kind = "one" if along else {3: "U", 2: "D"}[len(hit)]
            self.did.append((kind, len(hit), "불량" if bad else ""))
            self.held = {"d": kind, "ids": [b["id"] for b in hit], "blocks": hit, "b": top - T - z, "hu": 37.5, "hv": 12.0, "axis": axis, "junk": bool(bad) and along}
            self.off_v = 0.0
            self.w = 49.0 if len(hit) == 2 else 74.5
            return self.w
        if w != "close" and self.held and self.held.get("ids"):
            h = self.held
            if area:                                            # 꺼내 두기·돌려놓기: 판이나 도로, 더미 위
                self.sleep(.5)
                floor = ROAD_Z if x > 330 else FLOOR
                under = [b["z"] + T for b in self.rack if math.hypot(b["x"] - x, b["y"] - y) < 20]
                if y < 250 and not (h["junk"] and x < 200):
                    bottom = z + h["b"]
                    assert abs(bottom - max(under, default=floor + self.floor_err)) < 1.0, "떠 있는데 놓음"
                    turn = axis - h["axis"]
                    for i, b in enumerate(sorted(h["blocks"], key=lambda b: b["id"])):
                        a = (b["a"] + turn) % 180
                        off = (i - (len(h["blocks"]) - 1) / 2) * 24.5
                        self.rack.append(dict(b, x=x - off * math.sin(math.radians(a)), y=y + off * math.cos(math.radians(a)),
                                              z=max(under, default=floor + self.floor_err), a=a, where="road" if x > 330 else "rack"))
                    self.did.append(("put", len(h["ids"]), "road" if x > 330 else "plate"))
                    self.held, self.w = None, float(w)
                    return self.w
            if h["junk"]:
                self.junk.append(tuple(round(v, 1) for v in self.p[:3]))
                self.held, self.w = None, float(w)
                return self.w
            assert not set(h["ids"]) & self.bad_ids, "불량을 깖"
            wide = abs(axis - 90) < 2                           # 손가락이 인도 폭 방향
            if wide:
                self.tips.append(z - 2.77 + 15.54)
            n = len(h["ids"])
            col = n > 1 and not wide                           # 세로 3장: 손가락이 줄 앞뒤에. 앞 손끝은 앞줄 블록 위를 지남
            if col:
                self.cols.append((z - 2.77 + 15.54, max((b["z"] + T if "z" in b else WALL for b in self.blocks), default=WALL)))
            h["d"] = "V" if col or n == 1 and wide else "H"
            out = super().grip(w)
            if n > 1:                                           # 한 덩어리로 놓인 것을 한 장씩으로
                b = self.blocks.pop()
                self.blocks += [dict(b, u=b["u"] + k * 24.5, hu=12.0) if col else dict(b, v=b["v"] + k * 24.5, hv=12.0) for k in ((-1, 0, 1) if n == 3 else (-.5, .5))]
            return out
        return super().grip(w)

    def go(self, pos, vel):
        if self.held and self.held.get("ids") and pos[0] > 330 and not on_road(*pos[:2]):        # 인도 위: 돌아간 방향에 맞는 크기
            wide = abs((pos[3] - pos[5]) % 180 - 90) < 2
            n = len(self.held["ids"])
            self.held["hu"], self.held["hv"] = (12.0, 37.5) if n == 1 and wide else (12.25 * n, 37.5) if n > 1 and not wide else (37.5, 12.25 * n if n > 1 else 12.0)
        super().go(pos, vel)


def go(monkeypatch, w, **p):
    try:
        run(monkeypatch, w, hmi=False, wait_hmi=False, stack="triple", **p)
    except BaseException:
        print("\n".join(w.out[-50:]))
        raise
    return w


def kinds(w):
    return [d[0] for d in w.did]


@pytest.mark.parametrize("area", ["upper", "lower"])
@pytest.mark.parametrize("pid", ["1", "2", "3"])
def test_patterns(monkeypatch, pid, area):
    w = go(monkeypatch, Triple(), pattern=pid, area=area)
    if len(w.blocks) != 12:
        print("\n".join(w.out[-50:]))
    check(w, area, PL.CODES[pid], .3 if pid == "2" else 1.6)
    assert w.max_force < 25
    assert all(b > 8 for n, b in w.bites if n == 3)              # 12-28 18:08 실물: 얕게 물면 닫다가 윗면을 눌러 안전 정지
    assert all(t > WALL + 1.2 for t in w.tips), w.tips          # 손끝이 경계석 돌기 위
    assert kinds(w) == ["U"] * 4 and len(w.rack) == 18          # 세로도 3장씩 (12-28 사용자): 꺼내 두기 없이 네 번에 끝남
    print("세로 3장 손끝", w.cols)
    assert len(w.cols) == PL.CODES[pid].count("V") // 3 and all(t > top + 1.5 for t, top in w.cols), w.cols        # 앞 손끝이 앞줄 블록 위


def test_two_on_top(monkeypatch):
    """29장: 맨 위 2장을 한 번에 놓고 남은 칸은 한 장 (12-29 사용자). 꺼내 두지 않음."""
    w = go(monkeypatch, Triple((10, 10, 9)), pattern="2", area="upper")
    check(w, "upper", PL.CODES["2"], .5)
    assert w.did[:2] == [("D", 2, ""), ("one", 1, "")] and "put" not in kinds(w) and len(w.rack) == 17


@pytest.mark.parametrize("area", ["upper", "lower"])
@pytest.mark.parametrize("pid", ["1", "2", "3"])
def test_pairs_everywhere(monkeypatch, pid, area):
    """가로·세로, 위·아래 모두 2장 묶음이 제자리에 놓이고 손끝이 앞줄 블록 위를 지남."""
    w = go(monkeypatch, Triple((10, 10, 9)), pattern=pid, area=area)
    check(w, area, PL.CODES[pid], .5 if pid == "2" else 3.0)
    assert len(w.blocks) == 12 and len(w.rack) == 17 and "D" in kinds(w) and "put" not in kinds(w)
    assert w.max_force < 25 and all(t > WALL + 1.2 for t in w.tips) and all(t > top + 1.5 for t, top in w.cols), (w.tips, w.cols)


@pytest.mark.parametrize("pid", ["1", "2"])
@pytest.mark.parametrize("line", [0, 1])
def test_defect(monkeypatch, pid, line):
    """맨 위 3장 가운데 불량: 불량만 버리고, 붙은 2장은 한 번에, 떨어진 2장은 한 장씩."""
    w = go(monkeypatch, Triple(bad=[(line, 9)]), pattern=pid, area="upper")
    check(w, "upper", PL.CODES[pid], 3.0)                       # 한 장씩 놓는 마지막 줄은 남은 틈을 앞뒤로 나눔 (fit_x)
    assert len(w.junk) == 1 and len(w.blocks) == 12 and len(w.rack) == 17 and "put" not in kinds(w)
    assert w.did[0] == ("one", 1, "불량") and w.did[1] == (("D", 2, "") if line == 0 else ("one", 1, ""))


def test_defects_pile_up(monkeypatch):
    w = go(monkeypatch, Triple(bad=[(0, 9), (2, 8)]), pattern="2", area="upper")
    check(w, "upper", PL.CODES["2"], .5)
    assert len(w.junk) == 2 and "put" not in kinds(w) and len(w.rack) == 16


def test_no_room_on_plate(monkeypatch):
    """판이 차 있어도 불량만 버리므로 꺼내 둘 자리가 필요 없음."""
    w = go(monkeypatch, Triple(plate_free=False, bad=[(1, 8)]), pattern="3", area="lower")
    check(w, "lower", PL.CODES["3"], 3.0)
    assert len(w.junk) == 1 and "put" not in kinds(w)


def test_plate_height_wrong(monkeypatch):
    """꺼내 두는 바닥이 예상보다 2.7 mm 높아도 (12-28 17:25 실물) 닿은 자리에서 놓음."""
    w = Triple(bad=[(0, 9)])
    w.floor_err = 2.7
    go(monkeypatch, w, pattern="1", area="upper")
    check(w, "upper", PL.CODES["1"], 3.0)


def test_miss_then_again(monkeypatch):
    w = Triple()
    w.miss = 1
    go(monkeypatch, w, pattern="3", area="upper")
    check(w, "upper", PL.CODES["3"], 1.6)


def test_runs_out(monkeypatch):
    w = go(monkeypatch, Triple((2, 2, 2)), pattern="2", area="upper")
    assert len(w.blocks) == 6 and any("집을 수 있는 블록이 없음" in m for m in w.out)


def test_both_beds(monkeypatch):
    w = go(monkeypatch, Triple(), pattern="1", area="both")
    check(w, "upper", PL.CODES["1"], 1.6)
    check(w, "lower", PL.CODES["1"], 1.6)


HOLDING = {"불량을 버리러 가는 중": lambda w: w.held and w.held["junk"] and w.p[2] > 200 and not w.blocks,
           "2장을 든 채": lambda w: w.held and len(w.held["ids"]) == 2 and w.p[2] < 60 and w.p[0] > 330,
           "세로 한 장을 든 채": lambda w: w.held and len(w.held["ids"]) == 1 and w.p[2] < 60 and w.p[0] > 330,
           "3장을 든 채": lambda w: w.held and len(w.held["ids"]) == 3 and w.p[2] < 60 and w.p[0] > 330 and not on_road(*w.p[:2]),
           "놓은 바로 뒤": lambda w: not w.held and len(w.blocks) == 3 and w.p[2] < 60 and w.w > 80 and w.p[0] > 330,
           "집으러 가는 중": lambda w: not w.held and len(w.blocks) == 3 and w.p[0] < 330 and w.p[2] > 200}


@pytest.mark.parametrize("when", list(HOLDING))
def test_stop_and_go_on(monkeypatch, when):
    """어디서 정지해도 [시작]을 누르면 이어서 하고, 블록을 겹쳐 놓거나 빠뜨리지 않음."""
    from paving_task.hmi_link import StopJob
    singly = when in ("불량을 버리러 가는 중", "2장을 든 채", "세로 한 장을 든 채")     # 불량이 섞여 두 장, 한 장으로 나눠 놓는 길
    w = Triple(bad=[(0 if when == "2장을 든 채" else 1, 8 if when == "세로 한 장을 든 채" else 9)] if singly else ())

    class K(Answers):
        stopped = False

        def checkpoint(self):
            if not self.stopped and HOLDING[when](w):
                self.stopped = True
                raise StopJob("정지")
    k = K()
    try:
        run(monkeypatch, w, link=k, hmi=True, wait_hmi=True, stack="triple")
        assert k.stopped and k.starts >= 2 and not k.asked
        check(w, "lower", PL.CODES["3"], 3.0 if singly else 1.6)
        assert len(w.rack) == 18 - singly
    except BaseException:
        print("\n".join(w.out[-60:]))
        raise


def test_stock_goes_to_hmi(monkeypatch):
    w, seen = Triple((10, 10, 9)), []

    class K(Answers):
        def stock(self, i=None, count=None, failed=None, piles=None, **k):
            super().stock(i, count, failed)
            if piles is not None:
                seen.append(piles)
    k = K()
    run(monkeypatch, w, link=k, hmi=True, wait_hmi=True, stack="triple")
    assert k.counts[:4] == [(0, 10), (1, 10), (2, 9), (3, 0)] and seen[0][0]["layers"] == 10 and len(seen[0][0]["blocks"]) == 2
    import json
    json.dumps(seen)


def test_does_not_start_with_blocks_in_hand(monkeypatch):
    """블록을 문 채 노드를 껐다 켠 경우 (12-28 18:08 안전 정지 뒤)."""
    w = Triple()
    w.w = 77.8
    run(monkeypatch, w, hmi=False, wait_hmi=False, stack="triple")
    assert not w.did and not w.blocks and w.p[2] == 300.0 and any("블록을 문 폭" in m for m in w.out)


def test_fake_heights_do_not_look_like_gravel():
    """12-28 18:19 실물: 평평한 7번 칸 경계석 옆에 +228 mm 로 찍힌 점 몇 개 때문에 '31 mm 쌓임'으로 계속 쓸었음."""
    import numpy as np
    from paving_task import level as LV
    ar = LV.area_of({"x": (358.0, 659.0), "mid": (417.8, 151.8)})
    u, v = np.meshgrid(np.arange(.5, LV.N[0], 1.0), np.arange(.5, LV.N[1], 1.0), indexing="ij")
    P = np.stack([*(ar.to_base(np.stack([u, v], -1).reshape(-1, 2)).reshape(*u.shape, -1)[..., k] for k in (0, 1)), np.full(u.shape, 22.7)], -1)
    P[(abs(u - 163) < 4) & (abs(v - LV.N[1] + 9) < 3), 2] += 228.0
    z = LV.height_map(P, np.ones(u.shape, bool), ar)
    assert abs(z - 22.7).max() < .01
    assert not LV.check(z, ar, {"fx": 521.5, "fy": 152.1, "dir": "V", "gravel": 22.7})["bad"]
