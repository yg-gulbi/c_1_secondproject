"""지정한 영역만 쓸기. 길이 방향과 폭 방향으로만 민다 (대각선 없음). 로봇 명령은 만들지 않는다.

영역과 블록 자리는 (길이 시작, 길이 끝, 폭 시작, 폭 끝) mm. docs/parts/flatten/repair.md
python3 -m paving_flatten.repair --area 100 200 0 80 --out 폴더 [--map map.npz] [--height 22.5] [--block 0 75 0 80] [--seed 0]
"""
import argparse
import json
import os
from dataclasses import replace
from datetime import datetime

import numpy as np
from scipy.ndimage import uniform_filter1d

from . import planner, sand_sim as sim

LENGTH, WIDTH = 0.0, 90.0                                              # 날 각도. 0 이면 길이 방향, 90 이면 폭 방향으로 민다
REACH = 80.0                                                           # 영역 밖 이 거리의 자갈까지 끌어온다 (mm)
PUSH = 12.0                                                            # 계획에서 한 번에 미는 양의 상한 (mL). 실제 한도 15 에 여유를 둔 값이지만 날이 깊이 파고들면 넘을 수 있다 (300개 중 1개)
FAR = 5.0                                                              # 내리기 전에 옮길 수 있는 양 (mm). 카메라와 로봇의 옆 방향 차이가 2~3 mm
TURN = 0.3                                                             # 시작점과 끝점에서 잰 날 각도의 차이 한도 (도)
RIM = 3                                                                # 벽 옆 띠의 폭 6 mm (칸)
SIDE = 3.0                                                             # 점수에서 벽 옆 띠의 무게
N = 12                                                                 # 블록 폭 24 mm


def cells(area):
    """영역의 칸 범위. 날이 닿지 않는 벽 옆 한 칸은 뺀다."""
    a = np.asarray(area, float)
    if a.shape != (4,) or not np.isfinite(a).all() or (a < 0).any() or a[1] > planner.SIZE[0] + 1 or a[3] > planner.SIZE[1] + 1:
        raise ValueError(f"영역이 인도 밖: {area}")
    u0, u1, v0, v1 = np.round(a / sim.CELL).astype(int)
    s = slice(max(u0, 1), min(u1, sim.SHAPE[0] - 1)), slice(max(v0, 1), min(v1, sim.SHAPE[1] - 1))
    if min(k.stop - k.start for k in s) < N:
        raise ValueError(f"영역은 가로세로 {N * sim.CELL:.0f} mm 이상이어야 함 (벽 옆 한 칸 제외): {area}")
    return s


def windows(e):
    """24 mm 네모로 평균 낸 값. 네모가 모두 안에 들어가는 자리만."""
    c = np.pad(e, [(0, 0)] * (e.ndim - 2) + [(1, 0), (1, 0)]).cumsum(-1).cumsum(-2)
    return (c[..., N:, N:] - c[..., :-N, N:] - c[..., N:, :-N] + c[..., :-N, :-N]) / N ** 2


def off(z, area, height=None):
    """영역 안의 높이가 기준에서 벗어난 양. 기준을 주지 않으면 영역의 평균."""
    e = z[(..., *cells(area))]
    return e - (e.mean((-2, -1), keepdims=True) if height is None else height)


def edges(z, area, height=None):
    """영역이 닿은 벽 옆 RIM 칸 폭의 띠를 벽을 따라 24 mm 씩 평균 낸 높이가 기준에서 벗어난 양 [..., 자리]. 벽에 닿지 않으면 빈 배열."""
    s = cells(area)
    ref = z[(..., *s)].mean((-2, -1))[..., None] if height is None else height
    out = []
    for k, n in enumerate(sim.SHAPE):
        for near, strip in ((s[k].start <= 1, slice(0, RIM)), (s[k].stop >= n - 1, slice(n - RIM, n))):
            if near:
                line = z[(..., strip, s[1])].mean(-2) if k == 0 else z[(..., s[0], strip)].mean(-1)
                c = np.concatenate([np.zeros((*line.shape[:-1], 1)), line.cumsum(-1)], -1)
                out.append((c[..., N:] - c[..., :-N]) / N - ref)
    return np.concatenate(out, -1) if out else np.zeros((*z.shape[:-2], 0))


def worst(z, area, height=None):
    """24 mm 네모 평균과 벽 옆 띠 평균 가운데 기준에서 가장 많이 벗어난 양."""
    return np.maximum(np.abs(windows(off(z, area, height))).max((-2, -1)), np.abs(edges(z, area, height)).max(-1, initial=0))


def cost(z, area, height=None):
    e = off(z, area, height)
    c = np.sqrt((e ** 2).mean((-2, -1)))
    for size in (11, 21):
        b = uniform_filter1d(uniform_filter1d(e, size, axis=-1, mode="reflect"), size, axis=-2, mode="reflect")
        c = c + 3 * np.sqrt((b ** 2).mean((-2, -1)))
    e = edges(z, area, height)
    if e.shape[-1]:
        c = c + SIDE * np.sqrt((e ** 2).mean(-1))
    return c + worst(z, area, height)


def straight(a, way):
    """날을 way 로 두고 그 방향으로만 움직이는 쓸기."""
    a = np.array(a, float)
    a[:, 4] = way
    k = 1 if way == LENGTH else 0                                      # 움직이지 않는 축
    a[:, k + 2] = a[:, k]
    return sim.limit(a)


def candidates(rng, way, area, height, n=300):
    a, box = np.zeros((n, 8)), np.reshape(area, (2, 2)).astype(float)
    k = 0 if way == LENGTH else 1                                      # 움직이는 축
    a[:, k], a[:, k + 2] = rng.uniform(box[k, 0] - REACH, box[k, 1] + REACH, (2, n))
    a[:, 1 - k] = rng.uniform(box[1 - k, 0] - 30, box[1 - k, 1] + 30, n)
    a[:, 5:7] = height + rng.uniform(-1, 3, (n, 1))
    a[:, 6] += rng.uniform(-1.5, 1.5, n) * (rng.random(n) < 0.5)
    a[:, 7] = rng.uniform(-1.5, 1.5, n) * (rng.random(n) < 0.5)
    return straight(a, way)


def clear(acts, blocks, p=sim.Params()):
    """날이 지나는 자리가 블록에서 p.clear 이상 떨어졌는지."""
    a = np.atleast_2d(acts)
    along = a[:, 4] == LENGTH
    half = np.column_stack([np.where(along, p.half_thick, p.blade / 2), np.where(along, p.blade / 2, p.half_thick)]) + p.clear
    lo, hi = np.minimum(a[:, :2], a[:, 2:4]) - half, np.maximum(a[:, :2], a[:, 2:4]) + half
    ok = np.ones(len(a), bool)
    for u0, u1, v0, v1 in blocks:
        ok &= (hi[:, 0] <= u0) | (lo[:, 0] >= u1) | (hi[:, 1] <= v0) | (lo[:, 1] >= v1)
    return ok


def adjust(act, start, end):
    """내리기 전에 시작점과 끝점을 함께 옮긴 쓸기. 반환 (쓸기 또는 None, 이유).

    start, end: 시작점과 끝점 위에서 잰 날끝의 어긋남 (길이 mm, 폭 mm, 각도). 실제 자리 - 계획한 자리.
    잴 수 없거나(None, nan) FAR 보다 많이 옮겨야 하거나 두 곳의 각도가 다르면 내리지 않는다.
    """
    if start is None or end is None or not np.isfinite([start, end]).all():
        return None, "날이나 벽을 재지 못함"
    d = np.array([start, end], float)
    if np.hypot(d[:, 0], d[:, 1]).max() > FAR:
        return None, f"{np.hypot(d[:, 0], d[:, 1]).max():.1f} mm 옮겨야 함 (한도 {FAR:.0f})"
    if np.ptp(d[:, 2]) > TURN:
        return None, f"시작점과 끝점의 날 각도가 {np.ptp(d[:, 2]):.2f}도 다름 (한도 {TURN})"
    a = np.array(act, float)
    a[:2] -= d[0, :2]
    a[2:4] -= d[1, :2]
    a[4] -= d[:, 2].mean()
    return a, ""


def covered(blocks):
    """블록이 조금이라도 덮은 칸."""
    m = np.zeros(sim.SHAPE, bool)
    for u0, u1, v0, v1 in blocks:
        m[int(u0 // sim.CELL):int(np.ceil(u1 / sim.CELL)), int(v0 // sim.CELL):int(np.ceil(v1 / sim.CELL))] = True
    return m


def make(z, walls, blocks=(), p=sim.Params()):
    """블록 윗면을 벽처럼 넣은 Bed. 블록 자리의 z 는 블록 윗면 높이다."""
    bed, m = sim.Bed(z, walls, p), covered(blocks)
    bed.floor[bed.inside][m] = z[m]
    return bed


def choose(bed, area, blocks, rng, height=None, push_max=PUSH, look=6):
    """다음 쓸기 하나. 반환 (쓸기 또는 None, 이유)."""
    z, p = bed.z, bed.p
    now = float(cost(z, area, height))
    level = float(z[cells(area)].mean()) if height is None else height
    before = sum(bed.amount())
    room = False

    def rate(acts):
        ok = clear(acts, blocks, p) & sim.fits(acts, p=p)
        nonlocal room
        room |= bool(ok.any())
        out = np.full(len(acts), np.inf)
        if ok.any():
            new, peak = sim.sweep(z, acts[ok], p)
            out[ok] = np.where(peak <= push_max, cost(new, area, height), np.inf)
        return out

    best = None
    for way in (LENGTH, WIDTH):                                        # 두 방향을 모두 보고 더 나은 쪽을 고른다
        a = candidates(rng, way, area, level + p.dig)
        c = rate(a)
        good = a[np.argsort(c)[:10]]
        b = straight((good[:, None] + rng.normal(size=(len(good), 20, 8)) * [15, 8, 15, 8, 0, 0.4, 0.4, 0.3]).reshape(-1, 8), way)
        a, c = np.concatenate([a, b]), np.concatenate([c, rate(b)])
        pick = []
        for i in np.argsort(c):
            if not np.isfinite(c[i]) or len(pick) == look:
                break
            if all(np.abs(a[i] - a[k])[:5].max() > 15 for k in pick):
                pick.append(i)
        for i in pick:
            new = bed.push(a[i])
            w = float(cost(new.z, area, height)) + 10 * (sum(new.amount()) - before)      # 벽이나 블록 위, 밖으로 나간 자갈
            if w < now - 1e-3 and (best is None or w < best[0]):
                best = w, a[i]
    if best:
        return best[1], ""
    return None, "stuck" if room else "no_room"


def run(world, see, walls, area, rng, height=None, blocks=(), max_strokes=15, measure=None):
    """영역이 합격할 때까지 한 번 쓸고 다시 찍는다. world 와 see 는 planner.run 과 같다. 반환 (쓸기 목록, 끝난 world, 결과).

    measure(쓸기) 는 시작점과 끝점 위에서 잰 날끝의 어긋남 두 개. 주면 adjust 로 옮긴 쓸기를 world.push 에 넘기고, 옮길 수 없으면 내리지 않고 멈춘다.
    """
    target, m = cells(area), covered(blocks)
    if m[target].any():
        raise ValueError("영역이 블록과 겹침")
    p, first, acts, err, why, note = sim.Params(), see(world), [], 0.0, "limit", ""
    z = first
    if height is not None and z[~m].mean() < height - planner.LIMIT:
        why = "short"
    while why != "short":
        if worst(z, area, height) <= planner.STOP:
            why = "flat"
            break
        if len(acts) == max_strokes:
            break
        act, no = choose(make(z, walls, blocks, p), area, blocks, rng, height)
        if act is None:
            why = no
            break
        go = act
        if measure:
            go, note = adjust(act, *measure(act))
            if go is None:
                why = "align"
                break
        world = world.push(go)
        before, z = z, see(world)
        err = err + planner.dig_error(before, z, act, p)
        p = replace(p, dig=float(planner.DIGS[np.argmin(err)]))
        acts.append(act)
    ring = ~m
    ring[target] = False
    d = np.where(ring, z - first, 0)
    need = 0.0 if height is None else max(0.0, float((height - first[~m]).sum()) * sim.CELL ** 2 / 1000)
    return acts, world, dict(why=why, note=note, strokes=len(acts), before=float(worst(first, area, height)), after=float(worst(z, area, height)),
                             outside=[float(d.min()), float(d.max())], short_mL=need)


def name(act):
    return "길이" if act[4] == LENGTH else "폭"


def picture(path, before, after, acts, area, blocks, height):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams["font.family"] = ["Noto Sans CJK JP", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    ref = float(before[cells(area)].mean()) if height is None else height
    fig, ax = plt.subplots(2, 1, figsize=(10, 6), layout="constrained")
    for x, z, t in zip(ax, (before, after), ("쓸기 전과 쓸 순서", f"쓸기 {len(acts)}번 뒤")):
        im = x.imshow(np.ma.masked_array(z - ref, covered(blocks)).T, origin="lower", extent=(0, 304, 0, 80), cmap="RdBu_r", vmin=-5, vmax=5)
        x.add_patch(plt.Rectangle((area[0], area[2]), area[1] - area[0], area[3] - area[2], fill=False, lw=2, ec="k"))
        for u0, u1, v0, v1 in blocks:
            x.add_patch(plt.Rectangle((u0, v0), u1 - u0, v1 - v0, fc="0.6", ec="0.3"))
        x.set(title=f"{t} · 검은 네모: 입력한 영역, 회색: 블록 · 영역 안 최대 차이 {worst(z, area, height):.2f} mm", xlabel="길이 (mm)", ylabel="폭 (mm)")
    for i, a in enumerate(acts):
        ax[0].annotate("", a[2:4], a[:2], arrowprops=dict(arrowstyle="->", lw=2))
        ax[0].text(*a[:2], str(i + 1), fontsize=12, weight="bold")
    fig.colorbar(im, ax=ax, label="기준 높이와의 차이 (mm)", shrink=0.7)
    fig.savefig(path, dpi=100)
    plt.close(fig)


def main():
    from .evaluate import NOISE, WALLS
    ap = argparse.ArgumentParser(description="지정한 영역만 쓰는 시뮬레이션")
    ap.add_argument("--area", nargs=4, type=float, required=True, metavar=("길이시작", "길이끝", "폭시작", "폭끝"))
    ap.add_argument("--block", nargs=4, type=float, action="append", default=[], help="블록이 놓인 자리. 여러 번 줄 수 있다")
    ap.add_argument("--height", type=float, help="맞출 높이 (BASE mm). 비우면 영역의 지금 평균")
    ap.add_argument("--map", help="height_map 이 저장한 map.npz. 비우면 무작위 지형")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, "run.log"), "a", buffering=1) as log:
        def say(text):
            print(text, flush=True)
            log.write(f"{datetime.now().astimezone().isoformat(timespec='seconds')} {text}\n")
        say(f"시작 {vars(a)} walls={WALLS.tolist()} {sim.Params()}")
        try:
            rng = np.random.default_rng(a.seed)
            z = load(a.map) if a.map else sim.terrain(rng, 22.5)
            world = make(z, WALLS, a.block)
            acts, end, r = run(world, lambda b: b.z + rng.normal(0, NOISE, b.z.shape), WALLS, a.area, rng, a.height, a.block)
            for i, s in enumerate(acts):
                say(f"{i + 1}번 {name(s)} 방향 ({s[0]:.0f}, {s[1]:.0f}) → ({s[2]:.0f}, {s[3]:.0f}) mm, 날 높이 {s[5]:.1f} → {s[6]:.1f} mm, 기울기 {s[7]:.1f}°")
            say(f"결과 {r}")
            with open(os.path.join(a.out, "result.json"), "w") as f:
                json.dump(dict(r, area=a.area, blocks=a.block, height=a.height, acts=[s.tolist() for s in acts]), f, ensure_ascii=False, indent=1)
            picture(os.path.join(a.out, "result.png"), z, end.z, acts, a.area, a.block, a.height)
        except Exception as e:
            say(f"오류 {e!r}")
            raise
        finally:
            say("종료")


def load(path):
    """height_map 노드의 map.npz → 152 x 40 칸."""
    with np.load(path) as f:
        z = f["plan_z"]
    if z.shape != sim.SHAPE or not np.isfinite(z).all():
        raise ValueError(f"지도 크기나 값이 맞지 않음: {z.shape}")
    return z


if __name__ == "__main__":
    main()
