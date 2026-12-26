"""학습한 정책(ppo.pt)으로 다음 쓸기 하나를 고른다. flatten_node 가 따로 실행한다. 로봇 명령은 만들지 않는다.

PYTHONPATH=패키지폴더 python3 -m paving_flatten.choose ppo.pt 입력.npz    → 마지막 줄에 쓸기 8개 값 (JSON)
ROS 의 파이썬에는 PyTorch 가 없고 numpy 버전도 달라, PyTorch 가 있는 파이썬으로 따로 돌린다.
실제 자갈에 맞추는 계산(cut_depth, gentle)도 여기 둔다. PyTorch 없이 쓸 수 있다.
입력: z (찍은 지도), n (지금까지 쓴 횟수), clear, dig, flip (1: 길이, 2: 폭, 3: 둘 다 뒤집어 묻고 답을 되돌린다)
"""
import json
import sys
from dataclasses import replace

import numpy as np

from . import sand_sim as sim
from .evaluate import WALLS

DEPTH = 3.2                                                            # 자갈이 날끝보다 더 파이는 깊이 (mm). 2026-12-24 실제 쓸기 11번의 가운데 값. 쓸기마다 0.4 mm 쯤 다르다
LEAST, GENTLE = 5.0, 10.0                                              # 한 번에 미는 양 (mL). 많이 밀면 날 앞의 더미가 벽보다 높아져 넘치고 스크래퍼가 손 안에서 돌아간다

RISK, SPILT = 0.4, 0.1                                                 # 믿은 것보다 RISK mm 더 깊이 파여도, 벽 위나 밖으로 새로 넘치는 양이 SPILT mL 를 넘지 않게 한다


def cut_depth(before, after, act):
    """쓸기 한 번의 전후 지도에서, 날이 깎고 지나간 가운데 칸의 면이 날끝보다 얼마나 낮은지 (mm). 깎은 칸이 적으면 None."""
    u, v = np.meshgrid(*((np.arange(n) + 0.5) * sim.CELL for n in sim.SHAPE), indexing="ij")
    (a, b), d = act[:2], np.subtract(act[2:4], act[:2])
    long = np.hypot(*d)
    if long < 50:
        return None
    t, side = ((u - a) * d[0] + (v - b) * d[1]) / long ** 2, np.abs((u - a) * d[1] - (v - b) * d[0]) / long
    tip = act[5] + (act[6] - act[5]) * t
    cut = (t > 0.12) & (t < 0.88) & (side < 25) & (before > tip - 2.5)                  # 실제로는 깎은 두께와 상관없이 날끝보다 3.0~3.3 mm 아래에 면이 남는다
    return float(np.median((tip - after)[cut])) if cut.sum() > 150 else None


def gentle(z, act, p, bed=lambda z, p: sim.Bed(z, WALLS, p)):
    """많이 밀거나 넘칠 것 같으면 날끝을 올린 쓸기. 넘칠 것 같아도 LEAST mL 는 민다 (자갈이 벽보다 높으면 조금은 넘칠 수밖에 없다). bed(지도, 자갈 성질): 벽까지 넣은 인도."""
    act, deep = np.array(act, float), bed(z, replace(p, dig=p.dig + RISK))
    had = sum(deep.amount())
    while True:
        push = sim.sweep(z, act, p)[1][0]
        if push <= LEAST or push <= GENTLE and sum(deep.push(act).amount()) - had <= SPILT:
            return act
        act[5:7] += 0.2


def flipped(act, flip):
    """길이(1), 폭(2) 방향으로 뒤집은 지도에서의 쓸기. 두 번 하면 제자리다."""
    a, size = np.array(act, float), np.array(sim.SHAPE) * sim.CELL
    if flip & 1:
        a[[0, 2]], a[4] = size[0] - a[[0, 2]], -a[4]
    if flip & 2:                                                       # 날의 +v 쪽 끝이 반대쪽 끝으로 바뀌므로 기울기도 뒤집힌다
        a[[1, 3]], a[4], a[7] = size[1] - a[[1, 3]], -a[4], -a[7]
    return a


def main():
    from .ppo import picker                                            # PyTorch 가 있어야 불러온다
    d = np.load(sys.argv[2])
    flip = int(d["flip"]) if "flip" in d else 0
    z, walls = d["z"].astype(float), WALLS
    if flip & 1:
        z, walls = z[::-1], walls[[1, 0, 2, 3]]
    if flip & 2:
        z, walls = z[:, ::-1], walls[[0, 1, 3, 2]]
    bed = sim.Bed(z.copy(), walls, sim.Params(clear=float(d["clear"]), dig=float(d["dig"])))
    act = picker(sys.argv[1], walls)(bed, int(d["n"]))
    act[5:7] += 0.02                                                   # 32비트 반올림 때문에 날끝 한도에 걸리지 않게 한다
    print(json.dumps(flipped(act, flip).tolist()))


if __name__ == "__main__":
    main()
