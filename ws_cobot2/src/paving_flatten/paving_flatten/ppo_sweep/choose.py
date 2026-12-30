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

LEAST, GENTLE = 5.0, 10.0                                              # 한 번에 미는 양 (mL). 많이 밀면 날 앞의 더미가 벽보다 높아져 넘치고 스크래퍼가 손 안에서 돌아간다

RISK, SPILT = 0.4, 0.1                                                 # 믿은 것보다 RISK mm 더 깊이 파여도, 벽 위나 밖으로 새로 넘치는 양이 SPILT mL 를 넘지 않게 한다


def cut_depth(before, after, act):
    """쓸기 전보다 낮아진 칸에서 날끝 아래로 새로 파인 깊이(mm)를 잰다. 근거가 부족하면 None."""
    u, v = np.meshgrid(*((np.arange(n) + 0.5) * sim.CELL for n in sim.SHAPE), indexing="ij")
    (a, b), d = act[:2], np.subtract(act[2:4], act[:2])
    long = np.hypot(*d)
    if long < 50:
        return None
    # 각 칸을 날이 지난 시점 t와 날 중심에서의 거리 s로 바꿔 기울어진 날의 높이를 구한다.
    x, y = u - a, v - b
    yaw, tilt = np.radians([act[4], act[7]])
    du, dv = np.sin(yaw), np.cos(yaw)
    det = d[0] * dv - d[1] * du
    if abs(det) < 1e-6:
        return None
    t, s = (x * dv - y * du) / det, (d[0] * y - d[1] * x) / det
    tip = act[5] + (act[6] - act[5]) * t + s * np.tan(tilt)
    valid = np.isfinite(before) & np.isfinite(after)
    drop = np.subtract(before, after, out=np.zeros_like(tip), where=valid)
    # 날 경로에서 멀고 벽과 떨어진 칸의 촬영 간 차이로 잡음을 잰다.
    # 긴 쓸기로 비교할 곳이 없으면 12월 26일 경로 밖의 99백분위(약 1 mm)에 여유를 둔다.
    nearest = np.clip((x * d[0] + y * d[1]) / long ** 2, 0, 1)
    distance = np.hypot(x - nearest * d[0], y - nearest * d[1])
    length, width = np.array(sim.SHAPE) * sim.CELL
    far = valid & (distance > 55) & (u > 5) & (u < length - 5) & (v > 5) & (v < width - 5)
    noise = np.quantile(np.abs(drop[far]), 0.99) if far.sum() > 150 else 1.2
    cut = valid & (t > 0.12) & (t < 0.88) & (np.abs(s) < 25) & (drop > noise)
    if cut.sum() <= 150:
        return None

    # 원래 표면이 날끝까지 올라온 칸이 중앙 폭 한 줄 분량이면 그 칸에서 직접 잰다.
    # 부족하면 기존 틈은 빼고 각 칸의 실제 하강량까지만 인정한다.
    contact = cut & (before >= tip)
    if contact.sum() >= 50 / sim.CELL:
        cut = contact
    extra = np.minimum(tip[cut], before[cut]) - after[cut]
    return float(np.median(np.maximum(extra, 0.0)))


def gentle(z, act, p):
    """많이 밀거나 넘칠 것 같으면 날끝을 올린 쓸기. 넘칠 것 같아도 LEAST mL 는 민다 (자갈이 벽보다 높으면 조금은 넘칠 수밖에 없다)."""
    act, deep = np.array(act, float), sim.Bed(z, WALLS, replace(p, dig=p.dig + RISK))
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
