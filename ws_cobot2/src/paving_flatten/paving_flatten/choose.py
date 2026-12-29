"""많이 밀거나 넘칠 쓸기의 날끝을 올린다."""
from dataclasses import replace

import numpy as np

from . import sand_sim as sim
from .evaluate import WALLS

LEAST, GENTLE = 5.0, 10.0                                              # 한 번에 미는 양 (mL). 많이 밀면 날 앞의 더미가 벽보다 높아져 넘치고 스크래퍼가 손 안에서 돌아간다

RISK, SPILT = 0.4, 0.1                                                 # 믿은 것보다 RISK mm 더 깊이 파여도, 벽 위나 밖으로 새로 넘치는 양이 SPILT mL 를 넘지 않게 한다


def gentle(z, act, p, bed=lambda z, p: sim.Bed(z, WALLS, p)):
    """많이 밀거나 넘칠 것 같으면 날끝을 올린 쓸기. 넘칠 것 같아도 LEAST mL 는 민다 (자갈이 벽보다 높으면 조금은 넘칠 수밖에 없다). bed(지도, 자갈 성질): 벽까지 넣은 인도."""
    act, deep = np.array(act, float), bed(z, replace(p, dig=p.dig + RISK))
    had = sum(deep.amount())
    while True:
        push = sim.sweep(z, act, p)[1][0]
        if push <= LEAST or push <= GENTLE and sum(deep.push(act).amount()) - had <= SPILT:
            return act
        act[5:7] += 0.2
