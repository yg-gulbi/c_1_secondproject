"""학습한 정책(ppo.pt)으로 다음 쓸기 하나를 고른다. flatten_node 가 따로 실행한다. 로봇 명령은 만들지 않는다.

PYTHONPATH=패키지폴더 python3 -m paving_flatten.choose ppo.pt 입력.npz    → 마지막 줄에 쓸기 8개 값 (JSON)
ROS 의 파이썬에는 PyTorch 가 없고 numpy 버전도 달라, PyTorch 가 있는 파이썬으로 따로 돌린다.
입력: z (찍은 지도), n (지금까지 쓴 횟수), clear, dig
"""
import json
import sys

import numpy as np

from . import sand_sim as sim
from .evaluate import WALLS
from .ppo import picker


def main():
    d = np.load(sys.argv[2])
    bed = sim.Bed(d["z"].astype(float), WALLS, sim.Params(clear=float(d["clear"]), dig=float(d["dig"])))
    print(json.dumps(picker(sys.argv[1], WALLS)(bed, int(d["n"])).tolist()))


if __name__ == "__main__":
    main()
