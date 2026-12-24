"""학습한 정책이 고른 쓸기를 평평해질 때까지 하나씩 승인받아 쓴다. 이동, 잡기, 쓸기, 안전 한도는 one_stroke 와 같다.

찍기 → 평평하면 끝 → 정책이 쓸기 하나를 고름 → 승인 → 집기, 쓸기, 반납, 다시 찍기 → 되풀이
ros2 run paving_flatten flatten --ros-args -p area:=lower -p bed:=bed.json -p handeye:=T_gripper2camera.npy -p policy:=ppo.pt -p python:=PyTorch가_있는_python3 [-p go:=true]

go 를 주지 않으면 첫 쓸기만 골라 저장하고 로봇을 움직이지 않는다.
go:=true 여도 쓸 때마다 이 터미널에서 y 를 눌러야 움직인다. 한 번의 승인은 쓸기 하나에만 쓴다.
"""
import json
import os
import subprocess
import sys
from dataclasses import replace

import numpy as np

from . import gripper, planner, sand_sim as sim, stroke_node
from .evaluate import WALLS

LAST = 15                        # 쓸기 횟수의 한도. 학습과 같음


class Flatten(stroke_node.OneStroke):
    def __init__(self):
        super().__init__("flatten")
        p = lambda name, default: self.declare_parameter(name, default).value
        self.policy, self.python = (os.path.expanduser(p(k, d)) for k, d in (("policy", ""), ("python", "python3")))
        self.start, self.clear = p("go", False), float(p("clear", stroke_node.CLEAR))

    def choose(self, z, n, p):
        """정책이 고른 쓸기 하나 [8]."""
        if not os.path.isfile(self.policy):
            raise RuntimeError(f"정책 파일 없음: {self.policy!r}")
        given = os.path.join(self.out, f"choose_{n + 1}.npz")
        np.savez_compressed(given, z=z, n=n, clear=p.clear, dig=p.dig)
        env = {k: v for k, v in os.environ.items() if k != "PYTHONPATH"}
        env |= {"PYTHONPATH": os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "CUDA_VISIBLE_DEVICES": "", "OMP_NUM_THREADS": "2"}
        r = subprocess.run([self.python, "-m", "paving_flatten.choose", self.policy, given], env=env, capture_output=True, text=True, timeout=60)
        if r.returncode:
            raise RuntimeError(f"정책 실행 실패: {r.stderr.strip()[-500:]}")
        return np.array(json.loads(r.stdout.strip().splitlines()[-1]))

    def approved(self, text):
        """터미널에서 y 를 눌러야 True. 답을 받을 수 없으면 False."""
        print(f"\n{text}\n비상정지에 손을 두고, 움직이려면 y, 끝내려면 다른 키를 누르고 Enter: ", end="", flush=True)
        answer = sys.stdin.readline().strip().lower()
        self.log(f"승인 답 {answer!r}")
        return answer == "y"

    def run(self):
        view = self.check()
        area, z, info, got = self.see("map_0")
        p, err, worst = sim.Params(clear=self.clear), 0.0, [planner.score(z)[1]]
        for n in range(LAST + 1):
            self.log(f"{n}번 쓴 뒤 블록 폭으로 평균 낸 높이의 최대 차이 {worst[-1]:.2f} mm (합격 {planner.LIMIT} 이하)")
            if planner.flat(z, planner.STOP):
                return self.log(f"평평함. 쓸기 {n}번, 최대 차이 {' -> '.join(f'{w:.1f}' for w in worst)} mm")
            if n == LAST:
                return self.log(f"{LAST}번 쓸어도 평평하지 않음. 최대 차이 {' -> '.join(f'{w:.1f}' for w in worst)} mm")
            self.place(f"map_{n}", area, info)
            act = self.choose(z, n, p)
            low, push = self.allow(z, act, p)
            bed = sim.Bed(z, WALLS, p)
            new = bed.push(act)
            spill = new.amount()[1] - bed.amount()[1]
            if spill > 0.1:
                raise RuntimeError(f"밖으로 {spill:.2f} mL 흘릴 것으로 계산됨")
            self.save(f"plan_{n + 1}", {"act": act.tolist(), "gripper_poses": gripper.from_stroke(act, area, side=self.side), "blade_side": self.side, "clear": p.clear, "dig": p.dig,
                                        "push_mL": push, "lowest_blade": low}, area, act, before=z, expect=new.z)
            text = (f"{n + 1}번째 쓸기: 길이 {act[0]:.0f} → {act[2]:.0f} mm, 폭 {act[1]:.0f} → {act[3]:.0f} mm, 날 {act[4]:.0f}도, 날끝 높이 {act[5]:.1f} → {act[6]:.1f} mm, 미는 양 {push:.1f} mL. "
                    f"예상 최대 차이 {worst[-1]:.2f} → {planner.score(new.z)[1]:.2f} mm. 그림 {self.out}/plan_{n + 1}.png")
            self.log(text)
            if not self.start:
                return self.log("로봇은 움직이지 않음. 그림을 확인한 뒤 움직이려면 -p go:=true")
            if len(worst) > 2 and min(worst[-2:]) >= min(worst[:-2]):
                self.log("주의: 두 번 이어서 나아지지 않음")
            if not self.approved(text + "\n스크래퍼를 집어 한 번 쓸고, 받침에 꽂고, 다시 찍습니다."):
                return self.log(f"작업자가 끝냄. 쓸기 {n}번")
            before, act_p = z, p
            area, z, info, got = self.stroke(act, area, view, info, got, f"map_{n + 1}")
            err = err + planner.dig_error(before, z, act, p)                     # 파고드는 깊이를 7번 시험(planner.run)과 같은 방법으로 맞춘다
            p = replace(p, dig=float(planner.DIGS[np.argmin(err)]))
            self.compare(f"result_{n + 1}", before, z, new.z, act, area, act_p)
            worst.append(planner.score(z)[1])


def main():
    return stroke_node.main(Flatten)
