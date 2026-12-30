"""인도 전체 요청을 PPO 전체 쓸기(ppo_sweep)로 하고 v2 와 같은 형식으로 답한다. docs/branches/ppo-통합용.md

serve_node 가 만든다. 한 번 쓸 때마다 PPO 가 다음 쓸기 하나를 고르고, 내리기 전에 벽 간격을 잰다. 합격은 ppo_sweep/rolling.finished 다.
쓸기에 쓰는 값은 2026-12-30 합격한 실기(아래쪽 5회, 위쪽 12회)와 같게 여기서 정한다 (SAME). launch 의 find, pick 과 요청의 last 는 v2 에만 쓴다.
handeye, blade_side, go, out 은 flatten_serve 에 준 값을 받는다. 더 있는 것: policy (기본 models/ppo_sweep.pt), python (PyTorch 가 있는 파이썬, 기본 python3).
"""
import json
import os
import threading
import time

import numpy as np
from ament_index_python.packages import get_package_share_directory
from dsr_msgs2 import srv

from .ppo_sweep import flatten_node, grasp, planner, rolling, sand_sim as sim, stroke_node
from .region_node import SAID
from .stroke_node import Halted

FAR_LOOSE = 7.5                  # 받침을 멀리서 찾을 때 깊이로 잰 크기와 도면의 차이 (mm, 원래 4.5). 검은 손잡이 폭이 17.6~20 mm 로 좁게 나온다 (2026-12-30 실기)
SAME = dict(mode="rolling", measure=True, find=True, pick=stroke_node.PICK, descent_speed=20.0, sweep_speed=30.0, max_strokes=15, clear=2.4, edges=False, pipeline=False, held=False)
CELLS = 4                        # HMI 로 보낼 지도: 2 mm 의 4칸 = 8 mm


def whole(d):
    """PPO 로 할 요청인지. PPO 는 인도 전체를 제 평균 높이로 고르는 것만 배웠다. 영역, 피할 블록, 정한 높이(d), 판정만은 v2 가 한다."""
    return d.get("kind", "fix") == "fix" and d.get("area") is not None and not any(d.get(k) for k in ("region", "exclude")) and d.get("d") is None


class FlattenPPO(flatten_node.Flatten):
    def __init__(self, request):
        share = get_package_share_directory("paving_flatten")
        self.request, self.tell, self.halt = request, lambda **_: None, threading.Event()
        self.policy_file = os.path.join(share, "models", "ppo_sweep.pt")
        super().__init__()
        p = lambda name, default: self.declare_parameter(name, default).value
        self.areas = None if p("bed", "") else p("areas", "") or os.path.join(share, "config", "areas.json")
        self.here, self.dock_view = None, None                          # 고른 인도의 (이름, bed 파일), 받침이 보이는 자세 (위쪽 인도만)
        self.last_map, self.fresh, self.strokes = None, False, 0         # 마지막으로 찍은 (구역, 지도), 찍은 뒤 아직 알리지 않았는지, 쓴 횟수

    def declare_parameter(self, name, value=None, *a, **k):
        """실기와 같아야 하는 값은 launch 에서 v2 용으로 준 값이 있어도 SAME 을 쓴다."""
        if name in SAME:
            k["ignore_override"] = True
        return super().declare_parameter(name, SAME.get(name, self.policy_file if name == "policy" else value), *a, **k)

    # ---- 어느 인도인지
    def pick_area(self):
        name = self.request["area"]
        if self.areas is None:
            return
        with open(self.areas) as f:
            known = {k: v for k, v in json.load(f).items() if k != "note"}
        if name not in known:
            raise ValueError(f"area 는 {', '.join(known)} 가운데 하나: {name!r}")
        mine, bed = known[name].get("ppo", known[name]), os.path.join(self.out, "bed.json")
        with open(bed, "w") as f:
            json.dump(mine["bed"], f, indent=1)
        self.here, self.joints = (name, bed), np.array(mine["view"], float)
        if name != "lower":
            self.dock_view = known["lower"].get("ppo", known["lower"])["view"]
        self.log(f"인도 {name} {mine['bed']}")

    def aim(self, node):
        if hasattr(node, "pick"):                                      # 받침 찾기. launch 의 pick 은 v2 용이다
            node.pick = list(SAME["pick"])
        elif self.here:
            node.area_name, node.bed = self.here

    def run(self):
        try:
            self.pick_area()
        except (OSError, ValueError, KeyError) as e:
            return self.tell(state="rejected", reason=str(e))
        try:                                                           # 움직이기 전에 정책이 실제로 답하는지 본다
            self.choose(sim.terrain(np.random.default_rng(3), 22.5), 0, sim.Params(clear=self.clear))
        except Exception as e:
            raise RuntimeError(f"PPO 를 쓸 수 없어 움직이지 않음 (policy {self.policy}, python {self.python}): {e}") from e
        super().run()

    # ---- 정지 요청: 움직이는 동안은 힘을 볼 때마다, 멈춰 있을 때는 다음에 움직이기 전에 본다
    def state(self):
        self.stopped()
        return super().state()

    def grip(self, command):
        self.stopped()
        return super().grip(command)

    def stopped(self):
        if self.halt.is_set():
            raise Halted("정지 요청을 받음")

    # ---- 집기: 위쪽 인도에서는 받침이 화면 밖이라 아래쪽 찍는 자리로 간 뒤 찾는다
    def pick(self):
        if self.dock_view:
            self.stage = "받침이 보이는 자리로"
            there = [float(v) for v in self.ask(srv.Fkin, "motion/fkin", pos=[float(v) for v in self.dock_view]).conv_posx]
            if not np.isfinite(there).all() or there[2] < stroke_node.TRAVEL:
                raise RuntimeError("받침을 보는 자리 계산 오류")
            self.go(there)
            self.settle()
        super().pick()

    def settle(self):
        """팔이 1초 동안 그대로일 때까지 기다린다. 도착 직후 0.2~0.3 mm 더 움직여 촬영이 거절됐다 (2026-12-30 실기)."""
        end, calm, last = time.monotonic() + 8, time.monotonic(), self.state()[0]
        while time.monotonic() < end:
            time.sleep(0.1)
            now = self.state()[0]
            if max(stroke_node.gap(now, last)) > 0.05:
                calm, last = time.monotonic(), now
            elif time.monotonic() - calm >= 1:
                return
        raise RuntimeError("받침을 보는 자리에서 팔이 멈추지 않음")

    def search(self, name, last=True):
        """멀리서 찾을 때만 크기 한도를 넓힌다. 바로 위에서는 원래 한도로 다시 확인한다."""
        kept = grasp.LOOSE
        grasp.LOOSE = kept if last else FAR_LOOSE
        try:
            return super().search(name, last)
        finally:
            grasp.LOOSE = kept

    # ---- 답
    def look(self, name, last=None):
        got = super().look(name, last)
        self.last_map, self.fresh = got[:2], True
        return got

    def map_msg(self, z, area):
        """평균 높이와의 차이를 8 mm 칸으로 줄인 지도와 인도 자리 (region_node.map_msg 와 같은 형식)."""
        m = z.reshape(z.shape[0] // CELLS, CELLS, z.shape[1] // CELLS, CELLS).mean((1, 3)) - level(z)
        return {"cell": sim.CELL * CELLS, "d": np.round(m, 1).tolist(),
                "geom": {"center": [round(float(c), 2) for c in area.center], "length": float(area.length), "width": float(area.width), "yaw": round(float(area.yaw), 3)}}

    def judge(self, n, z, area):
        self.tell(state="running", reason="", strokes=n, phase="judge", worst_mm=worst(z), measured=self.fresh, target_z=round(level(z), 2),
                  limit=self.max_strokes, **({"map": self.map_msg(z, area)} if self.fresh else {}))
        self.fresh = False

    def one(self, n, z, area, p):
        self.judge(n, z, area)
        act = super().one(n, z, area, p)
        if act is not None:
            self.strokes = n + 1
        return act

    def save(self, name, info, area, act, **maps):
        super().save(name, info, area, act, **maps)
        if name.startswith("plan_"):
            a, b = area.to_base([[act[0], act[1]], [act[2], act[3]]])
            self.tell(state="running", reason="", strokes=self.strokes, phase="sweep", next=[round(float(v), 1) for v in (*a[:2], *b[:2])],
                      expect=self.map_msg(maps["expect"], area), worst_mm=worst(maps["before"]), expect_mm=worst(maps["expect"]), measured=False)

    def rolling_loop(self):
        super().rolling_loop()
        area, z = self.last_map
        flat = rolling.finished(z)
        if self.fresh:                                                 # 마지막 지도. 여기까지 왔으면 합격이거나 한도다
            self.judge(self.strokes, z, area)
            state, reason = ("done", SAID["flat"]) if flat else ("failed", SAID["limit"])
        else:
            state, reason = "running", "계획만 함"
        more = dict(strokes=self.strokes, worst_mm=worst(z), small_mm=round(float(np.abs(rolling.small(z)).max()), 2), target_z=round(level(z), 2),
                    limit=self.max_strokes, method="ppo", target_from="region_mean", judged_mm2=int(z[1:-1, 1:-1].size * sim.CELL ** 2))
        with open(os.path.join(self.out, "answer.json"), "w") as f:
            json.dump(dict(state=state, reason=reason, **{"pass": flat}, **more), f, ensure_ascii=False, indent=1)
        self.log(f"답: {state}, {reason}")
        self.tell(state=state, reason=reason, **{"pass": flat}, **more)


def level(z):
    """합격을 볼 때의 기준 높이 (planner.score 와 같음)."""
    return float(z[1:-1, 1:-1].mean())


def worst(z):
    return round(float(planner.score(z)[1]), 2)
