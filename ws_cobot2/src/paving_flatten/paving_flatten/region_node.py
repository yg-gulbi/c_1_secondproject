"""요청한 영역을 목표 높이로 고른다 (v2). 스크래퍼 잡기, 간격 맞추기, 쓸기, 다시 찍기, 멈추는 조건은 flatten 과 같다. docs/parts/flatten/design-v2.md

ros2 run paving_flatten flatten_region --ros-args -p request:=요청.json -p area:=lower -p bed:=bed.json -p handeye:=T_gripper2camera.npy [-p go:=true] [-p each:=false] [-p find:=true] [-p view:=...]
요청 (HMI 와 합의하기 전의 제안): {"kind": "fix", "region": {"center": [508.2, -120.4], "length": 150, "width": 80, "yaw": 0.3}, "exclude": [{"center": [400, -120.4], "length": 75, "width": 24, "yaw": 0}], "d": 7.5}
kind 가 check 면 찍고 판정만 한다. go 를 주지 않으면 계획과 첫 쓸기만 저장하고 로봇을 움직이지 않는다. 답은 실행 폴더의 answer.json 에 남긴다.
"""
import json
import os
from dataclasses import replace

import numpy as np
from ament_index_python.packages import get_package_share_directory

from . import flatten_node, gripper, region, repair, stroke_node
from .choose import DEPTH, cut_depth
from .flatten_node import DEEP, NEAR, SURE, Refused
from .height_map import transform

SAID = {"flat": "합격", "limit": "쓸기 횟수를 다 씀", "stuck": "더 나아지는 쓸기 없음", "no_room": "날이 들어갈 자리 없음", "short": "자갈이 모자라 합격할 수 없음", "extra": "자갈이 남아 합격할 수 없음"}


class FlattenRegion(flatten_node.Flatten):
    def __init__(self):
        super().__init__()
        p = lambda name, default: self.declare_parameter(name, default).value
        self.asked_file, self.machine = p("request", ""), p("machine", "") or os.path.join(get_package_share_directory("paving_flatten"), "config", "robot.json")

    # ---- 요청과 답
    def read(self):
        """요청과 로봇 설정. 맞지 않으면 ValueError."""
        with open(self.asked_file) as f:
            d = json.load(f)
        if (kind := d.get("kind", "fix")) not in ("fix", "check"):
            raise ValueError(f"요청의 kind 가 fix 나 check 가 아님: {kind!r}")
        return kind, *region.request(d), region.robot(self.machine)

    def answer(self, state, reason, **more):
        """HMI 에 줄 답을 파일로 남긴다."""
        self.log(f"답: {state}, {reason}")
        with open(os.path.join(self.out, "answer.json"), "w") as f:
            json.dump(dict(state=state, reason=reason, **more), f, ensure_ascii=False, indent=1)

    def told(self, z, n):
        """지금까지의 판정과 계획."""
        r = self.job.result(z)
        return dict({"pass": r["flat"]}, strokes=n, curb_z=round(self.top, 2), d=self.depth, target_z=round(r["target"], 2), level_z=round(r["level"], 2),
                    **{k: r[k] for k in ("worst_mm", "spots", "fill_mL", "remove_mL", "short_mL", "extra_mL", "lost_mm2", "judged_mm2", "zones")})

    # ---- 지도에서 할 일로
    def curb(self, folder, area, info):
        """연석 윗면의 높이."""
        points = np.load(os.path.join(self.out, folder, "raw.npz"))["points"].astype(float)
        return region.curb_top(area.to_local(transform(points, np.array(info["T_base_cloud"]))), area)

    def begin(self, area, z):
        """이 지도에서 할 일을 정한다. 인도가 옮겨져 찍혔으면 다시 불러 지금까지 쓴 횟수를 잇는다."""
        used = self.job.used if self.job and self.job.zones else 0
        self.area, self.job = area, repair.Job(region.task(area, self.want, self.blocks, self.top - self.depth, self.limits), z, self.top, np.random.default_rng(0))
        if self.job.zones:
            self.job.used = used

    def last_check(self, act, area):
        """벽을 피해 옮긴 뒤에도 블록과 NEAR 넘게 떨어져 있는지."""
        task = replace(self.job.task, area=area, blocks=[region.local(b, area) for b in self.blocks])
        if not repair.allowed(act[None], task, task.robot.params(clear=NEAR))[0]:
            raise Refused(f"벽을 피해 옮기면 블록에 {NEAR} mm 보다 가깝거나 작업 범위를 벗어남")

    # ---- 쓸기
    def one(self, n, z, area, p):
        """쓸기 하나를 골라 쓴다. 할 수 없는 쓸기면 그것을 빼고 다시 고른다. 반환 (실제로 쓴 쓸기 또는 None, 예상 지도)."""
        avoid, now = [], repair.ground(z, self.job.task, self.top, p)
        while len(avoid) < 4:
            act, note = self.job.next(z, p, avoid)
            if act is None:
                return None, z
            try:
                try:
                    low, push = self.allow(z, act, p)
                except RuntimeError as e:
                    raise Refused(str(e)) from None
                new = now.push(act)
                worst = [float(self.job.task.worst(q)) for q in (z, new.z)]
                self.note(self.save, f"plan_{n + 1}", {"act": act.tolist(), "gripper_poses": gripper.from_stroke(act, area, side=self.side), "blade_side": self.side, "clear": p.clear, "dig": p.dig, "push_mL": push, "lowest_blade": low,
                                                       "worst_mm": worst, "spill_mL": sum(new.amount()) - sum(now.amount()), **note}, area, act, before=z, expect=new.z)
                text = (f"{n + 1}번째 쓸기 ({note['kind']} 후보, 점수 {note['score'][0]} → {note['score'][1]}): {'길이' if act[4] == region.LENGTH else '폭'} 방향, 길이 {act[0]:.0f} → {act[2]:.0f} mm, 폭 {act[1]:.0f} → {act[3]:.0f} mm, "
                        f"날끝 높이 {act[5]:.1f} → {act[6]:.1f} mm, 미는 양 {push:.1f} mL. 목표와의 최대 차이 {worst[0]:.2f} → {worst[1]:.2f} mm 예상. 그림 {self.out}/plan_{n + 1}.png")
                return self.do(n, act, area, text), new.z
            except Refused as e:
                avoid.append(act)
                self.log(f"이 쓸기는 하지 않음: {e}")
        raise RuntimeError("고른 쓸기 네 개를 모두 할 수 없음")

    # ---- 순서
    def loop(self):
        try:
            kind, self.want, self.blocks, self.depth, self.limits = self.read()
        except (OSError, ValueError) as e:
            return self.answer("rejected", str(e))
        area, z, info, got, self.first = self.look("map_0")
        self.job = None
        try:
            self.top = self.curb(self.first, area, info)
            self.begin(area, z)
        except ValueError as e:
            return self.answer("rejected", str(e))
        job = self.job
        self.log(f"연석 윗면 {self.top:.2f} mm, d {self.depth:g} mm, 목표 {job.task.target:.2f} mm, 작업 높이 {job.plan.level:.2f} mm, 옮길 일 {job.plan.work:.0f} mL mm, 닿지 않는 넓이 {job.result(z)['lost_mm2']} mm², 구역 {job.zones}")
        self.note(self.plan_picture, z)
        if kind == "check":
            return self.answer("done", "판정만 함", **self.told(z, 0))
        n, p, depth = 0, job.task.robot.params(dig=DEPTH), [DEPTH] * SURE
        while True:
            self.log(f"{n}번 쓴 뒤 목표와의 최대 차이 {self.job.task.worst(z):.2f} mm (합격 {region.LIMIT} 이하)")
            act, expect = self.one(n, z, area, p)
            if act is None:
                why = self.job.why
                return self.answer("done" if why in ("flat", "short", "extra") else "failed" if why else "running", SAID.get(why, "계획만 했거나 작업자가 끝냄"), **self.told(z, n))
            self.stage = "복귀"
            self.go(self.view)
            before, used = z, p
            area, z, info, got, name = self.look(f"map_{n + 1}", (info, got))
            n += 1
            cut = cut_depth(before, z, act)
            depth += [cut] if cut is not None else []
            p = replace(p, dig=float(np.clip(np.mean(depth), *DEEP)))
            self.log(f"자갈이 날끝보다 {'잴 수 없음' if cut is None else f'{cut:.1f} mm'} 더 파임 (믿은 깊이 {used.dig:.1f}). 다음에는 {p.dig:.1f} mm 로 봄")
            self.note(self.compare, f"result_{n}", before, z, expect, act, area, used)
            self.note(self.spilled, name, area)
            if area != self.area:
                self.begin(area, z)

    def plan_picture(self, z):
        """목표와의 차이, 옮길 양, 쓸지 않는 곳을 그린다."""
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        repair.picture(os.path.join(self.out, "job.png"), self.job.task, z, self.job.plan)
        plt.close("all")


def main():
    return stroke_node.main(FlattenRegion)
