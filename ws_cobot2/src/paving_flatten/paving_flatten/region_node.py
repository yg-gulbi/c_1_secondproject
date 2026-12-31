"""요청한 영역을 목표 높이로 고른다 (v2). 스크래퍼 잡기, 간격 맞추기, 쓸기, 다시 찍기, 멈추는 조건은 flatten_node 에 있다. docs/parts/flatten/design-v2.md

ros2 run paving_flatten flatten_region --ros-args -p request:=요청.json -p handeye:=T_gripper2camera.npy [-p go:=true] [-p each:=false] [-p find:=true] [-p view:=...]
요청 (HMI 와 합의하기 전의 제안): {"kind": "fix", "region": {"center": [508.2, -120.4], "length": 150, "width": 80, "yaw": 0.3}, "exclude": [{"center": [400, -120.4], "length": 75, "width": 24, "yaw": 0}]}
요청에 "area": "upper" 나 "lower" 만 넣으면 그 인도 전체를 고른다. region 만 넣으면 그 가운데가 든 인도로 본다. 인도의 자리와 찍는 자세는 config/areas.json (파라미터 areas) 에 있다.
bed 를 파라미터로 주면 areas.json 을 쓰지 않고 area, bed, view 파라미터의 인도 하나만 본다.
목표 높이는 처음 찍은 지도에서 영역의 평균이며 끝날 때까지 바꾸지 않는다. 요청에 "d" (mm) 를 넣으면 연석 윗면 - d 로 고른다.
지도 한 장으로 남은 횟수 안의 경로 전체를 12가지 자갈 성질의 평균 점수로 고르고, 5번(repair.EVERY)까지 이어 쓴 뒤 다시 찍는다. 불합격이면 남은 횟수로 다시 고른다.
벽 옆이 낮으면 채우기 쓸기부터 한다 (route.fill). HMI 의 요청을 기다리며 쓰는 노드는 serve_node (flatten_serve) 다.
kind 가 check 면 찍고 판정만 한다. go 를 주지 않으면 계획과 첫 쓸기만 저장하고 로봇을 움직이지 않는다. 답은 실행 폴더의 answer.json 에 남긴다.
"""
import copy
import json
import os
import threading
import time
import warnings
from dataclasses import replace

import numpy as np
from ament_index_python.packages import get_package_share_directory

from . import flatten_node, gripper, region, repair, site, stroke_node
from . import sand_sim as sim
from .flatten_node import FAR, FREE, NEAR, Adrift, Refused, Unseen
from .height_map import transform

SAID = {"flat": "합격", "row": "놓을 줄이 합격", "worse": "쓸수록 나빠져 멈춤", "limit": "쓸기 횟수를 다 씀", "stuck": "더 나아지는 쓸기 없음", "no_room": "날이 들어갈 자리 없음", "short": "자갈이 모자라 합격할 수 없음", "extra": "자갈이 남아 합격할 수 없음"}

STAY = 1.0                                                             # 다시 찍은 인도의 네 모서리가 이 안에서 움직였으면 (mm) 같은 자리로 보고 날 깊이를 맞춘다 (지도 한 칸의 절반). 촬영마다 0.1~0.4 mm 흔들려 08:36 실기에서는 한 번도 맞추지 못했다 (2026-12-31 사용자 결정)


def moved(a, b):
    """두 인도 자리의 네 모서리가 가장 많이 움직인 거리 (mm)."""
    corner = lambda x: x.to_base(np.array([[0, 0], [x.length, 0], [0, x.width], [x.length, x.width]]))
    return float(np.linalg.norm(corner(a) - corner(b), axis=1).max())


class Shifted(Refused):
    """날을 내리기 전에 블록과 가까워 옮겨야 한다. act: 옮긴 쓸기."""

    def __init__(self, why, act):
        super().__init__(why)
        self.act = act


class FlattenRegion(flatten_node.Flatten):
    keep, same = 1.5, 0.5                                              # 벽과 블록에 더 붙는다 (2026-12-31 사용자 결정, 전 2.0, 1.0). 맞춘 뒤 0.9 mm 까지 어긋나 있었으므로 더 꼼꼼히 맞춘다. NEAR 1.0 보다 좁으면 내리지 않는 것은 그대로

    def __init__(self):
        super().__init__()
        p = lambda name, default: self.declare_parameter(name, default).value
        self.goal, self.used, self.blocks, self.worst0 = None, None, [], None      # worst0: 요청을 시작할 때의 최대 차이 (self.first 는 처음 찍은 지도의 폴더 이름)
        self.seat, self.hop = {}, False                                # seat: (날 각도, 미는 쪽) 마다 마지막으로 잰 인도의 자리, hop: 블록에서 조금 옮겨 다시 재러 가는 중
        self.asked, self.tell, self.halt = None, lambda **_: None, threading.Event()       # serve_node 가 넣는 요청, 진행을 알리는 함수, 정지 요청
        self.asked_file, self.machine = p("request", ""), p("machine", "") or os.path.join(get_package_share_directory("paving_flatten"), "config", "robot.json")

        share = os.path.join(get_package_share_directory("paving_flatten"), "config")
        self.areas = None if p("bed", "") else p("areas", "") or os.path.join(share, "areas.json")
        self.site, self.here, self.whole = p("site", "") or os.path.join(share, "site.json"), None, False      # here: 고른 인도의 (이름, bed 파일), whole: 인도 전체를 고르는 요청인지

    # ---- 어느 인도인지
    def run(self):
        try:
            self.choose()
        except (OSError, ValueError) as e:                             # 움직이기 전에 거절한다
            return self.answer("rejected", str(e))
        super().run()

    def ask_file(self):
        if self.asked is None:
            with open(self.asked_file) as f:
                self.asked = json.load(f)
        return self.asked

    def choose(self):
        """요청의 인도를 골라 그 자리와 찍는 자세, 보정값을 쓴다."""
        d = self.ask_file()
        if self.areas is None:
            return
        with open(self.areas) as f:
            known = {k: v for k, v in json.load(f).items() if k != "note"}
        name, want = d.get("area"), region.request(d)[0] if "region" in d or not d.get("area") else None
        beds = {k: site.register(site.load(self.site, k), v["bed"]) for k, v in known.items()}
        if name is None:
            uv = {k: b.to_local(np.array([[*want.center, 0.0]]))[0] for k, b in beds.items()}
            name = next((k for k, (u, v, _) in uv.items() if 0 <= u <= beds[k].length and 0 <= v <= beds[k].width), None)
            if name is None:
                raise ValueError("영역의 가운데가 어느 인도에도 없음 (인도 밖)")
        if name not in known:
            raise ValueError(f"area 는 {', '.join(known)} 가운데 하나: {name!r}")
        c, bed = known[name], os.path.join(self.out, "bed.json")
        with open(bed, "w") as f:
            json.dump(c["bed"], f, indent=1)
        self.here, self.joints = (name, bed), np.array(d.get("view") or c["view"], float)      # 요청의 "view": 좁은 영역을 바로 위에서 찍을 관절각 (도)
        self.fixed = {int(k): tuple(v) for k, v in c["fixed"].items()} if "fixed" in c else None
        if want is None:
            self.whole, b = True, beds[name]
            self.asked = dict(d, region=dict(center=list(b.center), length=b.length, width=b.width, yaw=b.yaw))
        self.log(f"인도 {name} {beds[name]}{'' if c.get('measured') else '. 아직 재지 않은 추정값'}")

    def aim(self, node):
        if self.here:
            node.area_name, node.bed = self.here
        node.skip = self.blocks

    def found(self, info):
        """찍은 벽으로 잰 인도의 자리를 bed_found.json 에 남긴다. areas.json 의 bed 를 고칠 때 쓴다."""
        shift = np.array(info["bed_shift"])
        if np.isnan(shift).any():
            return self.log("벽 옆 자갈이 높아 인도의 자리를 재지 못함")
        a = site.Area(*info["size"], tuple(info["center"]), info["yaw"])
        (x, y), yaw = a.to_base([[a.length / 2 + shift[0], a.width / 2 + shift[1:].mean()]])[0], a.yaw + np.degrees((shift[2] - shift[1]) / (a.length / 2 - 10))
        with open(os.path.join(self.out, "bed_found.json"), "w") as f:
            json.dump({"x0": x - a.length / 2, "x1": x + a.length / 2, "y0": y - a.width / 2, "y1": y + a.width / 2, "yaw": yaw}, f, indent=1)
        self.log(f"잰 인도의 자리: 가운데 ({x:.1f}, {y:.1f}), {yaw:.2f}도. 설정과 가운데 {np.hypot(shift[0], shift[1:].mean()):.1f} mm, {yaw - a.yaw:+.2f}도 다름. {self.out}/bed_found.json")

    # ---- 정지 요청: 움직이는 동안은 힘을 볼 때마다, 멈춰 있을 때는 다음에 움직이기 전에 본다
    def state(self):
        self.stopped()
        return super().state()

    def grip(self, command):
        self.stopped()
        return super().grip(command)

    def stopped(self):
        if self.halt.is_set():
            raise stroke_node.Halted("정지 요청을 받음")

    # ---- 요청과 답
    def read(self):
        """요청과 로봇 설정. 맞지 않으면 ValueError."""
        d = self.ask_file()
        if (kind := d.get("kind", "fix")) not in ("fix", "check"):
            raise ValueError(f"요청의 kind 가 fix 나 check 가 아님: {kind!r}")
        return kind, *region.request(d), region.robot(self.machine)

    def answer(self, state, reason, **more):
        """HMI 에 줄 답을 파일로 남기고 알린다."""
        self.log(f"답: {state}, {reason}")
        with open(os.path.join(self.out, "answer.json"), "w") as f:
            json.dump(dict(state=state, reason=reason, **more), f, ensure_ascii=False, indent=1)
        self.tell(state=state, reason=reason, **more)

    MAP_STEP = 4                                                       # HMI 로 보낼 지도: CELL 2 mm 의 4칸 = 8 mm 칸

    def map_msg(self, z, area):
        """12-29 chan (사용자 "평탄화 AR 2D 3D 화면 구성 반영"): HMI 가 그릴 지도. 목표와의 차이 [mm] 를 8 mm 칸 평균으로 줄이고
        인도 자리(BASE 가운데·크기·각도)를 같이 보냄. 칸 [i][j] 의 가운데 = to_base(((i + 0.5) * cell, (j + 0.5) * cell))."""
        k, t = self.MAP_STEP, self.job.task.target
        nu, nv = z.shape[0] // k, z.shape[1] // k
        d = np.asarray(z[:nu * k, :nv * k], float).reshape(nu, k, nv, k)
        with np.errstate(invalid="ignore"), warnings.catch_warnings():
            warnings.simplefilter("ignore", RuntimeWarning)          # 못 찍은 칸만 있는 8 mm 칸 = None
            m = np.nanmean(np.nanmean(d, axis=3), axis=1) - t
        return {"cell": sim.CELL * k, "d": [[None if not np.isfinite(x) else round(float(x), 1) for x in row] for row in m],
                "geom": {"center": [round(float(c), 2) for c in area.center], "length": float(area.length),
                         "width": float(area.width), "yaw": round(float(area.yaw), 3)}}

    def stroke_msg(self, act, area):
        """12-29 chan: 다음 쓸기의 BASE 시작·끝 [x0, y0, x1, y1] (act 0·1 = 시작 길이·폭, 2·3 = 끝)."""
        a, b = area.to_base([[act[0], act[1]], [act[2], act[3]]])
        return [round(float(a[0]), 1), round(float(a[1]), 1), round(float(b[0]), 1), round(float(b[1]), 1)]

    def told(self, z, n):
        """지금까지의 판정과 계획."""
        r = self.job.result(z)
        return dict({"pass": r["flat"]}, why=r["why"], strokes=n, curb_z=round(self.top, 2), d=self.depth, target_from="region_mean" if self.depth is None else "d", method="greedy", target_z=round(r["target"], 2), level_z=round(r["level"], 2),
                    **{k: r[k] for k in ("worst_mm", "spots", "fill_mL", "remove_mL", "short_mL", "extra_mL", "lost_mm2", "judged_mm2", "zones")})

    # ---- 지도에서 할 일로
    def curb(self, folder, area, info):
        """연석 윗면의 높이."""
        points = np.load(os.path.join(self.out, folder, "raw.npz"))["points"].astype(float)
        return region.curb_top(area.to_local(transform(points, np.array(info["T_base_cloud"]))), area)

    def begin(self, area, z, used=0):
        """이 지도에서 할 일을 정한다. 인도가 옮겨져 찍혔으면 다시 불러 지금까지 쓴 횟수를 잇는다."""
        if self.whole:                                                 # 벽에 맞춰 옮긴 인도 전체
            self.want = area
        task = region.task(area, self.want, self.blocks, 0.0, self.limits)
        if self.goal is None:
            self.goal = region.goal(task, z, self.top, self.depth)
        task.target = self.goal
        ask = self.asked or {}
        if self.worst0 is None:
            self.worst0 = float(task.worst(z))
        row = ask.get("row")                                           # 12-30 jhk: 이번에 놓을 자리 (region 과 같은 네모). 판정은 영역 전체 (2026-12-31)
        if row:
            u = float(area.to_local(np.array([[*row["center"], 0.0]]))[0][0])
            row = u - row["length"] / 2, u + row["length"] / 2
        self.area, self.job = area, repair.Job(task, z, self.top, np.random.default_rng(0), used=used, workers=8,
                                                last=ask.get("last"), every=ask.get("every"), ok=ask.get("ok"), row=row or None, first=self.worst0 if row else None, fills=self.job.fills if used and getattr(self, "job", None) else 0)       # 12-29 chan: 요청의 쓸기 한도

    def beside(self, act, area):
        """잰 인도의 자리 area 에서 블록과의 간격이 NEAR 보다 좁으면 벽에서처럼 keep 만큼 띄운 쓸기. 넉넉하면 그대로, FAR 넘게 옮겨야 하거나 옮겨도 안 되면 None."""
        task = replace(self.job.task, area=area, blocks=[region.local(b, area) for b in self.blocks])
        fine = lambda a: bool(repair.allowed(a[None], task, task.robot.params(clear=NEAR))[0])
        if fine(act):
            return act
        way = region.LENGTH if act[4] == region.LENGTH else region.WIDTH
        new = repair.off_blocks(act[None], way, task, task.robot.params(clear=self.keep))[0]
        return new if np.abs(new - act)[:4].max() <= FAR and np.abs(new[2:4] - new[:2]).max() >= 5 and fine(new) else None

    def last_check(self, act, area):
        """내리기 직전에 방금 잰 인도의 자리에서 블록과의 간격을 본다. 좁으면 옮겨 쓰게 하고 (Shifted), 옮길 수 없으면 Refused."""
        self.seat[act[4], bool(act[2:4].sum() > act[:2].sum())] = area
        new = self.beside(act, area)
        if new is None:
            raise Refused(f"벽을 피해 옮기면 블록에 {NEAR} mm 보다 가깝거나 작업 범위를 벗어남")
        if new is not act:
            raise Shifted(f"블록과의 간격이 {NEAR} mm 보다 좁아 {np.abs(new - act)[:4].max():.1f} mm 옮김", new)

    def go(self, pose, speed=100.0):
        """옮겨 다시 쓸 때는 (hop) 위로 올라갔다 오지 않고 그 높이에서 옆으로만 간다."""
        if self.hop:
            self.hop, now = False, self.state()[0]
            if np.hypot(*np.subtract(pose[:2], now[:2])) <= 2 * FAR and abs(pose[2] - now[2]) <= 2 and stroke_node.gap(now, pose)[1] < 1:
                return self.move(pose, 10)
        return super().go(pose, speed)

    def sweep(self, act, area):
        """블록에 가까우면 벽에서처럼 띄운 자리에서 쓴다 (2026-12-31 사용자 결정: 블록과 벽은 같은 조건). 같은 방향으로 앞에서 잰 자리가 있으면
        가기 전에 미리 옮기고, 가서 재 보니 가까우면 한 번만 옮겨 다시 잰다."""
        seat = self.seat.get((act[4], bool(act[2:4].sum() > act[:2].sum())))
        new = None if seat is None else self.beside(act, seat)
        if new is not None and new is not act:
            self.log(f"앞에서 잰 자리로 보아 블록에서 {self.keep} mm 띄움: 길이 {act[0]:.1f} → {new[0]:.1f}, 끝 {act[2]:.1f} → {new[2]:.1f} mm")
            act = new
        try:
            return super().sweep(act, area)
        except Shifted as e:
            self.log(f"{e}. 간격을 다시 재고 씀: 길이 {e.act[0]:.1f} → {e.act[2]:.1f} mm, 폭 {e.act[1]:.1f} → {e.act[3]:.1f} mm")
            self.hop = True
            try:
                return super().sweep(e.act, area)
            finally:
                self.hop = False

    # ---- 내리기 전 날과 벽의 간격 (2026-12-31 사용자 결정: 확인하지 않고 내리지 않는다)
    def measure(self):
        """두 번 다 재지 못하면 흔들림이 멎게 잠깐 기다렸다가 한 번 더 잰다."""
        try:
            return super().measure()
        except Unseen as e:
            self.log(f"{e}. 잠깐 기다렸다가 다시 잼")
            time.sleep(1.0)
            return super().measure()

    def absolute(self, act, area, hand):
        """벽에서 먼 쓸기도 먼저 잰다 (간격 0 으로 알려 재는 쪽으로 보낸다). 재지 못했을 때 절대좌표로 내리는 것은 벽에서 FREE 넘게 떨어진 쓸기만이고,
        벽 옆 쓸기는 None 이라 내리지 않고 (Unseen) 다른 쓸기를 고른다. 2026-12-31 07:27 실기: 재지 못한 벽 옆 쓸기를 그대로 내리다 23.8 N 으로 닿아 멈춤."""
        got = super().absolute(act, area, hand)
        return None if got is None or got[3] < FREE else (*got[:3], 0.0)

    # ---- 쓸기
    def one(self, n, z, area, p):
        """쓸기 하나를 골라 쓴다. 할 수 없는 쓸기면 그것을 빼고 다시 고른다. 반환 (실제로 쓴 쓸기 또는 None, 예상 지도)."""
        avoid, now, kept = [], repair.ground(z, self.job.task, self.top, p), copy.deepcopy(self.job)      # kept: 다시 잡은 뒤 처음부터 고를 때 쓴 횟수와 구역을 되돌린다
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
                self.used = p
                self.note(self.save, f"plan_{n + 1}", {"act": act.tolist(), "gripper_poses": gripper.from_stroke(act, area, side=self.side), "blade_side": self.side, "clear": p.clear, "dig": self.used.dig, "push_mL": push, "lowest_blade": low,
                                                       "worst_mm": worst, "spill_mL": sum(new.amount()) - sum(now.amount()), **note}, area, act, before=z, expect=new.z)
                self.tell(state="running", reason="", strokes=n, phase="sweep", next=self.stroke_msg(act, area),     # 12-29 chan: HMI 화살표
                          expect=self.map_msg(new.z, area),                     # 12-29 jhk: 이 쓸기 뒤의 예상 지도 (HMI 가 날이 지나간 칸부터 바꿔 그림)
                          worst_mm=round(worst[0], 2), expect_mm=round(worst[1], 2), measured=False)
                text = (f"{n + 1}번째 쓸기 ({note['kind']} 후보, 점수 {note['score'][0]} → {note['score'][1]}): {'길이' if act[4] == region.LENGTH else '폭'} 방향, 길이 {act[0]:.0f} → {act[2]:.0f} mm, 폭 {act[1]:.0f} → {act[3]:.0f} mm, "
                        f"날끝 높이 {act[5]:.1f} → {act[6]:.1f} mm, 미는 양 {push:.1f} mL, 파임 {self.used.dig:.1f} mm. 목표와의 최대 차이 {worst[0]:.2f} → {worst[1]:.2f} mm 예상. 그림 {self.out}/plan_{n + 1}.png")
                return self.do(n, act, area, text), new.z
            except Refused as e:
                avoid.append(act)
                self.log(f"이 쓸기는 하지 않음: {e}")
                if isinstance(e, Adrift) and self.regrasp(n, e):
                    avoid, self.job = [], kept
        raise RuntimeError("고른 쓸기 네 개를 모두 할 수 없음")

    def learn(self, before, after, acts, area, p):
        """방금 쓴 쓸기들의 예상과 찍은 지도를 견줘 다음 파임을 정한다. 덜 파였으면 날이 더 내려간다. 견줄 수 없으면 그대로 둔다."""
        try:
            if before.shape != after.shape or moved(self.area, area) > STAY:      # 인도가 옮겨져 찍히면 두 지도의 칸이 맞지 않는다
                raise ValueError("인도 자리가 옮겨져 찍힘")
            if repair.missed(before, after, acts, self.job.task, self.top, p):
                dig = round(max(p.dig - repair.DROP, min(p.dig, repair.LEAST_DIG)), 1)
                self.log(f"헛쓸음: 자갈이 거의 바뀌지 않음. 파임 {p.dig:.1f} → {dig:.1f} mm, 다음 날을 {p.dig - dig:.1f} mm 더 내림")
                return dig
            got = repair.misses(before, after, acts, self.job.task, self.top, p, workers=8)
            if got is None:
                raise ValueError("바뀐 칸이 적음")
        except Exception as e:                                         # 계산하지 못해도 쓸기는 이어서 한다
            self.log(f"날 깊이는 그대로 둠 (파임 {p.dig:.1f} mm): {e}")
            return p.dig
        self.past.append(got)
        dig = repair.refit(self.past, p.dig)
        self.log(f"보고 맞춤: 파임 {p.dig:.1f} → {dig:.1f} mm, " + (f"다음 날을 {p.dig - dig:.1f} mm 더 내림" if dig < p.dig else f"다음 날을 {dig - p.dig:.1f} mm 덜 내림" if dig > p.dig else "날 높이 그대로")
                 + f". 파임마다 예상과 실제의 차이 { {d: round(e ** 0.5, 2) for d, e in got.items()} } mm")
        return dig

    # ---- 순서
    def loop(self):
        try:
            kind, self.want, self.blocks, self.depth, self.limits = self.read()
        except (OSError, ValueError) as e:
            return self.answer("rejected", str(e))
        area, z, info, got, self.first = self.look("map_0")
        self.note(self.found, info)
        try:
            self.top = self.curb(self.first, area, info)
            self.begin(area, z)
        except ValueError as e:
            return self.answer("rejected", str(e))
        job = self.job
        self.log(f"연석 윗면 {self.top:.2f} mm, {'영역 평균' if self.depth is None else f'd {self.depth:g} mm'}, 목표 {job.task.target:.2f} mm, 작업 높이 {job.plan.level:.2f} mm, 옮길 일 {job.plan.work:.0f} mL mm, 닿지 않는 넓이 {job.result(z)['lost_mm2']} mm², 구역 {job.zones}")
        self.note(self.plan_picture, z)
        if kind == "check":
            return self.answer("done", "판정만 함", **self.told(z, 0))
        n, p, shot, before, did, self.past = 0, job.task.robot.params(dig=repair.START), 0, z, [], []
        while True:
            self.log(f"{n}번 쓴 뒤 목표와의 최대 차이 {self.job.task.worst(z):.2f} mm {'(찍은 지도)' if n == shot else '(예상, 찍지 않음)'} (합격 {self.job.ok}, 벽·블록 옆 띠 {self.job.ok + region.EASY} 이하)")
            self.tell(state="running", reason="", strokes=n, worst_mm=round(float(self.job.task.worst(z)), 2), measured=n == shot,
                      phase="judge", target_z=round(float(self.job.task.target), 2), limit=self.job.limit,   # 12-29 chan: HMI 지도·한도
                      **({"map": self.map_msg(z, area)} if n == shot else {}))
            act, expect = self.one(n, z, area, p)
            if act is None:
                why = self.job.why
                return self.answer("done" if why in ("flat", "row", "short", "extra") else "failed" if why else "running", SAID.get(why, "계획만 했거나 작업자가 끝냄"), **self.told(z, n))
            n += 1
            did.append(np.array(act, float))
            if self.job.waiting:                                       # 고른 경로가 남았다. 찍지 않고 예상 지도로 다음 쓸기를 확인한다
                z = expect
                continue
            self.stage = "복귀"
            self.go(self.view)
            used = self.used
            area, z, info, got, name = self.look(f"map_{n}", (info, got))
            p = replace(p, dig=self.learn(before, z, did, area, p))
            self.log(f"{n - shot}번을 이어 쓰고 찍음. 예상한 최대 차이 {self.job.task.worst(expect):.2f} mm. 파임 {used.dig:.1f} mm 로 썼고, 다음에는 {p.dig:.1f} mm 로 봄")
            self.note(self.compare, f"result_{n}", before, z, expect, act, area, used)
            before, shot, did = z, n, []
            self.note(self.spilled, name, area)
            if area != self.area:
                self.begin(area, z, used=n)

    def plan_picture(self, z):
        """목표와의 차이, 옮길 양, 쓸지 않는 곳을 그린다."""
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        repair.picture(os.path.join(self.out, "job.png"), self.job.task, z, self.job.plan)
        plt.close("all")


def main():
    return stroke_node.main(FlattenRegion)
