"""날을 벽 안으로 5 mm 만 내리고, 카메라로 계산한 간격과 깊이를 사람이 잰 값과 비교한다 (docs/parts/flatten/lower-test.md).

ros2 run paving_flatten lower_test --ros-args -p area:=lower -p bed:=bed.json -p handeye:=T_gripper2camera.npy [-p spots:="[1, 2]"]
자리마다: 일부러 조금 틀린 곳 위에 멈춤, 사진으로 재고 옆으로 옮김, 승인, 내림, 사람이 잰 값 입력, 승인, 올림.
로봇과 카메라가 연결된 PC 의 터미널에서 실행한다. y 라고 답해야만 움직인다.
"""
import json
import os
import sys
import termios

import numpy as np
from dsr_msgs2 import srv

from . import blade, gripper, stroke_node, walkway
from .camera_pick import TOUCH
from .gap_node import WALLS, GapNode
from .height_map import posx_to_matrix
from .stroke_node import FAST, NEAR, UP, OneStroke, Touch, gap

WALL, STUD = 30.3, 35.0          # 벽 블록 윗면과 그 위 돌기 윗면 (카메라 높이). height-map.md 의 측정값과 돌기 4.5 mm
DEEP = 5.0                       # 날을 벽 안으로 넣는 깊이
BESIDE = 5.0                     # 벽 옆을 지나며 내리는 속도 (mm/s)
CORNER, THICK = blade.EDGE[-1]   # 날끝에서 폭이 줄기 시작하는 모서리까지, 그 높이의 두께 절반
LIMIT = 1.0                      # 계산한 값과 잰 값의 차이가 이보다 작아야 한다 (mm)
OFF = 1.4, 1.4, 0.5              # 일부러 틀리게 가는 양 (u, v mm, 도). 저장된 자리가 틀려도 고치는지 본다
FAR = 5.0                        # 이보다 많이 옮겨야 하면 잘못 찾았을 수 있으므로 다시 묻는다 (mm)
LOOK = 50.0                      # 카메라가 보는 쪽 끝 벽이 시작 자리에서 이보다 가까우면 그만큼 물러나서 간격을 잰다 (mm)
SPOTS = {1: ("-Y 쪽 긴 벽 옆", 90, -1, 5.0), 2: ("-Y 쪽 긴 벽 옆", 90, -1, 1.0), 3: ("+Y 쪽 긴 벽 옆", 90, 1, 1.0),       # 날 각도(90 은 인도 길이와 나란히), 다가갈 벽, 간격
         4: ("가운데", 0, 0, 0.0), 5: ("로봇 쪽 끝", 0, -1, 1.0), 6: ("먼 쪽 끝", 180, 1, 1.0)}                           # 0 은 카메라가 로봇 쪽을, 180 은 먼 쪽을 본다


def back(act, length):
    """간격을 재려고 시작 자리에서 물러날 양 (길이 방향 mm). 날 각도가 0 이상이면 카메라가 로봇 쪽을, 음수면 먼 쪽을 본다 (gripper.from_stroke).

    그쪽 끝 벽이 가까우면 벽이 쥔 스크래퍼에 가려 보이지 않는다. 같은 자세로 옆으로만 옮기므로 거기서 잰 벽의 자리를 그대로 쓸 수 있다.
    """
    if abs(act[4]) > 45:                                                 # 폭 방향을 볼 때는 긴 벽이 늘 보인다
        return 0.0
    return max(LOOK - act[0], 0.0) if act[4] >= 0 else -max(LOOK - (length - act[0]), 0.0)


def spot(area, n):
    """n 번 자리의 날끝 가운데 (u, v) 와 날 각도."""
    _, yaw, side, room = SPOTS[n]
    a, b = walkway.inside(area)
    off = side * ((b if yaw == 90 else a) - room - THICK) if side else 0.0
    return area.length / 2 + off * (yaw != 90), area.width / 2 + off * (yaw == 90), float(yaw)


def aside(u, yaw, length):
    """간격을 재려고 끝 벽에서 물러날 양 (길이 방향 mm). 끝 벽 바로 앞에서는 벽이 쥔 스크래퍼에 가린다. flatten_node 와 같은 규칙이고, 여기서는 180도가 먼 쪽을 본다."""
    return back((u, 0.0, u, 0.0, -1.0 if yaw == 180 else yaw), length)


def passed(row):
    """벽에 닿지 않았고, 잰 간격이 계산한 값(F8-4)과도 계획한 값(F8-6)과도 LIMIT 보다 적게 다른지."""
    return not row["touched"] and all(m is not None and abs(m - row[k][w]) < LIMIT for w, m in row["measured_mm"].items() for k in ("calculated_mm", "planned_mm"))


class LowerTest(OneStroke):
    def __init__(self):
        super().__init__("lower_test")
        self.spots, self.done = list(self.declare_parameter("spots", list(SPOTS)).value), []

    # ---- 작업자
    def answer(self, text):
        if sys.stdin.isatty():
            termios.tcflush(sys.stdin, termios.TCIFLUSH)      # 미리 눌린 키를 승인으로 받지 않는다
        got = input(text).strip()
        self.log(f"{text.strip()} {got!r}")
        return got

    def agree(self, text, no="그만두려면 Enter"):
        return self.answer(f"\n>> {text} (y / {no}): ").lower() == "y"

    def number(self, text):
        while True:
            got = self.answer(f"   {text} mm (못 재면 Enter): ")
            try:
                return float(got) if got else None
            except ValueError:
                print("   숫자로 적을 것")

    # ---- 한 자리
    def look(self, name, area=None, plan=None, held=True):
        node = GapNode(os.path.join(self.out, name))
        try:
            got = node.run(area, plan, held)
            return node.found, node.tip, got
        finally:
            node.destroy_node()

    def align(self, name, area, plan):
        """사진으로 재고 옆으로 옮기기를 계획한 자리에 맞을 때까지 되풀이한다. 반환: 처음과 마지막 (찾은 인도, 날끝, 기록). 작업자가 그만두면 None."""
        seen = []
        for k in range(4):
            seen.append(self.look(f"{name}_{k}", area, plan))
            (dx, dy), turn, (x, y, z, a, b, c) = (seen[-1][2][key] for key in ("move_mm", "turn_deg", "tcp"))
            if np.hypot(dx, dy) < 0.3 and abs(turn) < 0.2:
                return seen[0], seen[-1]
            if k == 3:
                raise RuntimeError(f"세 번 옮겨도 계획한 자리와 {np.hypot(dx, dy):.1f} mm, {turn:.1f}도 다름")
            if np.hypot(dx, dy) > FAR and not self.agree(f"옆으로 {np.hypot(dx, dy):.1f} mm 옮겨야 함. file://{self.out}/{name}_{k}/gap.png 에서 초록이 날, 보라가 벽에 맞으면 옮김"):
                return None
            self.move([x + dx, y + dy, z, (a + turn + 180) % 360 - 180, b, c], FAST)

    def one(self, n, area):
        """n 번 자리. 반환: 다음 자리로 가도 되는지."""
        what, (u, v, yaw), self.stage = SPOTS[n][0], spot(area, n), f"{n}번"
        off = aside(u, yaw, area.length)
        pose = gripper.from_stroke((u + off + OFF[0], v + OFF[1], u + off + OFF[0], v + OFF[1], yaw + OFF[2], UP, UP, 0.0), area, side=self.side)[0]
        if gap(self.state()[0], pose)[1] > 120:
            self.go(self.view)                                # 손목이 반 바퀴 돌 때 어느 쪽으로 돌지 정해지게 찍는 자세를 거친다
        self.go(pose)
        try:
            seen = self.align(f"spot{n}", area, (u + off, v, yaw))
        except ValueError as e:                               # 벽이나 날을 찾지 못함. 내리지 않고 다음 자리로 간다
            self.done.append({"spot": n, "what": what, "reason": str(e)})
            self.log(f"{n}번 {what}: 재지 못해 내리지 않음. {e}")
            return True
        if seen is None:
            return False
        (_, _, before), (found, tip, now) = seen
        self.side = tip[:2].tolist()                          # 다음 자리에는 이번에 잰 날끝으로 간다
        tcp = now["tcp"]
        if off:                                               # 같은 자세로 옆으로만 옮기므로 물러난 자리에서 잰 벽과 날끝을 그대로 쓴다
            dx, dy = np.subtract(*found.to_base([[u, v], [u + off, v]]))
            tcp = [tcp[0] + dx, tcp[1] + dy, *tcp[2:]]
            self.move(tcp, FAST)
        there = lambda g: {w: x - d for (w, x), d in zip(g.items(), (off, -off, 0.0, 0.0))}     # 물러난 자리에서 잰 간격 -> 내릴 자리의 간격
        before, now = ({**r, "gap_mm": there(r["gap_mm"])} for r in (before, now))
        want = blade.gaps(tip, posx_to_matrix(tcp), found, DEEP)
        plan = blade.gaps(np.zeros(6), posx_to_matrix(gripper.from_stroke((u, v, u, v, yaw, UP, UP, 0.0), found)[0]), found, DEEP)
        near = [w for w in range(4) if want[w] < 10]
        say = lambda g: ", ".join(f"{WALLS[w]} {g[w]:.1f}" for w in near)
        far = f" (끝 벽에서 {abs(off):.0f} mm 물러나 잼)" if off else ""
        self.log(f"{n}번 {what}: {np.hypot(*before['move_mm']):.1f} mm, {before['turn_deg']:+.1f}도 옮김{far}. 옮기기 전 {say(list(before['gap_mm'].values()))} mm, 옮긴 뒤 {say(list(now['gap_mm'].values()))} mm. {DEEP:.0f} mm 내렸을 때 게이지로 잴 값 {say(want)} mm")
        if want.min() < 0.5:
            raise RuntimeError(f"내리면 벽과 {want.min():.1f} mm 로 너무 가까움")
        if not self.agree(f"{n}번 {what}. file://{now['picture']} 를 확인했으면 날을 내림"):
            return False

        above, rest = self.state()[0], self.still()
        down = lambda h: [*above[:2], above[2] + h - UP, *above[3:]]
        by_photo = DEEP + UP - (posx_to_matrix(now["tcp"]) @ [*tip[:3], 1])[2]      # 사진에서 찾은 날끝 높이로 계산한 깊이
        row = {"spot": n, "what": what, "moved_mm": float(np.hypot(*before["move_mm"])), "turned_deg": before["turn_deg"], "before_mm": before["gap_mm"], "after_mm": now["gap_mm"], "planned_mm": {WALLS[w]: float(plan[w]) for w in near},
               "calculated_mm": {WALLS[w]: float(want[w]) for w in near}, "measured_mm": {}, "deep_by_photo_mm": float(by_photo), "deep_mm": None, "touched": False}
        self.done.append(row)
        try:
            row["force_N"] = max(self.move(down(STUD + NEAR), FAST, rest, stop=TOUCH), self.move(down(WALL - DEEP), BESIDE, rest, stop=TOUCH))
            self.log(f"내림. 힘 변화 최대 {row['force_N']:.1f} N. 로봇은 멈춰 있음")
            for w in near:
                row["measured_mm"][WALLS[w]] = self.number(f"{WALLS[w]} 벽과 날 사이, 게이지를 날 면에 붙여서 (계산 {want[w]:.1f})")
            corner = self.number(f"벽 블록 윗면에서 날 양 끝의 꺾인 모서리까지 (계획 {CORNER - DEEP:.1f})")
            row["deep_mm"] = None if corner is None else CORNER - corner
        except Touch as e:
            self.ask(srv.MoveStop, "motion/move_stop", stop_mode=1)
            row["touched"] = True
            self.log(f"{e}. 닿은 것으로 보고 멈춤")
        self.save_rows()
        short = lambda g: {w: None if m is None else round(m, 1) for w, m in g.items()}
        self.log(f"{n}번 {what}: {'통과' if passed(row) else '불통과'}. 잰 간격 {short(row['measured_mm'])}, 계산 {short(row['calculated_mm'])}, 계획 {short(row['planned_mm'])} mm. "
                 f"깊이 {row['deep_mm']}, 사진으로 계산 {by_photo:.1f}, 계획 {DEEP:.0f} mm")
        while not self.agree("손을 치웠으면 날을 올림", "아직이면 Enter"):
            pass
        self.move(above, FAST, rest)
        return passed(row)

    def save_rows(self):
        with open(os.path.join(self.out, "result.json"), "w") as f:
            json.dump(self.done, f, ensure_ascii=False, indent=1)

    # ---- 순서
    def run(self):
        self.view, self.side = self.check(), list(blade.START[:2])
        area, _, info = self.look("bed", held=False)
        if min(info["walls"]) < 3:
            raise RuntimeError(f"벽 네 개가 모두 보이는 자리에서 시작해야 함. 벽마다 보이는 돌기 {info['walls']}개 (-Y, +Y, 로봇, 먼 쪽)")
        self.log(f"인도 가운데 {np.round(area.center, 2).tolist()} 각도 {area.yaw:.2f}도. 시험할 자리 {self.spots}")
        if not self.agree("스크래퍼를 집고 첫 자리 위로 감. 자갈을 벽 윗면보다 10 mm 넘게 낮췄고 비상정지에 손을 두었으면 시작"):
            return self.log("작업자가 승인하지 않음. 로봇은 움직이지 않음")
        self.pick()
        for n in self.spots:
            if not self.one(n, area):
                self.log("다음 자리로 가지 않음")
                break
        self.save_rows()
        rows = [r for r in self.done if "reason" not in r]
        deep = [r["deep_mm"] for r in rows if r["deep_mm"] is not None]
        self.log(f"간격: {'통과' if len(rows) == len(self.spots) and all(map(passed, rows)) else '불통과'} ({sum(map(passed, rows))}/{len(self.spots)}자리). 깊이: "
                 + (f"{'통과' if len(deep) == len(self.spots) and max(abs(d - DEEP) for d in deep) < LIMIT else '불통과'} {np.round(deep, 1).tolist()} mm (계획 {DEEP:.0f})" if deep else "재지 않음"))
        if not self.agree("스크래퍼를 받침에 돌려놓음"):
            return self.log("스크래퍼를 쥔 채 끝냄")
        self.go(self.view)
        self.put()
        self.stage = "복귀"
        self.go(self.view)


def main():
    return stroke_node.main(LowerTest)
