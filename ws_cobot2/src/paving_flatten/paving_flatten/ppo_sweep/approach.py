"""rolling의 하강 직전 확인. v2-통합용 7060ac5 flatten_node 의 sweep 절차를 옮겼다 (2026-12-29 사용자 요청).

시작 자리 위(날끝이 벽보다 약 13 mm 위)에서 색 영상으로 쥔 날과 벽의 간격을 재고, 좁으면 안쪽으로 옮긴 뒤 내린다.
v2 와 다른 점: 고정 보정값(FIXED)은 쓰지 않는다. 인도 중심을 구하는 방법이 v2 와 달라 값이 맞는지 확인하지 못했다.
그래서 이번 실행에서 같은 손목 방향으로 잰 적이 없는데 간격도 못 재면 그 쓸기를 취소하고 다른 쓸기를 고른다.
날이 앞뒤로 누운 기울기는 v2 처럼 재지 않는다 (v2_blade.TILT 로 고정).
"""
import time
from dataclasses import replace

import numpy as np

from ..regrasp import slipped
from . import gripper, stroke_node, v2_blade as blade
from .height_map import posx_to_matrix
from .v2_gap import GapNode

NEAR, ROOM = 1.0, 2.0            # 잰 간격이 NEAR 보다 좁으면 내리지 않는다. 벽에서 ROOM 보다 가까우면 안쪽으로 옮긴다 (mm)
FAR, SAME = 5.0, 1.0             # 이보다 많이 옮겨야 하면 벽을 잘못 찾은 것. 이만큼 안으로 맞으면 더 옮기지 않는다 (mm)
FREE, EDGE = 5.0, 4.0            # 모든 벽에서 FREE 넘게 떨어지면 재지 않는다. 재지 못한 쓸기는 미는 방향 끝을 벽에서 EDGE 띄운다 (mm)
ALIGN = 5                        # 날을 맞추려고 옮기는 횟수
LOOK = 50.0                      # 카메라가 보는 쪽 끝 벽이 이보다 가까우면 물러나서 잰다 (mm)


class Refused(RuntimeError):
    """이 쓸기만 할 수 없다. 날을 내리지 않았으므로 다른 쓸기를 고르면 된다."""


class Unseen(Refused):
    """간격을 재지 못했다. 로봇과 스크래퍼는 멀쩡하다."""


class Adrift(Refused):
    """날이 손 안에서 밀려 이 쓸기를 할 수 없다. 스크래퍼를 다시 잡으면 된다 (regrasp)."""


class Dropped(RuntimeError):
    """쥐고 있던 스크래퍼를 놓쳤다."""


def inward(room, keep=ROOM):
    """벽까지의 간격 (로봇 쪽, 먼 쪽, -Y 쪽, +Y 쪽) → 어느 벽에서도 keep 넘게 떨어지게 옮길 양 (u, v). 양쪽이 다 좁으면 가운데로."""
    low, high = np.array(room)[[0, 2]], np.array(room)[[1, 3]]
    return np.where(low + high < 2 * keep, (high - low) / 2, np.maximum(keep - low, 0) - np.maximum(keep - high, 0))


def back(act, length):
    """끝 벽이 쥔 스크래퍼에 가리지 않도록 시작 자리에서 물러날 양 (길이 방향 mm)."""
    if abs(act[4]) > 45:
        return 0.0
    return max(LOOK - act[0], 0.0) if act[4] >= 0 else -max(LOOK - (length - act[0]), 0.0)


class Approach:
    """Flatten 에 섞는다. known: 손목 방향(90도 단위)마다 앞에서 잰 (인도, 날끝, 벽)."""

    def gap_seen(self, area):
        why = None
        for _ in range(2):
            node = GapNode()
            try:
                got = node.run(area=area, last=self.wall)
                self.wall = node.last
                if node.reused:
                    self.log(f"앞에서 잰 값을 다시 씀: {', '.join(sorted(node.reused))}")
                if "날" in node.reused and abs(self.width - stroke_node.HELD) > 2:
                    raise Dropped(f"스크래퍼를 놓침: 그리퍼 폭 {self.width:.1f} mm")
                return np.array(got["tip"]), tuple(got["center"]), got["yaw"]
            except Dropped:
                self.fault = True
                raise
            except (RuntimeError, ValueError) as e:
                why = e
                self.log(f"간격을 다시 잼: {e}")
            finally:
                node.destroy_node()
        if self.width is None or not abs(self.width - stroke_node.HELD) <= 2:
            self.fault = True
            raise Dropped(f"스크래퍼를 놓침: 그리퍼 폭 {self.width}")
        raise Unseen(f"간격을 재지 못함: {why}")

    def absolute(self, act, hand):
        """앞에서 같은 손목 방향으로 잰 값으로 만든 (시작·끝 (u, v), 두 자세, 인도, 가장 좁은 간격). 잰 적이 없으면 None."""
        if hand not in self.known:
            return None
        where, side, _ = self.known[hand]
        tip = np.array([*side, gripper.BLADE, blade.TILT, 0.0, 0.0])
        rooms = [blade.gaps(tip, posx_to_matrix(q), where) for q in gripper.from_stroke(act, where, side=side)]
        go = np.abs(act[2:4] - act[:2]) >= np.abs(act[2:4] - act[:2]).max()
        spots = [uv + inward(room, EDGE) * go for uv, room in zip((act[:2], act[2:4]), rooms)]
        return spots, [list(q) for q in gripper.from_stroke(np.array([*spots[0], *spots[1], *act[4:]]), where, side=side)], where, float(np.min(rooms))

    def approach(self, act, area, plan, speed):
        """시작 자리 위에서 간격을 재고 맞춘다. 반환: (옮긴 쓸기, 시작·끝 자세). 내릴 수 없으면 Refused."""
        self.stage = "간격 재기"
        hand = posx_to_matrix(plan[0])[:2, 0]
        hand = round(np.degrees(np.arctan2(hand[1], hand[0])) / 90) % 4
        where, side, self.wall = self.known.get(hand, (area, self.side, None))
        ends, high = [list(q) for q in gripper.from_stroke(act, where, side=side)], plan[0][2] + stroke_node.UP - act[5]
        R, away = posx_to_matrix(ends[0])[:3, :3], np.subtract(*area.to_base([[back(act, area.length), 0.0], [0.0, 0.0]]))
        over = lambda q, off=(0.0, 0.0): [q[0] + off[0], q[1] + off[1], high, *q[3:]]
        sure = self.absolute(act, hand)
        free = sure is not None and sure[3] >= FREE
        if free:
            ends, away = sure[1], np.zeros(2)
        self.go(over(ends[0], away), speed=speed)
        tips = []
        if free:
            spots, ends, real, near = sure
            self.log(f"벽에서 {near:.1f} mm 떨어진 쓸기라 다시 재지 않고 앞에서 잰 값으로 내림")
        for _ in () if free else range(ALIGN):
            time.sleep(0.5)
            try:
                tip, center, yaw = self.gap_seen(area)
            except Unseen as e:
                if tips:
                    rooms = np.array([room(q) for q in ends])
                    self.log(f"{e}. 앞서 재서 옮긴 자리에서 그대로 내림")
                    break
                if slipped(e):                                           # 앞서 잰 날끝은 밀리기 전 값이다. 그대로 내리다 벽에 닿아 멈췄다 (12-30 17:55, 12-31 10:04 실기)
                    raise Adrift(str(e)) from None
                if sure is None:
                    raise
                spots, ends, real, _ = sure
                self.log(f"{e}. 이번 실행에서 앞서 잰 값으로 내림")
                break
            tips.append(tip)
            tip = np.median(tips, 0)
            real = replace(area, center=center, yaw=yaw)
            aim = lambda uv, q: [*(real.to_base(uv) - (R @ tip[:3])[:2]).tolist(), *q[2:]]
            room = lambda q: blade.gaps(tip, posx_to_matrix(q), real)
            spots, want = [], []
            for uv, q in ((act[:2], plan[0]), (act[2:4], plan[1])):
                moved = np.hypot(*np.subtract(aim(uv, q)[:2], q[:2]))
                if not moved <= FAR:
                    raise Adrift(f"계획한 자리에서 {moved:.1f} mm 옮겨야 함 ({FAR} mm 까지)")
                spots.append(uv + inward(room(aim(uv, q))))
                want.append(aim(spots[-1], q))
            left, rooms = max(np.hypot(*np.subtract(w[:2], q[:2])) for w, q in zip(want, ends)), np.array([room(q) for q in ends])
            self.log(f"벽 간격 (로봇 쪽, 먼 쪽, -Y, +Y): 시작 {np.round(rooms[0], 1).tolist()}, 끝 {np.round(rooms[1], 1).tolist()} mm. 쓸 자리까지 {left:.2f} mm")
            if left <= SAME:
                break
            ends = want
            self.move(over(ends[0], away), 10)
        else:
            if not free:
                raise Refused(f"{ALIGN}번 옮겨도 쓸 자리에 맞지 않음")
        if tips and not rooms.min() >= NEAR:
            raise Refused(f"날과 벽 사이가 {rooms.min():.2f} mm 로 {NEAR} mm 보다 좁음")
        if tips:
            self.known[hand] = real, tip[:2].tolist(), self.wall and (*self.wall[:3], None, None)
        self.move(over(ends[0]), 30)
        return np.array([*spots[0], *spots[1], *act[4:]]), ends
