"""날이 손 안에서 밀려 쓸 수 없을 때 스크래퍼를 받침에 꽂았다가 다시 잡는다 (2026-12-31 사용자 결정, v2 와 PPO 같이 씀).

12-30~31 실기에서 끝날 때 최대 +4.6 mm 까지 밀려 있던 날끝 (공구 y) 이 다시 잡은 직후에는 늘 -1.3~-3.4 mm 로 돌아왔다.
"""
from . import stroke_node

MOST = 5                         # 실행 한 번에 다시 잡는 횟수. 쓸기 하나에는 한 번만


def slipped(why):
    """간격을 재지 못한 까닭이 벽이나 카메라가 아니라 날인지."""
    return any(w in str(why) for w in ("날의 ", "날로 본", "날을 찾지 못함"))


class Regrasp:
    """Flatten 에 섞는다."""
    regrasps, regrasped = 0, None                                      # 다시 잡은 횟수, 마지막으로 다시 잡은 것이 몇 번째 쓸기 앞인지

    def regrasp(self, n, why):
        """n 번 쓴 뒤의 쓸기를 고르다 날이 밀린 것을 알았을 때. 반환: 다시 잡았는지. False 면 전처럼 다른 쓸기를 고른다."""
        if not self.holding or self.fault or self.regrasped == n or self.regrasps >= MOST:
            return False
        if self.width is None or abs(self.width - stroke_node.HELD) > 2:      # 놓쳤으면 받침에 꽂으러 가지 않는다
            return False
        self.regrasps, self.regrasped = self.regrasps + 1, n
        self.log(f"날이 손 안에서 밀림 ({why}). 포기하지 않고 스크래퍼를 받침에 꽂았다가 다시 잡음 ({self.regrasps}/{MOST})")
        self.put()
        if self.find:                                                  # 카메라로 받침을 찾는 자리. 정해진 자리에서 잡을 때는 바로 잡는다
            self.stage = "다시 잡기"
            self.go(self.view)
        self.pick()
        if not self.holding:
            raise RuntimeError("스크래퍼를 다시 잡지 않음")
        self.known, self.wall = {}, None                               # 밀린 날로 잰 값은 버린다
        return True
