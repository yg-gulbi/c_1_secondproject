"""④ 단차 검사 화면 패널 (평탄화 FlatPanel2D·FlatPanel3D 와 같은 위아래 배치).

2026-12-28 chan (사용자 "단차검사 할때 이렇게 측정하는데 2D 3D ar에 반영", "평탄화처럼 위아래로 나눠서 해", "필요 없는건 날려"):
  2D: 위 = 칸 격자(GridView, 판정 색), 아래 = 깊이 단차 높이 지도 (depth_view.DepthMap2D)
  3D: 위 = 예전 ④ 3D (로봇·블록·판정 색), 아래 = 깊이 높이 지도 3D (depth_view.DepthMap3D, 높이 그라데이션)
  예전 아래 칸 "롤러 단면"(12-16, InspectSection)은 지움: ④ 는 이제 작업 노드가 깊이로 잼 (jhk a26eab8, depth_inspect 기본 켬),
  롤러 검사는 v1 에서 뺌 (714ebd4). 롤러 검사 노드(inspect:=true)를 켜도 칸 판정 색은 위 칸에 그대로 보임.
"""
from PyQt5.QtWidgets import QVBoxLayout, QWidget

from paving_hmi.depth_view import DepthMap2D, DepthMap3D


def _stack(widget, top, bottom, k_top=1, k_bot=1):
    v = QVBoxLayout(widget)
    v.setContentsMargins(0, 0, 0, 0)
    v.setSpacing(4)
    v.addWidget(top, k_top)
    if bottom is not None:
        v.addWidget(bottom, k_bot)


class InspectPanel2D(QWidget):
    """④ 2D: 위 = 칸 격자, 아래 = 깊이 높이 지도."""

    def __init__(self, grid):
        super().__init__()
        self.grid, self.map = grid, DepthMap2D()
        self.grid.setMinimumHeight(200)
        _stack(self, self.grid, self.map, 1, 1)     # 12-28: 높이 지도 글자가 읽히게 반반

    def set_data(self, *a, **kw):
        self.grid.set_data(*a, **kw)

    def set_extra(self, **kw):
        """12-23 chan: 칸마다 실제 블록 자리·방향을 격자에도 (설치 탭과 같은 그림)."""
        self.grid.set_extra(**kw)

    def set_depth(self, *a, **kw):
        self.map.set_depth(*a, **kw)


class InspectPanel3D(QWidget):
    """④ 3D: 위 = 예전 ④ 3D 장면, 아래 = 깊이 높이 지도 3D. 3D 패키지가 없으면 위만."""

    def __init__(self, top):
        super().__init__()
        self.top = top
        self.map = DepthMap3D() if DepthMap3D is not None else None
        self.top.setMinimumSize(300, 150)
        _stack(self, self.top, self.map)

    def set_data(self, *a, **kw):
        self.top.set_data(*a, **kw)

    def set_extra(self, **kw):
        self.top.set_extra(**kw)

    def animate(self, dt):
        self.top.animate(dt)

    def intro(self):
        self.top.intro()
        if self.map is not None:
            self.map.intro()

    def set_depth(self, *a, **kw):
        if self.map is not None:
            self.map.set_depth(*a, **kw)
