"""④ 단차 검사의 재는 부분을 롤러로 (12-16). 판정·HMI 는 inspector.py 그대로.

줄(Y)마다 먼 쪽 → 로봇 쪽으로 한 번 굴려 블록마다 높이(중앙값) 하나와 블록 안 기울기를 낸다.
동작은 roller_test.py RollerRun, 값은 config/roller_test.yaml, 줄·블록 위치는 inspect.yaml (area·layout).
- 설치 안 된 칸은 건너뛰고 이어진 블록끼리만 굴림. 블록이 있다는데 안 닿거나 빠지면 그 칸은 미설치(MISSING) 로 두고 다음 블록부터 다시
- 높이는 손끝 기준으로 옮겨 돌려준다 (바퀴 z - to_finger). 그래야 target_z·missing_below 를 그대로 쓴다
"""
import statistics as st

from .roller_test import NoBlock, RollCancel, Sunk


def cell_stat(samples, lo, hi, end_mm=8.0, min_span=20.0):
    """[(x, z)] 중 lo~hi → (높이 중앙값, 기울기). 기울기 = 잰 구간 양 끝 end_mm 중앙값의 차이(절댓값). 모자라면 None."""
    pts = [(x, z) for x, z in samples if lo <= x <= hi]
    if len(pts) < 5:
        return None, None
    h = st.median(z for _, z in pts)
    a, b = min(x for x, _ in pts), max(x for x, _ in pts)
    if b - a < min_span:
        return h, None
    return h, abs(st.median(z for x, z in pts if x >= b - end_mm) - st.median(z for x, z in pts if x <= a + end_mm))


def segments(cells, pitch):
    """x 가 큰 순서의 [(칸, x)] → 맞닿은 것끼리 묶음."""
    out = []
    for c in cells:
        if out and abs(out[-1][-1][1] - c[1]) <= pitch + 5.0:
            out[-1].append(c)
        else:
            out.append([c])
    return out


class RollerMeasure:
    """run_inspection(measure=...) 에 넣는다. run: RollerRun."""

    def __init__(self, run, frame, block_len, to_finger, z_missing, log):
        self.run, self.frame, self.L, self.off = run, frame, float(block_len), float(to_finger)
        self.z_missing, self.log = z_missing, log
        self.keep = False                                    # True: 끝나도 롤러를 반납하지 않음 (다음 인도를 이어서 굴림)

    def __call__(self, cells, on_cell_start=None, on_measured=None, should_stop=lambda: False):
        """cells: 잴 칸(layout.Cell). 반환 ({칸 번호: (z 또는 None, 기울기 또는 None, 이유)}, 정지로 끊겼나)."""
        ln = self.run.c['lane']
        self.run.should_stop = should_stop
        out = {}

        def put(cid, z, tilt, why):
            out[cid] = (z, tilt, why)
            if on_measured:
                on_measured(cid, [None if z is None else round(z, 3)])
        rows = []
        for r in ln['order']:                                # 1 = 도로 쪽 = layout pr 0
            row = [(c, *self.frame.to_base(*c.center_uv)) for c in cells if c.pr == int(r) - 1]
            if row:
                rows.append((r, row[0][2], sorted(((c, x) for c, x, _ in row), key=lambda q: -q[1])))
        if not rows:
            return out, False

        def body():
            for r, y, todo in rows:
                while todo:
                    todo = self._segment(r, y, todo, put, on_cell_start)
        try:
            self.run.session(rows[0][1], body, put=not self.keep)
        except RollCancel:
            return out, True
        return out, False

    def _segment(self, r, y, todo, put, on_cell_start):
        """맨 앞(먼 쪽) 이어진 블록들을 한 번 굴림. 남은 칸을 돌려준다 (부를 때마다 한 칸 이상 줄어든다)."""
        ln, half = self.run.c['lane'], self.L / 2
        edge = ln['edge_mm']
        seg = segments(todo, self.L)[0]
        x0 = min(ln['x_start'], seg[0][1] + half - edge)
        x1 = max(ln['x_end'], seg[-1][1] - half + edge)
        cur = []

        def on_x(x):
            c = min(seg, key=lambda q: abs(q[1] - x))[0].cell_id
            if cur != [c]:
                cur[:] = [c]
                if on_cell_start:
                    on_cell_start(c)
        on_x(x0)
        self.run.on_x = on_x
        hole = None
        try:
            samples = self.run.roll_once(r, 1, y, x0, x1)
        except NoBlock as e:
            self.log.warn(f'칸 {seg[0][0].cell_id}: {e} → 블록 없음')
            put(seg[0][0].cell_id, self.z_missing, None, 'below_limit')
            return todo[1:]
        except Sunk as e:                                    # 이미 멈추고 힘 제어를 푼 상태
            self.run.raise_straight()
            samples = e.samples
            hole = min(range(len(seg)), key=lambda i: abs(seg[i][1] - e.x))
            self.log.warn(f'칸 {seg[hole][0].cell_id}: {e} → 블록 없음')
        done = seg if hole is None else seg[:hole]
        for c, x in done:
            h, tilt = cell_stat(samples, x - half + edge, x + half - edge)
            put(c.cell_id, None if h is None else h - self.off, tilt, 'roller' if h is not None else 'no_sample')
        if hole is not None:
            put(seg[hole][0].cell_id, self.z_missing, None, 'sink')
            return todo[hole + 1:]
        return todo[len(seg):]
