"""④ 단차 검사 롤러 방식 로봇 없이: 칸 번호 매핑, 빈 칸, 정지, 실패, 두드려 넣기 없음, 나르는 속도."""
import os
import sys

import pytest
import yaml

sys.path.insert(0, os.path.dirname(__file__))
from test_roller_test import Log, Sim, check_safe, grips  # noqa: E402

from paving_common.geometry import AreaFrame  # noqa: E402
from paving_inspect import roller_test as rt  # noqa: E402
from paving_inspect.decision import AutoDecider  # noqa: E402
from paving_inspect.inspector import run_inspection, summarize  # noqa: E402
from paving_inspect.layout import build_cells  # noqa: E402
from paving_inspect.roller_inspect import RollerMeasure, cell_stat  # noqa: E402

with open(os.path.join(os.path.dirname(__file__), '..', 'config', 'inspect.yaml'), encoding='utf-8') as f:
    CFG = yaml.safe_load(f)
FRAME = AreaFrame(tuple(CFG['area']['origin_xy']), tuple(CFG['area']['x_axis_point_xy']))
CELLS = {c.cell_id: (c, *FRAME.to_base(*c.center_uv)) for c in build_cells(CFG['layout'], tuple(CFG['area']['size_uv']))}


def make(monkeypatch, height=None, tick=None):
    """height: {칸: 바퀴 기준 높이 또는 None(빈 칸)}. 안 적은 칸은 28."""
    height = height or {}
    s = Sim(monkeypatch, tick=tick)

    def top(x, y=None):
        y = s.robot.pos[1] if y is None else y
        wy = rt.tcp_to_wheel([0, y, 0, *s.o], s.d)[1]
        c = min(CELLS, key=lambda k: (abs(CELLS[k][2] - wy) > 8, abs(CELLS[k][1] - x)))
        h = height.get(c, 28.0)
        return 14.0 if h is None else h(x - CELLS[c][1]) if callable(h) else h
    s.top = top
    s.robot.surface = lambda x, y: rt.wheel_to_tcp([x, y, top(x, y)], s.o, s.d)[2]
    run = rt.RollerRun(s.robot, s.c, Log())
    m = RollerMeasure(run, FRAME, 75.0, CFG['measure']['to_finger_mm'],
                      CFG['judge']['target_z'] - CFG['probe']['search_depth'], Log())
    return s, run, m


def inspect(s, m, **kw):
    r = run_inspection(s.robot, CFG, measure=m, **kw)
    return r, {q['cell_id']: q for q in r}


def test_same_rows_as_roller_config():
    ys = {c.pr + 1: y for c, _, y in CELLS.values()}
    for r, y in rt_cfg()['lane']['row_y'].items():
        assert ys[r] == pytest.approx(y, abs=0.02)


def rt_cfg():
    with open(os.path.join(os.path.dirname(__file__), '..', 'config', 'roller_test.yaml'), encoding='utf-8') as f:
        return yaml.safe_load(f)


def test_all_pass_and_each_cell_shown(monkeypatch):
    s, run, m = make(monkeypatch)
    seen, beats = [], []
    run.beat = lambda: beats.append(s.t)
    r, d = inspect(s, m, on_cell_start=seen.append)
    assert len(r) == 12 and all(q['status'] == 'PASS' for q in r) and set(seen) == set(range(1, 13))
    assert d[1]['ref_z_mm'] == pytest.approx(28.0 - 38.5, abs=0.05) and d[1]['height_source'] == 'roller'
    assert max(b - a for a, b in zip(beats, beats[1:])) < 20
    assert grips(s) == ['open', 'close', 'open', 'close']
    check_safe(s)


def test_high_block_maps_to_its_cell_and_no_repress(monkeypatch):
    s, run, m = make(monkeypatch, {7: 30.5})
    dec, q = AutoDecider({'STEP_FAIL': 'repress'}), []
    dec.on_question = q.append
    r, d = inspect(s, m, decider=dec)
    assert [k for k in d if d[k]['status'] == 'STEP_FAIL'] == [7]
    assert q[0]['cell_id'] == 7 and 'repress' not in q[0]['options']
    assert not any(e[0] == 'tap' for e in s.robot.log) and r.stopped


def test_tilted_block_fails(monkeypatch):
    s, run, m = make(monkeypatch, {5: lambda u: 28.0 + 0.05 * u})       # 55 mm 구간에서 약 2.4 mm
    _, d = inspect(s, m)
    assert d[5]['status'] == 'STEP_FAIL' and d[5]['fail_reason'] == 'tilt' and d[5]['tilt_mm'] > 2.0
    assert d[4]['status'] == 'PASS'


@pytest.mark.parametrize('empty', [[12], [11], [8], [2], [5, 11], [10, 11, 12], [1, 4, 7, 10]])
def test_empty_cells_found_without_status(monkeypatch, empty):
    s, run, m = make(monkeypatch, {k: None for k in empty})
    r, d = inspect(s, m)
    assert len(d) == 12 and sorted(k for k in d if d[k]['status'] == 'MISSING') == sorted(empty)
    assert all(d[k]['status'] == 'PASS' for k in d if k not in empty), {k: d[k]['worst_dev_mm'] for k in d}
    assert grips(s) == ['open', 'close', 'open', 'close']
    check_safe(s)


def test_not_installed_cells_are_not_rolled(monkeypatch):
    empty = [5, 10, 11, 12]
    s, run, m = make(monkeypatch, {k: None for k in empty})
    hits = []
    old = s.robot.probe_z
    s.robot.probe_z = lambda x, y, *a: hits.append((x, y)) or old(x, y, *a)
    r, d = inspect(s, m, install_status={k: 'SKIPPED' for k in empty})
    assert sorted(k for k in d if d[k]['missing_source'] == 'install') == empty
    assert all(d[k]['status'] == 'PASS' for k in d if k not in empty) and len(hits) == 4      # 5번에서 줄이 둘로 나뉨
    check_safe(s)


def test_nothing_installed_does_not_pick(monkeypatch):
    s, run, m = make(monkeypatch)
    r, d = inspect(s, m, install_status={k: 'FAILED' for k in range(1, 13)})
    assert len(d) == 12 and not s.robot.log and summarize(r)['missing_install'] == 12


def test_cancel_anywhere_returns_roller(monkeypatch):
    s, run, m = make(monkeypatch)
    inspect(s, m)
    total = s.n
    for at in [*range(1, 40), *range(40, total, 61), *range(total - 12, total)]:
        s, run, m = make(monkeypatch)
        r, _ = inspect(s, m, should_stop=lambda: s.n >= at)
        assert not run.held and not (s.force or s.comp) and s.goal is None, at
        g = grips(s)
        assert g in ([], ['open', 'close', 'open', 'close']), (at, g)
        check_safe(s)


def test_force_fault_returns_roller_and_raises(monkeypatch):
    s, run, m = make(monkeypatch)
    s.get_tool_force = lambda ref: [0, 0, 30.0 if s.goal else 0.4, 0, 0, 0]
    with pytest.raises(rt.RollAbort):
        inspect(s, m)
    assert not run.held and not (s.force or s.comp)
    check_safe(s)


def test_ctrl_c_in_launch_stops_without_driving(monkeypatch):
    def tick(s):
        if s.goal:
            raise KeyboardInterrupt
    s, run, m = make(monkeypatch, tick=tick)
    run.return_on_interrupt = False
    with pytest.raises(KeyboardInterrupt):
        inspect(s, m)
    n = len(s.moves)
    assert s.goal is None and not (s.force or s.comp) and run.held and n == len(s.moves)


def test_fast_only_high_or_straight_up_down(monkeypatch):
    s, run, m = make(monkeypatch)
    inspect(s, m)
    fast = 0
    for (a, b), v in zip(s.moves, s.speeds):
        wa, wb = rt.tcp_to_wheel(a, s.d), rt.tcp_to_wheel(b, s.d)
        if v > 60:
            fast += 1
            low = min(wa[2], wb[2])
            straight = abs(wa[0] - wb[0]) < 0.5 and abs(wa[1] - wb[1]) < 0.5
            # 12-17: 300. 높은 곳의 수평 이동, 또는 받침 30 mm 위(z 38)부터의 수직 이동만
            #   + 줄 사이 이동 (line_vel 300): hover_z 45 에서 높이 그대로, 다음 줄 시작 x 625 까지
            level = abs(wa[2] - wb[2]) < 0.5 and low >= 44.9 and max(wa[0], wb[0]) <= 625.5
            assert v == 300 and (low >= 128.9 or (straight and low >= 37.9) or level)
    assert fast >= 3


def test_line_move_is_fast(monkeypatch):
    """줄 사이 (x 끝 -> 다음 줄 x 625) 는 hover_z 에서 line_vel 300 (12-17)."""
    s, run, m = make(monkeypatch)
    inspect(s, m)
    n = 0
    for (a, b), v in zip(s.moves, s.speeds):
        wa, wb = rt.tcp_to_wheel(a, s.d), rt.tcp_to_wheel(b, s.d)
        if abs(wa[2] - 45.0) < 0.5 and abs(wb[2] - 45.0) < 0.5 and abs(wb[0] - 625.0) < 0.5 and abs(wa[0] - wb[0]) > 100:
            assert v == 300
            n += 1
    assert n >= 1


def test_cell_stat_needs_samples():
    assert cell_stat([(1, 2)], 0, 5) == (None, None)


def test_keep_roller_between_sidewalks(monkeypatch):
    """12-17: 위쪽(keep) 은 반납 없이 이동 높이에서 끝나고, 아래쪽은 집지 않고 이어서 굴린 뒤 반납."""
    s, run, m = make(monkeypatch)
    m.keep = True
    r, d = inspect(s, m)
    assert all(q['status'] == 'PASS' for q in r) and run.held
    assert grips(s) == ['open', 'close']                        # 집기만
    assert rt.tcp_to_wheel(s.robot.pos, s.d)[2] >= rt_cfg()['path']['travel_z'] - 1.0
    run2 = rt.RollerRun(s.robot, s.c, Log())
    run2.held = True                                            # inspect_node 가 넘겨줌
    m2 = RollerMeasure(run2, FRAME, 75.0, CFG['measure']['to_finger_mm'],
                       CFG['judge']['target_z'] - CFG['probe']['search_depth'], Log())
    r2, _ = inspect(s, m2)
    assert all(q['status'] == 'PASS' for q in r2) and not run2.held
    assert grips(s) == ['open', 'close', 'open', 'close']      # 두 번째는 반납만
    check_safe(s)


def test_keep_roller_still_returns_on_cancel(monkeypatch):
    s, run, m = make(monkeypatch)
    m.keep = True
    n = [0]

    def stop():
        n[0] += 1
        return n[0] > 40
    r, _ = inspect(s, m, should_stop=stop)
    assert r.stopped and not run.held and grips(s) == ['open', 'close', 'open', 'close']
    check_safe(s)
