"""다시 깔기를 처음 놓을 때처럼, 멈춘 보수를 깔기부터 이어서 (12-29 18:27 실제: 1번을 Y -123 에 내려 경계석에 걸림)."""
import json
import os

import pytest

from paving_inspect.repair_lift import LiftAbort, quick, run_reinstall
from paving_inspect.repair_node import last_back
from paving_common.robot_io import ProbeResult
from test_repair_lean import O, SHALLOW, Force
from test_repair_lift import CFG, Hand, Log, Robot
from test_repair_scrap import load

Q = quick(CFG)
Q['place'] = dict(Q['place'], stay=True)
SPOT = {'xy': [259.0, 59.0], 'orient': O, 'tcp_from_grip_mm': 0.0}
LIFTED = {'place_xy': [259.0, 59.0], 'place_z': 8.0, 'grip_z': 18.0}


class Floor(Robot):
    """floor: 블록을 들고 내려가다 닿는 높이. top: 다문 손끝이 닿는 높이."""

    def __init__(self, floor=18.0, top=37.0):
        super().__init__()
        self.floor, self.top, self.hand = floor, top, None

    def probe_z(self, x, y, z0, z1, orient, p):
        self.log.append(('check', round(x, 2), round(y, 2), p['contact_n']))
        self.pos = [x, y, z0, *orient]
        press = p['contact_n'] == Q['lay']['press_n']
        if x < 300 and self.hand.w > 90:                    # 판의 블록 옆으로 빈손
            return ProbeResult(False, reason='below_limit')
        z = 8.0 if x < 300 else self.top if press else self.floor
        self.pos[2] = z
        return ProbeResult(True, z, 'contact')


def lay(hits, y=-118.15, plan=SHALLOW, **kw):
    r = Floor(**kw)
    r.hand = h = Hand(r)
    f = Force(r, hits)
    out = run_reinstall(r, h, dict(plan, cell_xy=[372.7, -123.0], dev_mm={1: 0.0}), LIFTED, SPOT, 0.0, Q, Log(), y, f)
    return r, f, out


def test_block_goes_down_in_the_middle_then_is_pushed_and_pressed():
    r, f, out = lay([True, False])
    down, press = [q for q in r.log if q[0] == 'check' and q[1] > 300]
    assert down[1:3] == (372.7, -118.15) and press[3] == Q['lay']['press_n']
    side, back = f.moves
    assert side[1] == pytest.approx(-120.15) and side[2] == pytest.approx(22.0) and back[0] == pytest.approx(370.7)
    assert out['done'] and out['where'] == 'gap' and out['seat_xy'][0] == pytest.approx(370.7) and out['press_z'] == [37.0]
    assert [q[0] for q in r.log if q[0] in ('open', 'close')] == ['open', 'close', 'open', 'close'] and r.pos[2] == Q['move']['travel_z']


def test_upper_sidewalk_is_pushed_to_the_other_side():
    assert lay([False, False], y=153.11)[1].moves[0][1] == pytest.approx(155.11)


def test_three_blocks_are_pressed_one_by_one():
    r, _, out = lay([False, False], plan=dict(SHALLOW, kind='H', cells=[4, 3, 2]))
    ys = [q[2] for q in r.log if q[0] == 'check' and q[3] == Q['lay']['press_n'] and q[1] > 300]
    assert len(ys) == 3 == len(out['press_z']) and ys[2] - ys[0] == pytest.approx(2 * 74.5 / 3, abs=0.05)


def test_caught_block_still_goes_back_to_the_plate():
    with pytest.raises(LiftAbort, match='도로에 되돌려') as e:
        lay([], floor=27.0)
    assert not e.value.holding


def test_slightly_caught_block_is_laid_and_pressed_anyway():
    r, _, out = lay([False, False], floor=22.2)
    assert out['forced'] and out['done'] and out['where'] == 'gap' and out['press_z']


def rec(**kw):
    q = {'area': 'lower', 'pattern': 'P', 'gone': [1, 4, 3, 2], 'lift_plans': [1, 2], 'spots': [1, 2], 'lifts': [1, 2], 'backs': [], 'stage': 'back',
         'holding': False, 'error': 'x', 'tamp_compare': {'mean_off_mm': 0.6}}
    return dict(q, **kw)


def test_last_stopped_repair_is_found(tmp_path):
    def put(n, q):
        (tmp_path / f'repair_2026_{n}.json').write_text(json.dumps(q))
    d = str(tmp_path)
    assert last_back(d, 'lower', 'P', 1) is None
    put(1, rec())
    put(2, {'area': 'lower', 'pattern': 'P', 'gone': [1], 'error': '비어 있음'})      # 빼기 전에 끝난 것은 건너뜀
    got = last_back(d, 'lower', 'P', 2)
    assert got['file'] == 'repair_2026_1.json' and got['before'] == 'repair_2026_1_lift_before.npz'
    assert last_back(d, 'lower', 'P', 7) is None and last_back(d, 'lower', 'Q', 1) is None and last_back(d, 'upper', 'P', 1) is None
    for bad in (rec(done=True), rec(holding=True), rec(stage='tamp'), rec(backs=[1, 2]), rec(tamp_compare=None)):
        put(3, bad)
        assert last_back(d, 'lower', 'P', 1) is None, bad      # 나중 보수가 블록을 뺐으면 그 앞 기록은 쓰지 않음
    out = [{'where': 'road'}] * 2                              # 블록만 다 빼 두고 다지기 전에 멈춤 (12-30 12:13 실제) → 고르기부터
    for stage in ('push', 'tamp', None):
        put(3, rec(stage=stage, lifts=out, tamp_compare=None))
        assert last_back(d, 'lower', 'P', 1)['resume'] == 'push'
    for bad in (dict(lifts=[{'where': 'road'}, {'where': 'back'}]), dict(lifts=out, holding=True), dict(lifts=out[:1])):
        put(3, rec(**{**dict(stage='tamp', tamp_compare=None), **bad}))
        assert last_back(d, 'lower', 'P', 1) is None, bad
    put(3, rec(backs=[1], before='b.npz'))
    assert last_back(d, 'lower', 'P', 1)['before'] == 'b.npz' and last_back(d, 'lower', 'P', 1)['resume'] == 'back'
    os.utime(tmp_path / 'repair_2026_3.json', (0, 0))
    assert last_back(d, 'lower', 'P', 1) is None


def test_resume_lays_only_what_is_left(tmp_path):
    """main 안의 이어서 하기 코드를 그대로 꺼내 돌림: 남은 묶음만 깔고 끝냄. 빈 자리가 비어 있지 않으면 하지 않음."""
    import inspect
    import textwrap
    import numpy as np
    from paving_inspect import repair_node as N
    src = inspect.getsource(N.main)
    a = src.rindex('\n', 0, src.index('def relay(')) + 1
    b = src.index('raise Finished') + len('raise Finished')
    body = 'def go(stage=None, gone=()):\n' + textwrap.indent(textwrap.dedent(src[a:b]), '    ')
    V, H = dict(SHALLOW, cell_xy=[372.7, -123.0]), dict(SHALLOW, kind='H', cells=[4, 3, 2], cell_xy=[422.9, -120.4])
    spots = [dict(SPOT, place='판'), dict(SPOT, place='판', xy=[259.0, 165.0])]
    np.savez(tmp_path / 'b.npz', depths=np.zeros((1, 2, 2)), K=0, T=0)

    def go(backs, state):
        (tmp_path / 'repair_1.json').write_text(json.dumps(rec(lift_plans=[V, H], spots=spots, lifts=[LIFTED] * 2, backs=backs, before='b.npz')))
        did, shots = [], []

        class Any:
            def __getattr__(self, k):
                return lambda *a, **q: None

        def lay(robot, hand, plan, lifted, spot, off, carry, log, y, force):
            did.append((plan['cells'], plan['cell_xy'], spot['xy'], off, y))
            return {'seat_xy': [plan['cell_xy'][0] - 2.0, y]}
        res = {'cells': [{'cell_id': i, 'status': state, 'dev_mm': None} for i in (1, 2, 3, 4)]}
        from types import SimpleNamespace as N_
        seen = [N_(cell_id=i, center_uv=q) for i, q in ((1, (372.7, -123.0)), (4, (422.9, -120.4)), (3, (422.9, -120.4)), (2, (422.9, -120.4)))]
        env = dict(vars(N), d=str(tmp_path), area='lower', pattern='P', cell=1, stop_after='back', shoot=lambda n, road=False: shots.append(n), measure=lambda s: (res, seen), frame=N_(to_base=lambda u, v: (float(u), float(v))), lift=Q,
                   st=Any(), log=Any(), hand=Any(), robot=None, r=None, record={}, flat={'areas': {'lower': {'y': -118.15}}}, ForceWatch=lambda r: None, t_start=0.0,
                   shoot_plate=lambda n: (0, 1, 2, 3), pick_places=lambda shot, p, s, q, c, log: list(zip(s, q)), go_near=lambda at, taken, wide: shots.append(taken), kept=None, stack_top=lambda *a: None, run_reinstall=lay, go_home=lambda *a: None,
                   jcfg={'tolerance_mm': 1.0})
        exec(body, env)
        try:
            env['go']()
        except N.Finished:
            return did, env['record']
        return did, None
    did, q = go([], 'MISSING')
    assert did == [([1], [372.7, -123.0], [259.0, 59.0], 0.6, -118.15), ([4, 3, 2], [421.9, -120.4], [259.0, 165.0], 0.6, -118.15)]
    assert q['done'] and q['resumed'] == 'repair_1.json' and len(q['backs']) == 2
    did, q = go([{}], 'MISSING')
    assert [d[0] for d in did] == [[4, 3, 2]] and q['done']
    assert go([], 'OK') == ([], None)


def test_resumed_blocks_go_to_where_the_photo_says_now():
    """앞 보수가 배치를 10 mm 틀리게 봤어도 이어서 깔 때는 지금 사진의 자리에. 기억한 자리에서 집은 블록은 손에서 치우친 채라 뺀 손 자리에."""
    from types import SimpleNamespace as NS

    from paving_inspect.repair_node import lay_cells, relay_cells
    frame = NS(to_base=lambda u, v: (float(u), float(v)))
    old = [{'cells': [1], 'xy': [379.7, -123.0], 'cell_xy': [379.7, -123.0]}, {'cells': [2], 'xy': [404.4, -123.0], 'cell_xy': [404.4, -123.0]}]
    now = relay_cells(old, [NS(cell_id=1, center_uv=(369.7, -123.0)), NS(cell_id=2, center_uv=(394.4, -123.0))], frame, [0.0, 0.0])
    assert [p['cell_xy'] for p in now] == [[369.7, -123.0], [394.4, -123.0]]
    was, found = [{'place_xy': [259.0, 53.0]}, {'place_xy': [291.0, 57.0]}], [{'place_xy': [250.0, 52.0]}, {'place_xy': [291.0, 57.0]}]
    got = lay_cells(now, was, found)
    assert [p['cell_xy'] for p in got] == [[369.7, -123.0], [404.4, -123.0]] and 'grip_xy' not in got[0]
    assert relay_cells(got[1:], [NS(cell_id=2, center_uv=(394.0, -123.0))], frame, [0.0, 0.0])[0]['grip_xy'] == [404.4, -123.0]
    assert lay_cells(old, was, found) == old                    # 이어서 한 것이 아니면 그대로


def test_row_goes_back_to_the_middle_of_the_gap():
    """12-30 21:09 실제: 기억한 X 401.2 에 내려 걸림. 다진 뒤 빈 자리 가운데 397.1 에 깔아야 함."""
    from paving_inspect.repair_node import gap_cells
    row, was, now = [{'cells': [3, 2, 1], 'kind': 'H', 'xy': [401.2, -120.4], 'cell_xy': [401.2, -120.4]}], [{'place_xy': [253.0, 63.0]}], [{'place_xy': [251.6, 65.5]}]
    assert gap_cells(row, was, now, 397.08)[0]['cell_xy'] == [397.08, -120.4] and row[0]['cell_xy'] == [401.2, -120.4]
    for same in (gap_cells(row, was, was, 397.08), gap_cells(row, was, now, None), gap_cells(row, was, now, 380.0),       # 기억한 자리에서 집음, 이어서 하기, 너무 멂
                 gap_cells([dict(row[0], kind='V')], was, now, 397.08)):
        assert same[0]['cell_xy'] == [401.2, -120.4]
    assert gap_cells(row * 2, was * 2, now * 2, 397.08) == row * 2


@pytest.mark.parametrize('area', ['upper', 'lower'])
def test_last_row_is_not_repaired(area):
    """12-30 사용자 "그냥 빼자": 끝 줄 10~12번은 로봇이 움직이기 전에 거절. 9번까지는 전처럼."""
    from paving_inspect.repair_node import too_far
    from paving_inspect.depth_step_node import scene
    dcfg = load('depth_step.yaml')
    cells, frame, _ = scene(load('inspect.yaml'), area, [], 'VVVHHHVVVHHH', dcfg['layout'])
    x = load('repair.yaml')['skip_x']
    assert too_far(cells, list(range(1, 13)), frame, x) == [10, 11, 12]
    assert too_far(cells, list(range(1, 10)), frame, x) == [] and too_far(cells, [12], frame, None) == []
