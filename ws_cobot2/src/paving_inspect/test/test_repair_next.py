"""찍은 뒤 다음에 할 일을 정하는 규칙. 숫자는 12-24 실물에서 나온 것과 비슷하게."""
import pytest

from paving_inspect.repair_next import NAMES, next_step, score, trust
from test_repair_scrap import CFG, SCFG

ACC, J = SCFG['accept'], CFG['judge']


def r(flat, high, low):
    return {'flat_mm': flat, 'high_mm': high, 'low_mm': low}


def view(before, off=-0.3, **more):
    return {'before': before, 'mean_off_mm': off, 'gap_size_mm': [75.0, 80.0], 'short': False, 'short_mm': 0.0, **more}


def ask(v, expected=None, past=()):
    asked = []

    def plan():
        asked.append(1)
        return None if expected is None else {'expected': expected}
    n = next_step(v, plan, list(past), CFG, ACC)
    assert n['action'] in NAMES and n['why'] and (n['plan'] is not None) == (n['action'] == 'SCRAPE')
    return n['action'], len(asked)


FIRST = {'before': r(3.5, 7.0, 4.0), 'expected': r(0.8, 2.7, 3.4), 'after': r(1.8, 3.5, 3.0)}
SECOND = {'before': r(1.8, 3.6, 2.8), 'expected': r(0.9, 2.9, 2.6), 'after': r(1.5, 3.3, 1.8)}


def test_trust_is_learned_from_the_last_push():
    assert trust([], ACC, 0.6) == 0.6
    assert trust([FIRST], ACC, 0.6) == pytest.approx(0.71, abs=0.02)
    assert trust([FIRST, SECOND], ACC, 0.6) == pytest.approx(0.47, abs=0.02)
    assert trust([dict(FIRST, after=r(5.0, 9.0, 5.0))], ACC, 0.6) == 0.0      # 오히려 나빠졌으면 더 밀지 않는다


def test_the_real_sequence():
    assert ask(view(r(3.5, 7.0, 4.0)), r(0.8, 2.7, 3.4)) == ('SCRAPE', 1)
    assert ask(view(r(1.8, 3.6, 2.8)), r(0.9, 2.9, 2.6), [FIRST]) == ('SCRAPE', 1)
    assert ask(view(r(1.45, 2.8, 1.8)), r(0.8, 2.3, 1.8), [FIRST, SECOND]) == ('TAMP', 1)


def test_accepted_bed_goes_to_the_tamper_without_planning():
    assert ask(view(r(0.9, 2.0, 2.0)), r(0.5, 1.0, 1.0)) == ('TAMP', 0)


def test_volume_comes_before_scraping():
    bad = r(3.5, 7.0, 4.0)
    assert ask(view(bad, off=-3.0), r(0.8, 2.0, 2.0)) == ('SUPPLY', 0) and ask(view(bad, off=3.0), r(0.8, 2.0, 2.0)) == ('REMOVE', 0)
    n = next_step(view(bad, off=-3.0), None, [], CFG, ACC)
    assert n['ml'] == 18.0


def test_moved_blocks_stop_everything():
    ok = r(0.5, 1.0, 1.0)
    assert ask(view(ok, short=True, short_mm=11.0)) == ('STOP', 0)
    assert ask(view(ok, moved_mm=7.0)) == ('STOP', 0) and ask(view(ok, moved_mm=1.0)) == ('TAMP', 0)


def test_too_uneven_for_the_tamper_stops():
    assert ask(view(r(3.0, 5.0, 3.0))) == ('STOP', 1)                          # 나아지는 밀기가 없음
    many = [FIRST] * J['passes_max']
    assert ask(view(r(3.0, 5.0, 3.0)), r(0.5, 1.0, 1.0), many) == ('STOP', 0)
    assert ask(view(r(1.5, 3.0, 2.0)), r(0.5, 1.0, 1.0), many) == ('TAMP', 0)


def test_tamper_limits_are_looser_than_the_scraping_ones():
    assert all(J['tamp'][k] > ACC[k] for k in ACC) and score(J['tamp'], ACC) > 1
