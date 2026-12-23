"""양쪽 인도 검사에서 보이는 칸 번호 1~24 (12-16). 배열과 답 확인은 그대로."""
from paving_inspect.hmi_state import InspectState, parse_hmi_answer, request_offset


def test_lower_walkway_numbers_continue():
    st = InspectState(4, 3)
    st.start(range(1, 13), 1.5, 12)
    st.measuring(1)
    assert st.s['msg'].startswith('13번') and st.s['current'] == 2 and len(st.s['dz']) == 12
    a = st.ask({'alarm': 'STEP_FAIL', 'cell_id': 9, 'options': ['accept', 'stop'], 'value': 1.8, 'limit': 1.5})
    assert a['cell'] == 21 and a['msg'].startswith('21번') and st.s['current'] == st.idx(9)
    assert parse_hmi_answer({'id': a['id'], 'cell': 21, 'choice': 'accept'}, a) == 'accept'
    st.start(range(1, 13), 1.5)
    st.measuring(1)
    assert st.s['msg'].startswith('1번') and st.s['no_offset'] == 0


def test_request_offset():
    assert request_offset('{"no_offset": 12}') == 12
    assert [request_offset(d) for d in ('', '{}', 'x', '{"no_offset": -1}', '{"no_offset": null}')] == [0] * 5
