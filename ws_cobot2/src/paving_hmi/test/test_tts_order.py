"""음성 순서: 건너뛴 공정은 '끝났습니다'라고 안 하고, 이어서 재는 ④ 가 있으면 '모든 공정' 은 그 뒤에 (12-28 실제: ④ 를 하기 전에 끝났다고 나옴)."""
import os
from unittest.mock import MagicMock

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
M = pytest.importorskip("paving_hmi.hmi_main")
P = M.P
W, G, D = P.S_WAIT, P.S_DOING, P.S_DONE


def said(*steps, full=True, queue=(), manual=False):
    w = MagicMock()
    w.tts_prev, w.tts_all_wait, w.run_full, w.insp_queue, w.node.flat_st_time, w.node.insp_meas = None, False, full, list(queue), 0.0, None
    w.stage_lbls, w.changed, w.inspect_alive = [MagicMock() for _ in range(5)], lambda *a: False, lambda: True
    w.insp_done_in_run = lambda s: M.MainWindow.insp_done_in_run(w, s)
    w.insp_follows = lambda s: M.MainWindow.insp_follows(w, s)
    w.insp_pending, w.insp_more = None, lambda: M.MainWindow.insp_more(w)       # 12-30: 남은 인도가 있으면 ④ 끝 안내를 미룸
    w.insp_manual, w.insp_said, w.tts_insp_on = manual, None, False             # 12-30: HMI 가 맡긴 ④ 는 insp_finished 에서 한 번만
    w.popup_done = lambda s: w.tts.say("[시공 완료 창]")
    for st, state in steps:
        s = {"stage_st": list(st), "state": state, "stage": -1, "ok": 12, "skip": 0, "plan": {"rows": 3, "cols": 4, "steps": [True] * 4},
             "inspect": {"dz": [None] * 12, "judge": [0] * 12}, "stock": {}, "flat": {}, "place": {}}
        old, P.stage_progress = P.stage_progress, lambda *a: [0] * 4
        try:
            M.MainWindow.update_stages(w, s)
        finally:
            P.stage_progress = old
    return [c.args[0] for c in w.tts.say.call_args_list]


def test_inspection_is_announced_in_order():
    t = said(((D, D, G, W), P.RUNNING), ((D, D, D, W), P.DONE), ((D, D, D, G), P.DONE), ((D, D, D, D), P.DONE))
    assert [q.split(".")[0] for q in t] == ["블록 설치가 끝났습니다", "단차 검사를 시작합니다", "단차 검사가 끝났습니다", "[시공 완료 창]"]
    assert t[2].endswith("모든 공정이 끝났습니다.")                              # 12-30: ④ 끝과 모든 공정 끝을 한 문장으로


def test_hmi_queued_inspection_says_nothing_per_sidewalk():
    """12-30 사용자 "양쪽이면 팝업이랑 말이 아직 안 끝났는데 나오는게 문제": 인도마다 오는 ④ 완료·다음 인도 시작에는 말·창 없음."""
    t = said(((D, D, D, W), P.DONE), ((D, D, D, G), P.DONE), ((D, D, D, D), P.DONE), ((D, D, D, G), P.DONE), ((D, D, D, D), P.DONE), manual=True)
    assert [q.split(".")[0] for q in t] == ["단차 검사를 시작합니다"]


def test_skipped_stage_is_not_said_to_be_finished():
    t = said(((G, W, W, W), P.RUNNING), ((D, D, G, W), P.RUNNING), ((D, D, D, D), P.DONE), full=False)
    assert not any("평탄화" in q or "단차" in q for q in t) and t[-1] == "모든 공정이 끝났습니다."


def test_two_beds_wait_for_the_second_inspection():
    t = said(((D, D, G, W), P.RUNNING), ((D, D, D, W), P.DONE), ((D, D, D, G), P.DONE), ((D, D, D, D), P.DONE), queue=[1])
    assert not any("모든 공정" in q or "단차 검사가 끝났" in q for q in t)      # 12-30: 앞 인도 끝에는 '끝났습니다'도 안 함
