"""12-28 chan: CCTV 사람 판정·구역·떨림 거름 (torch·카메라 없이)."""
from paving_hmi import cctv as C


def test_zone_and_poly():
    z = C.zone_from_list([0.2, 0.2, 0.8, 0.2, 0.8, 0.8, 0.2, 0.8])
    assert C.in_poly(0.5, 0.5, z) and not C.in_poly(0.1, 0.5, z) and not C.in_poly(0.5, 0.9, z)
    assert C.zone_from_list([0.1, 0.1]) == C.zone_from_list(C.DEFAULT_ZONE)      # 점이 모자라면 기본 구역


def test_judge_uses_feet_and_person_only():
    z = C.zone_from_list([0.0, 0.5, 1.0, 0.5, 1.0, 1.0, 0.0, 1.0])               # 화면 아래 절반이 구역
    boxes = [(0.4, 0.1, 0.6, 0.7, 0.9, 0), (0.4, 0.0, 0.6, 0.4, 0.9, 0),        # 발이 구역 안 / 밖
             (0.1, 0.6, 0.2, 0.9, 0.9, 2), (0.7, 0.6, 0.8, 0.9, 0.3, 0)]         # 사람 아님 / 신뢰도 낮음
    p = C.judge(boxes, z, 0.5)
    assert [q["in"] for q in p] == [True, False]


def test_close_person_cut_at_bottom():
    """12-28: 카메라 가까이 앉아 박스 아래가 화면 끝(구역 밖 여백)에 잘린 사람 → 겹친 비율로 안."""
    z = C.zone_from_list(C.DEFAULT_ZONE)
    p = C.judge([(0.12, 0.2, 0.6, 1.0, 0.92, 0)], z)
    assert p[0]["in"] and p[0]["overlap"] > 0.8
    p = C.judge([(0.0, 0.55, 0.1, 1.0, 0.7, 0)], z)          # 왼쪽 끝에 조금 걸친 사람 → 밖
    assert not p[0]["in"]


def test_debounce():
    d = C.Debounce(on_frames=2, off_sec=1.5)
    assert d.update(True, 0.0) is False          # 한 프레임은 무시 (떨림)
    assert d.update(True, 0.2) is True
    assert d.update(False, 1.0) is True          # 1.5 s 안에는 유지
    assert d.update(False, 1.8) is False


def test_bundled_model_fallback(tmp_path):
    """12-28: 기본 경로에 없으면 패키지에 넣은 모델로."""
    b = C.bundled_model()
    assert b and b.endswith("yolov8n_coco.pt")
    assert C.model_path(str(tmp_path / "none.pt")) == b
