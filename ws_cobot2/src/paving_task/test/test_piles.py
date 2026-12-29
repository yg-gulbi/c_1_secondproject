"""piles.py: 3장씩 쌓은 적재대에서 다음에 할 일."""
from paving_task import piles as PI


def pile(layers, top=(0, 1, 2), x=258.0, y=150.0, defects=(), where="rack", lines=None):
    """블록 길이가 X, 폭이 Y 인 묶음. top: 맨 위층에 있는 줄."""
    z = 11.0 + 15.0 * layers
    blocks = [{"x": x, "y": y + (k - 1) * 24.5, "angle": 0.0, "top_z": z, "k": k} for k in top]
    lines = lines or [layers if k in top else layers - 1 for k in range(3)]
    s = {"x": x, "y": y, "angle": 0.0, "top_z": z, "layers": layers, "lines": lines, "total": sum(lines), "blocks": blocks}
    return PI.describe([s], lambda b: b["k"] in defects, where)[0]


def do(piles, want, **kw):
    r = PI.decide(piles, want, **kw)
    return r and (r[0], [b["k"] for b in r[1]])


def test_full_stack():
    s = [pile(10)]
    assert PI.usable(s) == 30
    assert do(s, 3) == ("take", [0, 1, 2])
    assert do(s, 1) == ("take", [0])                                    # 한 장이면 한 장만 (12-29 사용자)


def test_partial_top_layer():
    """맨 위에 붙은 2장이 남으면 2장을 한 번에, 남은 칸은 한 장 (12-29 사용자)."""
    assert PI.usable([pile(10, (1, 2))]) == 29
    assert do([pile(10, (1, 2))], 3) == ("take", [1, 2]) == do([pile(10, (1, 2))], 2)
    assert do([pile(10, (0, 2))], 3) == ("take", [0])                       # 떨어진 2장은 한 장씩
    assert do([pile(10, (1,))], 3) == ("take", [1])
    assert do([pile(10, (1, 2))], 1) == ("take", [1])
    assert do([pile(10)], 2) == ("take", [0])                               # 붙은 3장에서 2장만은 손가락이 안 들어감
    assert do([pile(10, (1, 2), defects=(2,))], 1) == ("discard", [2])


def test_defect_in_three():
    """불량은 그 한 장만 버림 (12-29 사용자)."""
    s = pile(5, defects=(1,))
    assert PI.usable([s]) == 14
    assert do([s], 3) == ("discard", [1]) and do([s], 1) == ("take", [0])
    assert do([pile(5, defects=(0,))], 1) == ("take", [2]) and do([pile(5, defects=(0, 2))], 1) == ("take", [1])      # 불량은 그대로 두고 성한 것
    assert do([pile(5, defects=(0, 1, 2))], 1) == ("discard", [0])
    out = pile(1, y=30.0, defects=(1,))
    assert do([pile(4), out], 3) == ("discard", [1]) == do([pile(4), out], 1)
    left = pile(1, (0, 2), y=30.0)                                          # 버린 뒤: 가운데가 빈 2장
    assert do([pile(4), left], 3) == ("take", [0, 1, 2])                    # 세 칸이면 새 3장
    assert do([pile(4), left], 1)[0] == "take" and len(do([pile(4), left], 1)[1]) == 1


def test_leftovers():
    a, b = pile(1, (0, 1), y=30.0), pile(1, (0,), x=500.0, y=0.0, where="road")
    assert do([pile(4), a], 3) == ("take", [0, 1, 2])
    assert do([pile(4), a], 3, last_row=True) == ("take", [0, 1])
    assert do([pile(4)], 3, last_row=True) == ("take", [0, 1, 2])
    assert do([pile(4), a, b], 3) == ("take", [0, 1])                       # 낱장이 3장 이상 모이면 그것부터
    assert do([a], 3) == ("take", [0, 1]) and do([], 1) is None             # 더미가 없으면 남은 낱장이라도
    assert "도로에" in PI.text([b])


def test_ends_first():
    """꺼내 둔 3장은 양 끝부터, 더미에서 먼 쪽부터."""
    assert do([pile(9), pile(1, y=30.0)], 1) == ("take", [0])


def test_last_layer_is_taken_at_once():
    assert do([pile(1)], 3) == ("take", [0, 1, 2])
    assert do([pile(1)], 1)[0] == "take"


def test_unknown_lines():
    s = PI.describe([dict(pile(3), lines=None, total=None)], lambda b: False)
    assert PI.usable(s) == 3 and not s[0]["known"] and "못 셈" in PI.text(s)


def test_grab():
    g = PI.grab(pile(3)["blocks"])
    assert (g["kind"], g["x"], g["y"], g["across"]) == ("U", 258.0, 150.0, 90.0)
    assert PI.grab(pile(3)["blocks"][:2])["kind"] == "D"
    g = PI.grab(pile(3)["blocks"][:1])
    assert g["kind"] == "H" and g["across"] == 0.0


def test_grab_with_real_callback():
    """받는 쪽(_depth)과 기다리는 쪽(_grab)의 장수가 같아야 끝난다 (12-29 실제: 8장만 받고 10장을 기다려 늘 '카메라 영상이 들어오지 않음')."""
    import threading
    import time
    import types
    import numpy as np
    from paving_task import eyes as E
    e = E.Eyes.__new__(E.Eyes)
    e.depths = e.color = None
    e.bridge = types.SimpleNamespace(imgmsg_to_cv2=lambda m, enc: np.full((4, 4), 500.0))
    stop = threading.Event()

    def camera():
        while not stop.wait(0.01):
            e._color("사진")
            e._depth("깊이")
    threading.Thread(target=camera, daemon=True).start()
    t = time.monotonic()
    try:
        frames, _ = e._grab()
    finally:
        stop.set()
    assert len(frames) == E.SHOTS and time.monotonic() - t < 3
