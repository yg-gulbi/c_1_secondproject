"""12-31 chan: 3D 는 초당 최대 FPS_3D(20) 번. 물체 요청은 모아서 다음 틱에 한 번, 아무것도 안 바뀌면 안 그림."""
import time
import types

import pytest

from paving_hmi import view3d as V3

if not V3.HAVE_3D:
    pytest.skip("OpenGL 없음", allow_module_level=True)

from PyQt5.QtGui import QVector3D  # noqa: E402


def _scene(user_t):
    calls = []
    s = types.SimpleNamespace(opts={"distance": 10.0, "elevation": 42.0, "azimuth": -110.0, "fov": 40,
                                    "center": QVector3D(0, 0, 0)},
                              _last=time.time() - 0.05, t=0.0, arm=None, tween=None, user_t=user_t, _dirty=False)
    s.isVisible = lambda: True
    s.animate = lambda dt: None
    s.busy = lambda: False
    s._redraw = lambda: calls.append(1)
    s.update = lambda: V3.Scene3D.update(s)
    s._camera = lambda dt: V3.Scene3D._camera(s, dt)
    return s, calls


def test_still_scene_not_redrawn():
    s, calls = _scene(user_t=time.time())          # 방금 만짐 → 공전 안 함, 아무것도 안 바뀜
    for _ in range(5):
        s._last = time.time() - 0.033
        V3.Scene3D._tick(s)
    assert calls == []


def test_fps_is_20():
    assert V3.FPS_3D == 20 and V3.FRAME_MS == 50


def test_orbit_redraws_every_tick():
    s, calls = _scene(user_t=0.0)                  # 오래 안 만짐 → 공전
    for _ in range(20):                            # 20 fps 로 1초
        s._last = time.time() - 1 / 20
        V3.Scene3D._tick(s)
    assert len(calls) == 20
    assert s.opts["azimuth"] != -110.0


def test_tween_redraws_every_frame():
    s, calls = _scene(user_t=time.time())
    s.tween = (time.time(), 1.0, (12.0, 89.0, -90.0), (10.0, 42.0, -110.0))
    for _ in range(5):
        s._last = time.time() - 0.033
        V3.Scene3D._tick(s)
        time.sleep(0.01)
    assert len(calls) == 5


def test_gl_error_checking_off():
    import OpenGL
    assert OpenGL.ERROR_CHECKING is False


def test_item_requests_merged_into_one_frame():
    s, calls = _scene(user_t=time.time())
    for _ in range(7):                             # 한 틱 사이 물체 7개가 요청
        s.update()
    assert calls == []                             # 바로 그리지 않음
    V3.Scene3D._tick(s)
    V3.Scene3D._tick(s)
    assert calls == [1]                            # 다음 틱에 한 번만


def test_quiet_text_skips_same_values():
    t = V3.QText(text="1번", color=(10, 20, 30, 255), pos=(1.0, 2.0, 0.5))
    hits = []
    t.update = lambda: hits.append(1)
    t.setData(text="1번", pos=(1.0, 2.0, 0.5), color=(10, 20, 30, 255))
    assert hits == []
    t.setData(text="2번")
    assert hits == [1] and t.text == "2번"
    t.setData(pos=(1.0, 2.0, 0.6))
    assert hits == [1, 1]


def test_quiet_mesh_skips_same_transform_and_visibility():
    import numpy as np
    m = V3.QMesh(meshdata=V3._box_md())
    hits = []
    m.update = lambda: hits.append(1)
    a = np.eye(4)
    a[:3, 3] = (1, 2, 3)
    m.setTransform(V3._np_mat(a))
    m.setTransform(V3._np_mat(a.copy()))
    assert len(hits) == 1
    m.setVisible(True)                             # 이미 보임
    assert len(hits) == 1
    m.hide()
    m.hide()
    assert len(hits) == 2 and not m.visible()
