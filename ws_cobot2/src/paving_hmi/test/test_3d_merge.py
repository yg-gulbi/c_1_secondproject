"""12-31 chan (사용자 "5번 허가"): 3D 작업장의 고정 상자를 메시 하나로. 집어 가는 스크래퍼·다짐판·롤러는 따로 남음."""
import os

import numpy as np
import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from paving_hmi import view3d as V3  # noqa: E402

if not V3.HAVE_3D:
    pytest.skip("OpenGL 없음", allow_module_level=True)

from PyQt5.QtWidgets import QApplication  # noqa: E402
from paving_hmi import real3d as R  # noqa: E402
from paving_hmi import sand_view as SV  # noqa: E402

APP = QApplication.instance() or QApplication([])


def scenes():
    out = [R.RealStock3D(), R.RealPlace3D(), R.RealInspect3D()]
    if hasattr(SV, "RealFlat3D"):
        out.append(SV.RealFlat3D())
    return out


@pytest.mark.parametrize("i", range(4))
def test_static_boxes_merged_tools_kept(i):
    ss = scenes()
    if i >= len(ss):
        pytest.skip("장면 없음")
    s = ss[i]
    assert s.static_mesh is not None and s.static_mesh in s.items
    md = s.static_mesh.opts["meshdata"]
    nbox = len(md.faces()) // 12
    assert nbox >= 18                                    # 벽 10 + 판·도로·선·적재대·칸 4·받침 …
    for name in ("dock_scr", "rack_tmp"):                # 집어 가는 도구는 따로 (숨겼다 보였다)
        for it in getattr(s, name, None) or []:
            assert it in s.items
            it.setVisible(False)
            assert s.static_mesh.visible()


def test_merge_keeps_positions_and_colors():
    """합친 메시의 꼭짓점·면 색 = 따로 그리던 상자들과 같음."""
    s = R.RealStock3D.__new__(R.RealStock3D)
    V3.Scene3D.__init__(s, "")
    s.world, s.arm = None, None
    s._collect = []
    a = s.boxr(V3.rgba("#9fb8a4"), 0, 75, 0, 150, -45, 30)
    b = s.boxr(V3.rgba("#bdc3c7"), 100, 175, -75, 75, -45, -20)
    tool = s.boxr(V3.rgba("#2c3e50"), 10, 20, 10, 20, 0, 10)
    s.dock_scr = [tool]
    want = []
    for it in (a, b):
        T = np.array(it.transform().data(), float).reshape(4, 4).T
        v = it.opts["meshdata"].vertexes()
        want.append(v @ T[:3, :3].T + T[:3, 3])
    cols = np.vstack([a.opts["meshdata"].faceColors(), b.opts["meshdata"].faceColors()])
    assert s.merge_static() == 2
    md = s.static_mesh.opts["meshdata"]
    assert np.allclose(md.vertexes(), np.vstack(want)) and np.allclose(md.faceColors(), cols)
    assert a not in s.items and b not in s.items and tool in s.items       # 도구는 남음
    assert s.boxr(V3.rgba("#000000"), 0, 1, 0, 1, 0, 1) in s.items          # 합친 뒤 만든 상자는 따로 (모으지 않음)
