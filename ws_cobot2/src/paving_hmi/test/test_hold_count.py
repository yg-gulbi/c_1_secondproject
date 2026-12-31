"""12-31: 3D 그리퍼에 쥔 블록 수 = 작업 중 칸 수 (3장 적재에서 불량을 빼면 1·2장)."""
import types

import pytest

from paving_hmi import view3d as V3
from paving_hmi import real3d as R

if not hasattr(R, "RealPlace3D"):
    pytest.skip("OpenGL 없음", allow_module_level=True)


@pytest.mark.parametrize("n", [1, 2, 3])
def test_hold_count_follows_doing_cells(n):
    arm = types.SimpleNamespace(live=True, hold=False, hold_dir="H", hold_n=1)
    w = types.SimpleNamespace(arm=arm, states=[V3.P.CELL_DOING] * n + [V3.P.CELL_WAIT] * (6 - n),
                              current=0, phase="이동", blocks=None, fly=types.SimpleNamespace(hide=lambda: None),
                              fly_more=[], fly_cell=0)
    w.working = lambda: True
    R.RealPlace3D._fly(w, 0.1)
    assert arm.hold and arm.hold_n == n
