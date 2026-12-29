"""12-29: 화면 한 부분이 오류로 멈춰도 알람 창은 떠야 함 (② 3D 로 다지면 안 떴음)."""
import inspect
import os
import re

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
M = pytest.importorskip("paving_hmi.hmi_main")


def test_everything_before_the_alarm_is_guarded():
    src = inspect.getsource(M.MainWindow.refresh)
    before = src[src.index("s = self.node.status"):src.index('self.safe("알람"')]
    bare = re.findall(r"^ +self\.((?:update|fill|offer|repair|plan_ack|popup_done)\w*)\(", before, re.M)
    assert bare == ["update_alarm"], bare                   # 작업 노드가 없을 때 알람을 지우는 것 하나만
