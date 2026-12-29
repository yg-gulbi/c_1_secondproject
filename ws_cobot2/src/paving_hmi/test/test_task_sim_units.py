"""task_sim 3장 묶음 (12-28 chan): block_place_stock stack:=triple 과 같은 규칙. ROS 노드 없이 place_units 만."""
import types

import pytest

pytest.importorskip("rclpy")
from paving_hmi import protocol as P  # noqa: E402
from paving_hmi.task_sim import PavingTaskSim  # noqa: E402


def units(pid, area, done=()):
    areas = ["upper", "lower"] if area == "both" else [area]
    plan = {"rows": 4, "cols": 3, "area": area, "pattern": pid, "patterns": {a: {"id": pid} for a in areas}}
    order = P.plan_order(plan)
    no = {i: b["no"] for i, b in enumerate(P.plan_blocks(plan))}
    cells = [P.CELL_DONE if no[i] in done else P.CELL_WAIT for i in range(len(order))]
    f = types.SimpleNamespace(plan=plan, cells=cells)
    return [[no[i] for i in u] for u in PavingTaskSim.place_units(f)]


def test_rows_of_three_and_vertical_single():
    assert units("1", "upper") == [[1], [2], [3], [4, 5, 6], [7], [8], [9], [10, 11, 12]]
    assert units("2", "both")[-1] == [22, 23, 24]


def test_partial_row_goes_one_by_one():
    assert units("2", "upper", done=(4,)) == [[1, 2, 3], [5], [6], [7, 8, 9], [10, 11, 12]]
