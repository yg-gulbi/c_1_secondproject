"""3장씩 쌓는 적재대·3장 한 번에 놓기·도구 쥠 추적 (12-28 chan). 순수 계산만."""
from paving_hmi import ar_view as A
from paving_hmi import protocol as P

PILES = [{"x": 254.0, "y": 96.0, "angle": 90.0, "layers": 4, "lines": [4, 3, 4], "total": 11, "where": "rack",
          "blocks": [{"x": 278.5, "y": 96.0, "angle": 90.0, "defect": False}, {"x": 229.5, "y": 96.0, "angle": 90.0, "defect": True}]},
         {"x": 300.0, "y": 0.0, "angle": 90.0, "layers": 1, "lines": None, "total": 2, "where": "road",
          "blocks": [{"x": 300, "y": -12, "angle": 90.0, "defect": None}, {"x": 325, "y": -12, "angle": 90.0, "defect": None}]}]


def test_piles_summary_and_text():
    assert P.piles_summary(PILES) == (4, [4, 3, 4], 11, 0, 2, 1, 13)
    assert "적재대 4층" in P.piles_text(PILES) and "도로 2장" in P.piles_text(PILES)


def test_top_block_line_follows_width_direction():
    # angle 90° → 폭 방향 (-1, 0): x 가 작은 블록이 3번 줄
    assert P.pile_tops(PILES[0]) == {0: False, 2: True}


def test_tool_track_needs_grip_and_release():
    t = P.ToolTrack()
    assert t.update("스크래퍼 집기", False) is None
    assert t.update("스크래퍼 집기", True) == "scraper"
    assert t.update("3번 칸 다시 평탄화 1번째 쓸기", True) == "scraper"
    assert t.update("스크래퍼 돌려놓기", True) == "scraper"
    assert t.update("스크래퍼 돌려놓기", False) is None
    assert P.repair_tool({"state": "running", "stage": "tamp"}) == "tamp"
    assert P.repair_tool({"state": "running", "stage": "push", "pushes": 0}) is None


def test_ar_blinks_all_three_cells():
    blocks = [{"cell": i, "no": i + 1, "x": 400 + 25 * i, "y": 150, "angle": 90.0} for i in range(6)]
    items = A.overlay_items("place", {"place": {"current": 3, "cells": [2, 2, 2, 1, 1, 1]}}, blocks)
    assert len(items) == 3 and sum(1 for it in items if it[4]) == 1 and "4·5·6번" in items[1][4]
