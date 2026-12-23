"""평탄화 계산 (HMI 자갈 단면·높이 지도, task_sim 정밀 흉내 공용).

12-15 사용자: "v2 에서 30점 쓰는 v2 평탄화도 가져왔어야지".
  예전(12-14)에는 파트1 태그 flatten-v2-integration 의 plan_sweep·sweep_model 복사본(27점)이었다.
  지금은 chan 의 paving_scraper/flat_plan.py (jhk 3aacb78, 파트1 feat/part1-flatten-v2-scraper-integration 그대로, 30점)를
  **직접 불러 쓴다** (복사본 없음 → 평탄화 노드와 HMI 계산이 항상 같음). 이 폴더는 예전 import 경로를 유지하는 얇은 입구.
설정 PARAMS = flat_plan.flat_config(바닥 z): 평탄화 노드 정밀 모드와 같은 값 (30점, 날 끌림 0 mm, 끝 여유 10 mm).
  z 기준은 TCP GripperDA_v1 (손가락 끝). 바닥 z 는 paving_scraper.flat_precise.PRECISE_PARAMS["prec_floor_z"] (12-15 실측 11.79)를 그대로 씀.
"""
from paving_scraper.flat_plan import (PLAN_DEFAULTS, WALL_X, build_sweeps, flat_config, grid, load_cap,  # noqa: F401
                                      probe_xs, simulate, trap_mean)

# 12-15: 평탄화가 TCP GripperDA_v1 하나로 통합됨 (F1_V5_TCP 전환 없음). 바닥 z 는 평탄화 노드 값을 그대로 불러 씀
#   (prec_floor_z = 날이 바닥에 닿을 때 손가락 z, 실측 11.79). 숫자를 여기 따로 적지 않아 노드와 HMI 가 어긋나지 않음
from paving_scraper.flat_precise import PRECISE_PARAMS  # noqa: E402

PARAMS = flat_config(PRECISE_PARAMS["prec_floor_z"])

