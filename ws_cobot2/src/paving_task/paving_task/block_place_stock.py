#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
1차 block_place_stock.py 를 복사해 고정 좌표만 카메라 값으로 바꾼 것 (2026-12-23 jhk). 동작·힘·속도는 1차 그대로.

바뀐 것 (자세한 이유는 docs/branches/jhk-log.md)
  - 집는 자리: SLOTS 고정 좌표·손으로 눌러 세기 -> 카메라 (칸마다 갯수, 윗면 높이, 위치, 각도, 불량). 한 장 집을 때마다 다시 찍음
  - 놓는 자리: ROW1·ROW4·AREA_DY 고정 좌표 -> 카메라로 잰 벽·자갈 높이에서 계산 (cells.py)
  - 높이: TCP 280 -> 228 mm 라서 절대 높이는 모두 +52
  - 그리퍼: DO 신호 -> 2차 그리퍼 서비스 (벌리는 폭을 정하고, 잡았는지 폭으로 확인)
  - 세로 블록 추가 (패턴 1·3): 옆면을 얕게 잡아 놓고, 1차와 같은 방법으로 -X 로 밀고 누름. 기울이기·+Y 밀기는 안 함
  - 위치를 몰라서 하던 동작은 기본으로 안 함 (-p old_way:=true 면 1차처럼 함):
      끝까지 내려갔다 5 mm 올라와 잡기 -> 잰 윗면에서 바로 그 깊이로 / 걸리면 힘으로 방향을 짐작해 5 mm 옮기기 -> 사진을 다시 찍어 새 위치로
      쥔 채·옆에서 +Y 밀기, 기울여서 벽 찾기 -> 잰 벽 위치로 계산한 자리에 바로
  - 놓는 방법 (사용자 결정): 앞 블록에서 3 mm 떨어진 곳에 자갈 위 약 9 mm 까지 내림 -> 쥔 채 제자리로 옮겨 붙임 -> 놓음 -> 누름.
    기울여 놓기: 붙인 뒤 1차처럼 앞을 들어 기울이고, 뒤쪽 모서리가 자갈에 닿으면 놓음 (가로만, 끝줄 제외). 지금은 꺼 둠 (12-24 사용자: 그냥 놓아도 잘 놓임): 모두 자갈 바로 위에서 놓음. 켜기: -p place_tilt:=true
    1차처럼 멀리 놓고 뒤에서 -X 로 밀지 않음. 닿는 동작은 모두 1차의 순응 제어 + 접촉 감지
  - 패턴 2 (가로 12장): 틈이 거의 없어 1~3줄은 한 장마다 뒤에서 -X 로 밀어 붙이고, 마지막 줄은 1차처럼 끝 벽 뒤에서 밀어 넣음
  - 집기 확인 (05-1): 잡은 폭을 본 뒤, 든 채로 적재대를 다시 찍어 한 장만 줄었을 때 놓으러 감 (-p pick_check:=false 면 폭만 봄)
  - 뺀 것: 기본으로 꺼져 있던 시험 동작 두 가지 (떨어뜨리기, 누른 채 끌기)

실행 (paving_task 노드와 같이 켜지 말 것. 둘 다 HMI 명령을 받는다):
  ros2 launch m0609_rg2_bringup bringup.launch.py mode:=real host:=<로봇 IP> camera:=true
  ros2 run paving_task block_place_stock                                  # HMI [계획 적용] -> [시작]
  ros2 run paving_task block_place_stock --ros-args -p wait_hmi:=false -p hmi:=false -p pattern:=1 -p area:=lower   # HMI 없이 바로 움직임
평탄화·단차 검사는 기본으로 건너뜀 (-p flat:=true, -p inspect:=true 로 켬). 평탄화는 영광 v2 노드(paving_flatten flatten_serve)와 다짐판 노드가 켜져 있어야 함.
"""
import math
import os
import time

import numpy as np
import rclpy
import DR_init

from paving_task import cells as CL
from paving_task import level as LV
from paving_task import piles as PI
from paving_task import plan as PL
from paving_task.eyes import Eyes, EyeError, fit_x
from paving_task.hmi_link import (HmiLink, NullLink, StopJob, CELL_WAIT, CELL_DOING, CELL_DONE,
                            STOPPED, DONE)

# ===================================== 0. 로봇 설정 =====================================
ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"
NO_SERVICE = "set_singularity_handling_force"      # 2차 드라이버에 없고 쓰지도 않음. 기다리면 켤 때마다 20 s 걸림 (2026-12-24)

DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL

# ===================================== 1. 적재대 (잡기) =====================================
RACK_VIEW = (320.0, 15.0, 275.0)    # 네 칸이 다 보이는 TCP (자세는 PLACE_ORI)
BOTH_VIEW_MM = 520.0    # ④ 양쪽 검사 뒤 두 인도가 다 보이는 카메라 거리 (12-30 chan, depth_step.yaml view.both_distance_mm 가 있으면 그 값)
N_SLOTS = 4
BLOCK_H = 15.0          # 블록 두께
MAX_STACK = 0              # 0 = 최대 개수 제한 없음 (12-24 사용자). 너무 높으면 stock_depth.RACK_TOP_MAX 에서 막음 (약 12층)
TCP_LEN = 228.0         # GripperDA_v1 길이. 다르면 시작하지 않음 (1차는 280)
K_TOP = 2.77            # 다문 손끝이 윗면에 닿을 때 TCP Z - 카메라로 잰 윗면 Z (2026-12-23 실제 접촉)
SLOT_BASE_Z = 11.0 + K_TOP      # 빈 바닥판 (다문 그리퍼 기준). 1차 값 -38.39 + 52 = 13.61 과 맞음
RZ_YAW = PL.YAW         # 인도가 BASE X 와 이루는 각. 놓을 때 그리퍼도 이만큼 돌림

# 블록 방향마다: 벌리는 폭, 놓을 때 벌리는 폭, 잡았을 때 정상 폭 [mm]. H 는 양 끝(75), V 는 옆면(24)을 잡음
OPEN = {"H": 95, "V": 45}
AFTER = {"H": 85, "V": 40}
HELD = {"H": (71, 78), "V": (21, 29)}
V_DEPTH = 6.0           # 세로 블록: 윗면에서 이만큼만 내려가 잡음 (2026-12-23 실제로 12개 집은 값). 깊으면 옆 칸 블록에 닿음
STIFF_Z = 2000.0        # 지금 방식의 집기·놓기 하강 Z 강성 [N/m]. 1차 값 500 에서는 순응 제어를 켜면 4.6 mm 처짐 (2026-12-23 실측 3번)
DROOP_MAX = 3.0         # 순응 제어를 켰을 때 이보다 더 처지면 시작하지 않음 [mm] (툴 무게 설정 또는 힘 센서 영점 오차)

# 윗면(다문 그리퍼로 잰 높이)에서 이만큼 아래까지 내려가서 잡음 [mm]
#   RG2는 벌리면 손가락 끝이 올라가므로, 다문 상태로 잰 윗면보다 깊이 내려가야 함
#   57.27 (기존 잡는 위치의 chan 25.59 - 우리 -31.68)로 했더니 블록 2개를 한꺼번에 잡음 -> 한 층(15) 얕게
#   !! 임시값. 3개 쌓인 칸에서 맨 위 1개만 잡히는 높이를 TP로 읽어서 GRIP_DEPTH = 16.99 - (그 Z) 로 바꿀 것
#   42.27(57.27 - 15)로도 2개를 잡음 -> 한 층 더 얕게. 실행할 때 -p grip_depth:=값 으로 바꿀 수 있음
GRIP_DEPTH = 28.27      # 12-14: 33.27 -> 28.27. 잡기 하강을 접촉 감지로 바꾼 뒤 잡는 Z 까지 정확히 내려가서 2개씩 잡음
                        #   (예전 move_down 은 Fz 8 N 에서 멈춰 덜 내려갔고, 꺼낼 때 12 mm 씩만 낮춰서 점점 얕게 잡았음)
PICK_DRZ = 90.0         # 잡을 때 그리퍼 회전 (놓는 자세 RZ 기준) [deg]

# ---------- 잡기 하강 접촉 감지 (12-14) ----------
# 예전: 잡는 Z 12 mm 위부터 순응으로 끝까지 내려감 -> 손가락이 블록 윗면/기둥에 얹혀도 계속 눌러서 안전 정지(복구 모드).
# 지금: 윗면 + PICK_CLEAR_DZ 부터 접촉 감지 하강(적재대 측정과 같은 방식). 잡는 Z 까지 안 닿고 가면 정상.
#       도중에 닿으면 멈추고, 그때 힘·모멘트(BASE 기준)로 닿은 점이 그리퍼 중심에서 어느 쪽인지 계산해서 로그에 남김
#       -> 들어 올려 그 방향으로 PICK_RETRY_SHIFT 만큼 옮겨 다시 (최대 PICK_RETRIES 번) -> 그래도면 HMI 에 물어봄
# 닿은 점 r 의 계산: 아래로 누르는 반력 Fz 가 r 에서 걸리면 M = r x F -> r_x = -dMy/dFz, r_y = dMx/dFz
# !! 부호는 실기 로그로 확인 전 (두산 모멘트 기준점·부호 미확인). 반대로 가면 PICK_SHIFT_SIGN 을 -1 로
#    손가락이 블록 윗면에 얹힘 = 블록이 그 손가락 쪽으로 치우침 -> 닿은 쪽(+r)으로 옮김 (PICK_SHIFT_SIGN = +1)
PICK_CLEAR_DZ = 15.0        # 윗면보다 이만큼 위에서 접촉 감지 하강 시작 [mm]
PICK_CLEAR_DZ_NEW = 8.0     # 지금 방식: 윗면을 카메라로 재니 더 가까이서 시작. 처음 약 5 mm 는 힘 기준을 잡느라 닿음을 못 보므로 더 줄이지 말 것
H_DEPTH = 20.3              # 지금 방식의 가로 블록 잡는 깊이 [mm] (old_way 는 GRIP_DEPTH - TILT_GRIP_UP = 23.3)
# 12-24 chan (사용자 "불량 버리기 구현, 적재대 옆 철판에 두자"): 맨 위가 불량인 칸은 그 한 장을 철판에 옮겨 놓고 나머지를 씀.
#   사용자 "켜져 있으면이 아니라 그냥 켜", "철판 좌표 필요 없잖아, 보라색 마스킹한 곳으로 가면 되니까" → 항상 켬.
#   놓을 자리 = 적재대 사진에서 연보라 테이프 판의 빈 자리 (paving_stock.discard_plate.find_spot, eyes.plate()).
#   판을 못 찾거나 빈 자리가 없으면 HMI 에 물음. -p discard_xy:="[x, y]" -p discard_z:=... 를 주면 사진 대신 고정 자리
#   (Y 로 DISCARD_STEP 씩 늘어놓음)
DISCARD_STEP = 30.0       # [mm] 버린 블록끼리 간격 (블록 폭 24 + 여유)
DISCARD_MAX = 4           # 철판에 늘어놓을 수 있는 수. 넘으면 작업자에게 비워 달라고 물음
DISCARD_TIP_DZ = 4.0      # 놓을 때 손끝이 판 위 이만큼 [mm]. 손끝이 블록 밑면보다 약 5 mm 아래라 블록은 약 9 mm 위에서 놓임
PICK_LIFT_DZ, PICK_LIFT_VEL = 12.0, 60      # 잡은 뒤 이만큼은 천천히 올림 (아래·옆 블록을 건드리지 않게) [mm], [mm/s]
PICK_VEL = 15.0             # 잡기 하강 속도 [mm/s]
PICK_STIFF_Z = 500.0        # 잡기 하강 중 Z 강성 [N/m]
PICK_CONTACT_FORCE = 5.0    # 반력이 이만큼 늘면 걸림 [N] (윗면 측정 2 N 보다 크게: 기둥 가이드에 스치는 정도는 무시)
PICK_TIMEOUT = 15.0         # [s]
PICK_Z_TOL = 1.5            # 5 N 이 안 됐어도 잡는 Z 보다 이만큼 넘게 덜 내려갔으면 걸린 것 [mm] (2차 추가)
PICK_DROP_TOL = 0.4         # 집은 뒤 그 칸이 1층 ± 이만큼 낮아져야 한 장만 집은 것 (05-1). 높이로 ±6 mm
PICK_RETRIES = 2            # 걸렸을 때 옮겨서 다시 내려가는 최대 횟수
PICK_RETRY_SHIFT = 5.0      # 한 번에 옮기는 거리 [mm] (12-18 사용자 "5mm로", 전 3)
PICK_SHIFT_SIGN = +1        # +1: 닿은 쪽으로 옮김, -1: 반대쪽 (실기 로그로 정할 것)
PICK_MIN_DFZ = 1.0          # 이보다 작은 Fz 변화면 방향 계산 안 함 [N]

# 기둥(L자) 위로 지나가는 이동 높이: 바닥판 + 기둥 높이 + 여유 (chan: 기둥 170, 여유 30)
TRAVEL_Z = 232.99       # 12-11~12-13 실기에서 쓴 값 (그때 바닥판 -19.01 + 200). BLOCK_H 를 15 로 바꿔도 이동 높이는 그대로
TRAVEL_FAR_X, TRAVEL_FAR_Z = 560.0, 140.0       # 이보다 먼 쪽은 낮게 다님. X 625, Z 233 은 팔이 다 펴져 4 mm 못 미치고 멈춤 (2026-12-23 11번)

# 닿음 판정 (윗면 측정·놓기 공통, 12-14): 순응을 켜고 이만큼 기다린 뒤 기준 힘을 잼, 기준을 넘는 값이 연속 몇 번이어야 닿음
CONTACT_SETTLE = 0.3       # [s]
CONTACT_HITS = 3           # 20 ms 간격 -> 약 0.06 s
CONTACT_BLIND = 0.45       # 하강 시작 뒤 이 시간 동안은 판정 안 하고, 끝 0.15 s 값으로 기준을 다시 잡음 [s] (약 3 mm)
CONTACT_MIN_TRAVEL = 4.0   # 시작에서 이만큼도 안 내려가서 닿았다고 나오면 오판 의심 -> 한 번 다시 [mm]

# 놓기 걸림 감지 (12-14): 블록을 중앙에서 벗어나게 잡아 옆 경계석(벽)에 걸치면 평소보다 높은 데서 닿음
#   -> 내려놓지 않고 들어 올려 벽 반대쪽으로 옮겨서 다시 내림. 평소 닿는 높이는 기준 +3~+5.4 mm (12-14 실기)
PLACE_HIGH_DZ = 9.0        # 닿은 Z 가 기준(PLACE_Z / ROW4_PLACE_Z)보다 이만큼 넘게 높으면 걸림으로 봄 [mm]
PLACE_RETRY_SHIFT = 5.0    # 다시 놓을 때마다 벽 반대쪽으로 옮기는 거리 [mm] (+X, 1·2번 칸은 -Y 도. 4줄은 X 는 그대로 두고 Y 만, 12-16)
#   3번 칸은 반대로 +Y 로 한 번만 5 mm, 그래도 걸리면 절반(2.5 mm) 자리에서 한 번 더 (12-16 사용자: -Y 벽에 걸림. X 로만 옮기던 때는 2번 다 같은 높이에 걸렸음).
#   두 번(10 mm)이면 먼저 놓은 2번 블록에 닿음: 빈자리 약 31 mm, 블록 약 24.5 mm
PLACE_RETRIES = 2          # 다시 놓기 최대 횟수 (그래도 높으면 경고만 남기고 그 자리에 놓음)

# ===================================== 2. 놓기 (block_place_rows.py와 같음) =====================================
# 놓는 높이는 카메라로 잰 자갈 높이에서 계산 (cells.py PLACE_FROM_GRAVEL). 1차 고정값 -45.42 + 52 = 6.58, 자갈 23.2 면 7.5
# 놓는 자세 RX, RY, RZ [deg]. 1차 실기 자세
PLACE_ORI = (131.15, 179.97, 131.66)
NUM_ROWS, NUM_COLS = 4, 3       # HMI 칸 그림 (인도마다 12칸)

# ---------- 먼 쪽 벽에 걸쳐 놓는 마지막 줄 ----------
LAST_DZ = 16.46                 # 놓는 높이 차이 (1차 ROW4_PLACE_Z - PLACE_Z)
ROW4_PULL_DX = 73.1             # 미는 시작점 = 놓은 가운데 + 블록 반 길이(37.5)일 때 73.1 (1차 701.53 - 628.4)
ROW4_PULL_Z = 42.81
ROW4_PULL_DY = 173.68 - 178.90
ROW4_PUSH_MAX_DIST = 100.0
FAR_WALL_PUSH_Z = 37.8          # 미는 손끝이 먼 쪽 벽 위를 지날 때의 가장 낮은 Z (벽 윗면 약 34 + 2.77 + 1, 블록 윗면은 약 41.8)

AREA_KO = {"upper": "위쪽 인도", "lower": "아래쪽 인도", "both": "양쪽 인도"}


LIFT_DZ = 50.0
SHIFT_DX = 60.0
PUSH_DOWN_DZ = 30.0
APPROACH_DZ = 50.0

VEL, ACC = 300, 300          # 이동 높이에서 나르기 (12-17 사용자 "전부 300으로 바꿔보고", 전 200/200. 거리 230~440 mm 라 가속도 200 이면 300 까지 못 올라감)
FAR_X, FAR_VEL, FAR_ACC = 600.0, 300, 200   # 출발·도착 중 하나라도 이보다 멀면 가속도만 낮게 (4줄 x 628: 팔이 거의 펴져 손끝이 조금만 빨라도 관절이 크게 돎)
# 12-29 chan (사용자 "평탄화 빼고 전부 반영", P-4): 진행 기록 파일. 칸이 끝날 때마다·멈출 때 적고, 노드를 다시 켠 뒤
#   [시작] 때 HMI 계획(구역·패턴·칸 수)이 같으면 끝난 칸을 불러옴. 인도를 처음 찍을 때(look_bed) 사진과 기록을 비교해서
#   기록보다 덜 놓여 있으면 사진을 믿고 그 칸들을 다시 놓을 칸으로 되돌림. 완료·[계획 적용] 초기화 때 지움
PROGRESS_FILE = os.path.expanduser(os.environ.get("PAVING_PROGRESS_FILE", "~/.ros/paving_progress.json"))


def save_progress(path, area, codes, done, **extra):
    import json
    d = {"ts": time.strftime("%Y-%m-%d %H:%M:%S"), "area": area, "codes": dict(codes or {}), "n": len(done),
         "done": [bool(x) for x in done], **extra}
    tmp = path + ".tmp"
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    with open(tmp, "w") as f:
        json.dump(d, f, ensure_ascii=False)
    os.replace(tmp, path)                                     # 쓰다가 꺼져도 반쯤 쓴 파일이 남지 않게


def load_progress(path, area, codes, n):
    """(기록, 이유). 계획이 같고 끝나지 않은 기록이면 기록, 아니면 None 과 이유."""
    import json
    try:
        with open(path) as f:
            d = json.load(f)
    except FileNotFoundError:
        return None, "기록 없음"
    except (OSError, ValueError) as e:
        return None, f"기록을 못 읽음 ({e})"
    if d.get("finished"):
        return None, "지난 작업은 끝났음"
    if d.get("area") != area or dict(d.get("codes") or {}) != dict(codes or {}) or d.get("n") != n or len(d.get("done") or []) != n:
        return None, f"계획이 달라 안 씀 (기록: {d.get('area')} {d.get('n')}칸)"
    if not any(d["done"]):
        return None, "끝난 칸 없음"
    return d, ""


def compare_photo(rec_done, photo_count, order):
    """12-29 chan (P-4): 그 인도 칸(놓는 순서 order)에서 기록상 끝난 칸과 사진에서 센 놓인 개수 비교.
    → (되돌릴 칸, 메시지). 사진은 놓는 순서 앞에서부터 photo_count 개가 놓였다고 봄 (look_bed 와 같은 가정)."""
    rec = [k for k in order if rec_done[k]]
    if len(rec) == photo_count:
        return [], f"기록 {len(rec)}개 = 사진 {photo_count}개"
    if photo_count < len(rec):
        undo = [k for k in order[photo_count:] if rec_done[k]]
        return undo, f"기록 {len(rec)}개인데 사진에는 {photo_count}개 → 없는 {len(undo)}칸은 다시 놓음"
    return [], f"기록 {len(rec)}개보다 사진에 {photo_count}개로 더 많음 → 사진 기준으로 건너뜀"


# 12-29 chan (HMI 직교 이동, 사용자 "평탄화 빼고 전부 반영"): paving_hmi protocol.JOG_LINE_* / clip_line_target 와 같은 값.
#   축마다 한 번에 50 mm 까지, 목표는 BASE 상자 안 (Z 60 = 놓인 블록 윗면 약 42 위, X 640 = 4줄 끝 628 바깥 조금). 자세는 그대로
JOG_LINE_STEP_MAX = 50.0
JOG_LINE_BOX = {"x": (150.0, 640.0), "y": (-450.0, 450.0), "z": (60.0, 450.0)}
JOG_LINE_VEL = 20.0


def clip_line_target(cur, delta, box=None, step=None):
    """현재 TCP (x, y, z) + delta → (목표 x, y, z, 잘렸는지)."""
    box, step = box or JOG_LINE_BOX, JOG_LINE_STEP_MAX if step is None else step
    out, cut = [], False
    for c, d, k in zip(cur[:3], delta[:3], "xyz"):
        dd = max(-step, min(step, float(d)))
        lo, hi = box[k]
        t = max(lo, min(hi, float(c) + dd))
        cut = cut or dd != float(d) or abs(t - (float(c) + dd)) > 1e-9
        out.append(t)
    return out[0], out[1], out[2], cut
#   12-17: 150/100 -> 300/200. 실기 기록(paving.db 12-16~17) 3번 관절 최고 94 °/s, 한계 180 (HMI 정지 175). 팔이 펴진 끝에서는 가속도의 제곱근만큼 빨라짐
AIR_VEL, AIR_ACC = 300, 300  # 공중 수직 이동: 적재대 측정·잡기 시작 높이까지, 잡고 들어 올리기, 놓은 뒤 들기 (12-17 사용자, 전 50/30)
DOWN_VEL, DOWN_ACC = 50, 30   # 블록·경계석 가까이에서 (닿을 수 있는 구간이라 12-17 에도 그대로)

# ---------- 하강 순응제어 ----------
COMPLY_DZ = 12.0
DOWN_STX = [3000, 3000, 1000, 200, 200, 200]
DOWN_CONTACT_FZ = 8.0
Z_TOL = 0.5

# ---------- 놓기 누름 하강 (자갈 위: 바닥 높이가 일정하지 않음, 윗면 측정과 같은 방식) ----------
PLACE_CLEAR_DZ = 27.5       # 놓는 높이보다 이만큼 위에서 누름 하강 시작 [mm] (자갈이 높게 깔린 곳 대비)
#   12-16: 15 -> 25. 경계석에 닿는 높이가 +13~15 라, 15 에서 시작하면 처음 CONTACT_BLIND(3~4 mm) 안에서 닿아
#   판정을 못 하고 기준 힘까지 닿은 채로 잡음 (3줄 1번이 경계석에 부딪혀 기울어 놓였는데 정상으로 봄)
# 경계석 높이 구간에서만 민감하게 (12-16 사용자 "판단하는걸 좀더 민감하게"): 이 구간엔 바닥이 없으므로 조금만 닿아도 경계석으로 봄
PLACE_EDGE_DZ = 10.5        # 기준 + 이 값보다 위에 있는 동안 [mm] (평소 바닥은 +5.8~+8.4, 걸림 판정 PLACE_HIGH_DZ 9 + 멈출 때 더 내려가는 1.5)
PLACE_EDGE_FZ = 2.0         # 위로 받치는 힘 변화 [N] (적재대 윗면 측정에서 쓰는 값과 같음. 바닥은 PLACE_CONTACT_FORCE 3 그대로)
PLACE_EDGE_FXY = 5.0        # 옆으로 미는 힘 변화 [N] (블록 옆면이 경계석 모서리에 비스듬히 닿는 경우)
#   12-28 사용자 확인: 2 -> 5. 위쪽 11번이 아무것도 안 닿았는데 2.1~3.4 N 이 나와 계속 들어 올림 (놓인 1~10번은 0.2~1.0 N)
PLACE_MAX_SINK = 15.0       # 놓는 높이보다 이만큼 더 내려가도 안 닿으면 그 자리에서 놓음 [mm]
PLACE_VEL = 15.0            # 누름 하강 속도 [mm/s] (12-16 사용자 "내려찍는 속도가 너무 느린데": 10 -> 15)
#   빨라진 만큼 처음 판정 안 하는 구간도 약 5 mm 로 늘어 시작을 25 -> 27.5 로 (옆 블록에 얹히는 높이 +21 보다 위에서 판정 시작)
PLACE_FAST_DZ = 37.5        # 여기까지는 나르는 속도로 내려감 [mm] (전: APPROACH_DZ 50)
PLACE_CONTACT_FORCE = 3.0   # 반력이 이만큼 늘면 바닥(자갈)에 닿음 [N] (블록을 든 채라 측정 때 2N보다 조금 크게)
PLACE_STIFF_Z = 500.0       # 누름 하강 중 Z 강성 [N/m]
PLACE_TIMEOUT = 15.0        # 블록 하나 최대 누름 하강 시간 [s]

# ---------- 벽까지 밀기 ----------
PUSH_VEL, PUSH_ACC = 5, 5
PUSH_STIFFNESS = 200
PUSH_CONTACT_FORCE = 4     # 3N은 바닥 마찰만으로 벽 전에 멈춤 -> 4N (block_place_rows와 같음)
# 12-15 사용자: "밀 때 물체가 안 느껴지면 멈추게 해 줘야 할 듯, 이미 들어가 있으면 허공을 밀고 있더라"
#   (예전엔 벽 힘 4 N 이 올 때까지 최대 거리(1~3줄 PUSH_MAX_DIST, 4줄 100 mm)를 다 감).
#   블록을 끌면 바닥 마찰이 약 3 N 이라, 이 거리를 가는 동안 PUSH_LOAD_FORCE 도 한 번 안 느껴지면 밀 블록이 없다고 보고 멈춤.
#   거리: 4줄 당기는 자리(X 701.53) → 블록 뒷면 약 33 mm (+ 여유), 1~3줄도 블록까지 SHIFT_DX 60 − 반 블록 정도라 같은 값.
PUSH_FREE_MM = 45.0        # 이만큼 가도록 블록이 안 느껴지면 멈춤 [mm]
PUSH_LOAD_FORCE = 1.5      # 이 힘 이상이 한 번이라도 느껴지면 '블록을 밀고 있음' [N] (마찰 약 3 N, 잡음 약 0.3 N)
# 줄마다 따로 (1~3줄 번호: 접촉 판단 힘 [N]). 없는 줄은 PUSH_CONTACT_FORCE
#   3줄: 실기에서 X, Y 밀기 모두 덜 밀림 (자갈 없을 때도) -> 6N으로 올리니 잘 밀림 (2026-12-12)
#   1, 2줄도 같은 값으로 맞춤 (4줄은 아래 ROW4_PUSH_FORCE)
#   12-17 사용자 "4번째줄처럼 123줄도 다 바꿔줄레 힘을, 순응제어하고": 6 N·강성 200 -> 4줄 -X 와 같은 25 N·1000.
#   거리: 벽까지 33~48 mm (로그) + 25 N 이 나오는 25 mm = 58~73 mm < PUSH_MAX_DIST 80. +Y (쥔 채) 는 이미 4줄과 같은 15 N·1000
#   12-17 사용자 "25n으로한거같은데 그건 다시 원상복귀하고 해보자": 25 N·1000 -> 원래 6 N·200
ROW_PUSH_FORCE = 6.0
ROW_PUSH_STIFFNESS = PUSH_STIFFNESS
PUSH_MAX_DIST = 80.0       # 시작점이 놓은 X + SHIFT_DX(60)라 60이면 놓은 X에서 멈춤 -> 20mm 더
# 4줄 -X 밀기 (12-16 사용자 "힘 더 주자 ... 돌이 끼여있으면 못 밀을 때가 ... 진짜 억지로 끼워놓을 정도로"): 4 N -> 25 N.
#   힘 = 강성 x (목표 - 실제). 강성 200 N/m 이면 끝까지 가도 약 13 N 이라 힘 기준만 올리면 안 나옴 -> 1000 으로 같이 올림
#   (25 N 에 25 mm 더 감, 4 N·200 의 20 mm 와 비슷해 걸리는 시간도 비슷). HMI 힘 정지 40 N 보다 낮게
# 12-17 사용자 "25n말고 그냥 6n으로하자 애초에 돌이 끼이질않으니까 이제" -> 1~3줄과 같은 6 N·200.
#   직전 실기 4줄 2번: X 668 에서 닿고도 25 N 이 안 나와 611 까지 57 mm 더 감 (손끝이 블록 윗면을 타고 넘은 것으로 봄)
ROW4_PUSH_FORCE = 6.0
ROW4_PUSH_X_STIFFNESS = PUSH_STIFFNESS
ROW4_PUSH_STIFFNESS = 1000       # +Y 밀기 (15 N) 용
# 4줄 +Y 밀기 (12-16 사용자 "4번째 줄 ... Y축으로 블록 잡고 움직이는 거 빼고 ... 1번2번3번 전부다 Y로 밀기 넣자"): -X 로 민 뒤 다문 손끝으로 옆에서.
#   힘 15 N: -X 25 N 으로 앞줄에 끼워 놓은 뒤라 1~3줄의 6 N 으로는 안 움직일 수 있음
ROW4_PUSH_Y_FORCE = 15.0
ROW4_PUSH_Y_DIST = 45.0          # 1번: 블록까지 17.5 + 틈 + 15 N 이 나오는 거리 15
ROW4_PUSH_Y_SHIFT = (40.0, 28.0, 28.0)      # 칸마다 놓은 Y 에서 -Y 로 떨어진 시작 거리 (1·2번은 1~3줄과 같은 값)
ROW4_PUSH_Y_Z = 34.0            # 1·2번 미는 높이 (1~3줄과 같음. 블록 윗면 약 -10.5)
#   3번은 -Y 경계석과 사이에 손끝이 못 들어감 -> 경계석 위로 지나가며 밈. 경계석 윗면 약 -17 (손끝이 눌린 로그), 블록 윗면 약 -10.5
ROW4_PUSH_Y_Z3 = 37.5
ROW4_PUSH_Y_Z3_MAX = 39.5       # 경계석에 닿아 이보다 높아져야 하면 블록 위로 미끄러지므로 안 밈
BLOCK_PITCH_Y = 24.7             # 밀어 붙인 블록 사이 거리 [mm] (로그: 1번 159.3, 2번 134.5 에서 멈춤)
# 1~3줄 모든 칸 쥔 채 +Y 밀기 (12-16 사용자 "4번째줄 3번째꺼에서 y+방향으로도 밀어야할듯" → "모든줄 ... 넣어줘 3번째에"): 벌리기 전에 블록을 쥔 채로 2번·1번 쪽으로 밀어 붙임.
#   옆에서 못 미는 이유: 3번과 -Y 벽 사이에 손가락이 들어갈 틈이 없음 (그래서 전에는 3번만 Y 밀기가 없었음)
HELD_PUSH_Y_FORCE = 15.0    # [N] 블록 3개를 같이 끄는 마찰(개당 약 3 N)보다 크게
HELD_PUSH_Y_STIFFNESS = 1000
# 12-17 사용자 "블록을 놓을때 땅을 눌러서 그런것도 있는거같애": 닿음 기준 3 N 인데 멈출 때는 2~12 N 으로 누르고 있고 (로그),
#   그대로 +Y 로 끌어서 자갈이 밀림 -> 1~3줄은 닿은 뒤 이만큼 들어 누르는 힘을 풀고 밂. 벌리면 이만큼 떨어짐 [mm]
HELD_LIFT = 2.0
# 타고 넘었을 때 되돌아오기: 4줄에 먼저 넣고 (아래), 1~3줄에도 같게 (12-16 사용자 "1~3줄에도 똑같이 넣어줘". 2줄 3번이 22.9 mm 가서 2번 위에 놓인 적 있음)
# 4줄 쥔 채 +Y (12-16 사용자 "벽있어서 괜찮을거같은데 한번해보자"): 블록이 벽에 걸쳐 떠 있어 앞 블록·경계석을 타고 넘을 수 있음
#   -> 평소 자리보다 HELD_OVER 넘게 가면 놓지 않고 평소 자리 - 1 mm 로 되돌아와 다시 내림
HELD_EXTRA = 17.0      # 목표 = 평소 자리 + 이 값 [mm] (15 N 이 나오는 거리 15 + 2). 막히지 않아도 여기까지만
HELD_OVER = 4.0        # [mm] 1~3줄 1번이 멈춘 자리는 평소 자리 -1.5 ~ +2.4 였음
# 4줄 윗면 누르기 (12-16 사용자 "4번째 줄은 누르는것도 해야할듯 z아래방향으로"): -X 밀기 뒤 다문 손끝으로 누름.
#   4줄은 먼 쪽 벽 위에 걸쳐 놓고 -X 로 밀어 떨어뜨리므로 뒤쪽이 떠 있을 수 있음 -> 뒤쪽 먼저, 그다음 가운데
#   놓인 블록 윗면은 약 Z -9.5, 벽에 걸쳐 있으면 약 +5.5
ROW4_PRESS_BACK = 22.0          # 뒤쪽 누르는 자리 = 가운데 + 이 값 (1차 640 - 618)
ROW4_PRESS_START_Z = 74.0
PRESS_START_DZ = 40.0            # 누르기 시작 Z = 놓은 Z + 이 값 (12-16 "애초에 좀 아래까지 이동": 윗면은 놓은 Z + 약 27 -> 13 mm 위에서 시작. 22 를 넘지 않음)
ROW4_PRESS_MIN_Z = 17.0         # 목표 Z. 윗면보다 20 mm 넘게 아래여야 30 N 이 나옴 (강성 1500)
ROW4_PRESS_FORCE = 6.0           # [N] (12-17 사용자 "30말고 6으로", 전 30: HMI 힘 정지 40 N 보다 낮게. 실제 멈춤 30.1~33.5 N). 6 N 은 윗면 닿고 약 4 mm (강성 1500)
ROW4_PRESS_VEL, ROW4_PRESS_STIFF_Z, ROW4_PRESS_TIMEOUT = 10.0, 1500.0, 15.0
# 1~3줄도 매번 누름 (12-16 사용자 "그냥 매번 누르게하자"). 높이·힘은 4줄과 같은 값, 자리는 밀기가 멈춘 곳에서 계산 (12-16 로그)
PRESS_FROM_HIT_Y = 22.5          # 블록 가운데 Y = +Y 밀기가 멈춘 Y + 이 값 (1번: 159.2 에서 멈춤, +Y 벽 193.96 - 블록 반 12.25 = 181.7)
PRESS_HIT_Y_TOL = 5.0            # 블록 가운데가 평소보다 이만큼 넘게 +Y 로 가면 타고 넘은 것으로 봄 (12-16 3줄 1번: 168.63 에서 멈춤 -> 벽 바로 옆 191)
# +Y 밀기 하강 걸림 (12-16 사용자 "안 닿고 내려놓으면 기존처럼 하고 닿을 때마다 1mm씩 줄여서 이동하고 y 미는 게"):
#   놓기가 벽에 걸려 -Y 로 5 mm 옮겨 놓으면 밀기 시작점(놓은 Y - SHIFT_DY)도 같이 5 mm 밀려 -Y 경계석에 닿음
#   -> 내려가다 닿으면 들어 올려 SHIFT_DY 를 1 mm 줄여(블록 쪽으로) 다시 내려감. 안 닿으면 예전 시작점 그대로
PUSH_Y_STEP = 1.0           # 닿을 때마다 줄이는 거리 [mm]
PUSH_Y_RETRIES = 5          # 최대 횟수 (4줄 1번 40 -> 35, 2번 28 -> 23. 1~3줄은 12-16 부터 쥔 채 밂). 22.5(블록 반 12.25 + 손끝 반 약 10.2) 아래면 손끝이 블록 위로 올라감. 그래도 닿으면 +Y 밀기 건너뜀
PUSH_Y_CLEAR_DZ = 25.0      # 밀기 높이보다 이만큼 위에서 하강 시작 [mm] (처음 0.45 s = 약 6 mm 는 판정 안 하므로 경계석 윗면보다 넉넉히 위)
PUSH_Y_DOWN_VEL = 15.0      # [mm/s]
PUSH_Y_DOWN_FORCE = 5.0     # 반력이 이만큼 늘면 닿음 [N]
PUSH_Y_DOWN_STIFF_Z = 1500.0    # [N/m] 5 N 에 3.3 mm. 500 이면 10 mm 나 밀려야 5 N 이라 밀기 높이 근처에서 닿은 것을 놓침
PUSH_Y_Z_TOL = 2.0          # 5 N 이 안 됐어도 밀기 높이보다 이만큼 넘게 덜 내려갔으면 닿은 것으로 봄 [mm] (약 3 N)
# ---------- 1~3줄: 벽 쪽 앞을 들어 기울여서 놓기 (12-17, 끄기: launch tilt_test:=false) ----------
# 처음엔 1줄 1번만, 12:18 사용자 "3번째줄까지 다 넣어봐" -> 1~3줄 9칸. 2·3줄은 벽 대신 앞줄 같은 칸 블록의 뒷면에 댐
# 왜: 사용자 "애초에 놓을때 기울여서 놓을까? 그리퍼를 기울이는거지". 뒤쪽 모서리만 자갈에 대고 앞 손가락은 벽 윗면 위로 나오게 해서
#     벽 바로 앞에 놓음 -> 자갈 위로 끄는 거리 약 23 -> 2 mm. 통째로 떨어뜨리기(14 mm 필요)보다 덜 튐
TILT_DEG = 12.0            # 그리퍼 위쪽을 +X 로 눕히는 각도 (블록 앞이 약 15.6 mm 들림). 12-17 오후 8° 로 잘못 바꿨다가 사용자 "12도로 되돌려야지"
TILT_GRIP_UP = 5.0         # 평소보다 이만큼 위를 잡음 [mm] (앞 손끝이 벽 윗면보다 약 3 mm 위, 0 이면 4 mm 아래. 실기 값으로 계산)
                           #   12-18 사용자 "7mm말고 5mm만, 너무 불안해" (전 7): 앞 손끝이 벽 윗면보다 약 1 mm 위 (위 두 값 직선 보간, 미확인)
TILT_GAP_X = 2.0           # 눕고 나서 블록 앞면과 닿은 곳 사이 [mm] (전 0.5. 앞 손가락이 벌어질 자리. 남은 틈은 뒤에서 밀어 붙임)
TILT_CLEAR_DZ = 12.0       # 기울이고 벽 쪽으로 가는 높이 = 뒤쪽 모서리가 닿을 높이 + 이 값 [mm]
TILT_UP_DZ = 30.0          # 기울이고 세우는 동작은 그보다 이만큼 더 위에서 (자세가 도는 동안 벽·자갈에 안 닿게) [mm]
TILT_HIGH_DZ = 4.0         # 예상보다 이만큼 넘게 높은 데서 닿으면 벽에 걸린 것 -> 평소 자리에 놓음 [mm]
TILT_SINK = 6.0            # 예상보다 이만큼 아래까지 내려가 봄 [mm]
TILT_RELEASE_DZ = 1.0      # 닿은 뒤 이만큼 들고 벌림 (모서리로 자갈을 누르지 않게) [mm]
# 모서리 닿기 (12-17 사용자 "바닥에 닿는힘이 좀 쎈거같은데"): 전 15 mm/s·500 N/m·3 N (= 평소 놓기 값)
TILT_CONTACT = 3.0         # [N] (2 로 낮췄더니 12:29 1줄 3번이 8 mm 위에서 닿았다고 오판)
TILT_BACK_Y = 2.0          # 쥔 채 +Y 로 붙인 뒤 그 높이에서 떼는 거리 [mm] (0.5 -> 1 "좀 밀고 1mm때고 놔" -> 2 "1mm안때는데? 2mm로 바꿔야하나?" 12-17)
TILT_FLAT_VEL = 8.0        # 기울이기 전 평평하게 자갈 높이를 재는 하강 [mm/s] (평소 15 에서 닿은 순간 4~23 N)
TILT_DOWN_VEL = 6.0        # [mm/s]
TILT_DOWN_STIFF_Z = 500.0  # [N/m]
# 벽 느끼기 (12-17 사용자 "부딪혀서 순응제어 넣고 그만큼 뒤로가게할까?" -> "벽에 닿아야지 순응제어를 하지 닿지도않았잖아")
#   12:15 실기: X 385.9 까지 갔는데 안 닿음 -> 사용자 "벽에 닿을정도로가지도않았어 이동거리만 늘리면돼": 놓는 각도 그대로, 거리만 늘림
TILT_X_OFF = 0.4           # 벽에 닿는 X 가 계산과 다른 양 [mm]. 12-17 12:2x 실기 2칸: -9.16, -10.36
TILT_SENSE_DZ = 1.0        # 벽 쪽으로 갈 때 뒤쪽 모서리가 자갈 위로 뜨는 높이 [mm]
TILT_SENSE_START = 8.0     # 계산한 벽보다 이만큼 앞에서 내려가 벽 쪽으로 감 [mm]
TILT_SENSE_OVER = 2.0      # 예상 벽보다 이만큼만 더 감 [mm] (전 7. 12-17 사용자 "너무 많이 밀어서 벽에 닿아서 그리퍼까지 다는 현상")
TILT_BED_DY = 80.0         # 앞 칸에서 잰 자갈 높이를 쓰는 Y 범위 = 같은 인도 [mm]
TILT_SQUEEZE_DZ = 26.0     # 높게 걸렸던 칸은 이만큼 위에서부터 힘을 보며 내려감 (옆 블록 높이 15 보다 위) [mm]
TILT_BLIND_X = 3.0         # 벽을 못 느꼈을 때 좌표보다 이만큼 벽에서 더 떨어뜨려 놓음 [mm]
TILT_WALL_FORCE = 3.0      # [N] (전 5. 덜 누르게. 일찍 잘못 느껴도 조금 덜 간 자리에 놓일 뿐임)
TILT_WALL_STIFF = 3000     # [N/m]
TILT_REBASE_S = 1.0        # 출발하고 이 시간(약 2.5 mm)은 판정 안 함 [s] (12:28 1줄 2번: 0.4 mm 만에 반대 방향 -5.3 N 으로 '벽' 오판)
TILT_VEL, TILT_ACC = 20, 20      # 기울이기·되돌리기 속도


BLOCK_HALF_X = 37.5
TIP_HALF_X = 12.5          # -X 로 밀 때 손끝(TCP)에서 블록 뒷면까지 (1차 PRESS_FROM_HIT_X 50 - 37.5)
# 3장씩 쌓는 방식 (12-28 사용자, stack:=triple). 폭 75 mm 를 경계석 위에서 물고 놓음: U 가로 3장 한 번에, W 세로 한 장 (양 끝), D 가로 2장, C 세로 2장 (12-29 사용자: 2장이 남으면 2장을 놓고 한 장)
#   손가락이 앞 블록 쪽(X)에 없어서 더 낮게 내려가 앞 블록·벽에 붙인 뒤 놓을 수 있음. 부분 보수(repair)에서 쓰는 잡는 법과 같음
OPEN.update(U=95, W=95, D=95, T=95, C=95)
AFTER.update(U=85, W=85, D=60, T=85, C=60)      # 놓을 때는 한쪽 약 5 mm 씩만 벌림
HELD.update(U=(71, 78), W=(71, 78), D=(45, 53), T=(71, 78), C=(45, 53))     # T: 세로 3장 한 번에 (12-28 사용자). U 를 90도 돌려 손가락이 줄 앞뒤로 오게 놓음
W_HALF = {**CL.HALF, "U": CL.HALF["H"], "W": CL.HALF["V"], "T": 36.75, "D": CL.HALF["H"], "C": 24.5}           # 블록 반 길이 (X 방향): H 37.5, V 12
UNIT_DROP = 8.3            # 놓을 때 블록 밑면 = 자갈 + 이 값. 손끝은 자갈 위 약 14 (+15 - 무는 깊이 9), 경계석 돌기는 약 10. 더 깊이 물면 그만큼 높여야 함
COL_DROP = 12.0            # T 를 앞줄 뒤에 놓을 때: 앞 손끝이 앞 블록 윗면(자갈 위 약 14~15.5) 위를 지나므로 더 높게 (손끝 약 18). 블록 밑면은 그 윗면보다 2~3 mm 아래라 밀어 붙일 수 있음
UNIT_SIDE = 1.2            # 폭 가운데로 내려간 뒤 쥔 채 맞추는 벽 쪽으로 옮기는 거리 (양쪽 틈 약 1.4) [mm]
UNIT_SIDE_LAST = 0.6       # 마지막 줄은 경계석 높이에서 옮기므로 덜 [mm]
PILE_DEPTH = {"U": 24.5, "W": 24.5, "T": 24.5, "D": 15.3, "C": 15.3, "H": H_DEPTH}     # 손이 윗면에서 내려가는 깊이. U·W·D 는 손끝이 약 9 mm 뭄 (블록 두께 15)
#   12-28 18:08 실물: 20.3 (4.8 mm) 이면 손가락이 닫히며 내려오다 폭 83 에서야 윗면 아래로 들어감 -> 77.8 에서 막히고 45 N 으로 눌러 두산 안전 정지.
#   24.5 면 폭 89 에서 들어가 한쪽 여유가 4.7 -> 7.7 mm. H 는 인도에서 앞 블록 옆으로 손끝이 들어가야 해서 그대로
GRIP_STIFF_Z = 1000.0      # 닫는 동안의 Z 강성 [N/m]. 손끝이 내려오며 블록을 눌러도 손이 따라 올라가게
ASIDE_UP, ASIDE_DOWN, ASIDE_HIGH = 15.0, 8.0, 7.0      # 꺼내 두기: 예상 위 이만큼에서 힘을 보며, 아래로 이만큼까지. 이보다 높게 닿으면 다른 물건 [mm]
                           # (12-28 17:25 실물: 예상보다 2.7 높은 데서 닿음)
ROAD_VIEW = (540.0, -68.0, 275.0)      # 도로를 찍는 TCP (화면 가운데가 X 510, Y 15)
RELEASE_DZ = 9.3           # 놓을 때 블록 밑면 = 자갈 + 이 값 (2026-12-23 실제로 12개 놓은 높이 32.5). 옆 블록 윗면보다 약 6 mm 아래
PLACE_TILT = 12.0          # 가로 블록만 (세로는 기울이지 않음: 2026-12-24 사용자). 놓을 때 앞(-X)을 드는 각도 [deg]. 바닥까지 내리면 앞 손끝(블록 윗면 아래 약 4 mm)이 앞 블록 윗면보다
                           # 낮아져 부딪히므로 듦
PLACE_TILT_GAP = 0.5       # 기울이기 전에 앞 블록에서 떼는 거리 = 눕고 난 뒤 틈 [mm]
PLACE_TILT_MIN = 0.0       # 12-24: 1 -> 0 (실제로 0.5~0.8 mm 더 내려감). 뒤쪽 모서리를 잰 자갈보다 이만큼 아래까지만 내림 (앞 손끝이 앞 블록에 안 닿게) [mm]
PLACE_TILT_VEL = 10.0      # [mm/s]
PLACE_TILT_HIGH = 5.0      # 자갈보다 이만큼 넘게 위에서 닿으면 기록에 남김 [mm]
PLACE_TILT_UP = 30.0       # 놓은 뒤 기울인 채 이만큼 올라가서 세움 [mm]
DROP_DX = (3.0, 4.0, 2.0)  # 앞 블록에서 이만큼 떨어져 내려감. 걸리면 다음 값으로 [mm]
DROP_DX_LAST = (1.5, 2.2, 0.8)      # 마지막 자리는 먼 쪽 벽 때문에 덜 비킴
# 앞에 블록이 있으면: 집기 전에 사진으로 앞 블록 뒷면을 재서 그 자리로 바로 내려감 (2026-12-24 사용자. 땅이 흐트러지지 않게 평소에는 안 밂).
# 걸렸을 때만 NEAR_DX 만큼 떨어져 내려 쥔 채 -X 로 살짝 밀어 붙임. 사진으로 못 쟀으면 처음부터 FAR_DX 로 떨어져 내려 밀어서 찾음
FRONT_MAX = 7.0            # 잰 뒷면이 계산과 이보다 다르면 안 믿음 [mm]
NEAR_DX, NEAR_OVER, NEAR_BACK = (PLACE_RETRY_SHIFT,), 6.0, 0.2     # 쟀을 때: 닿으면 옮기는 거리 (1차와 같은 5), 계산한 자리보다 더 밀어 보는 거리
                           # (12-24: 3 -> 6, 약 6 N. 3 N 으로는 줄마다 틈이 남아 6장 뒤에 약 2.5 mm 밀림), 물러나는 거리 [mm]
WOOD_W, TIP_HALF_Y = 24.5, 10.2      # 블록의 실제 폭 (사진에서 간격 24.8, 1차 24.7), 다문 손끝의 Y 반폭 [mm]
SIDE_OVER = 3.0            # 아래쪽 인도 5·4번: 쥔 채 옆으로 붙일 때 계산한 자리보다 더 가 보는 거리 (이만큼 세게만 눌림: 1 mm 에 1 N) [mm]
SIDE_TOL = 1.0             # 옆면 사진이 이만큼은 틀릴 수 있어, 이미 밀어 둔 블록은 이보다 더 들어왔을 때만 다시 밂 [mm]
SIDE_ROOM = 1.5            # 옆 블록 때문에 이 블록을 -Y 로 비켜 놓을 수 있는 최대 거리 [mm]
OFF_MAX_V = 1.0            # 세로 블록을 놓을 때 치우침 때문에 옮기는 최대 거리 [mm]
CURB_FORCE = 12.0          # 걸친 블록을 밀 때 멈추는 힘 [N]
END_MIN = 0.4                # 벽에 맞추는 블록의 끝이 기준선에서 이보다 모자라면 밂 [mm] (12-24 녹화 사진: 벽에 붙인 세로 블록은 7번 중 6번이 0.2 이하. 사용자: 0.7 보다 빡빡하게)
GAP_MIN = 0.7                # 사진에서 벽·옆 블록과의 빈틈이 이보다 크면 밂 [mm] (12-24 실제 사진: 붙은 블록 0~0.5, 떨어진 블록 1.0~4.5)
CURB_BELOW_TOP = 2.0         # 경계석 위에서 밀 때 손끝 높이: 블록 윗면보다 이만큼 아래 [mm]
CURB_TIP_MIN = 11.5          # 그래도 자갈보다 이만큼은 위 (경계석 돌기는 높은 곳이 자갈 위 약 10 mm) [mm]
CURB_SHORT, CURB_RAISE = 3.0, 0.6      # 블록에 닿을 자리보다 이만큼 못 가고 멈추면 걸린 것 -> 이만큼 높여 다시 [mm]
OFF_H = -1.4                 # 가로 블록 가운데가 손에서 벗어난 거리 [mm]. 실제 놓인 자리로 본 7장 (12-24): -1.6 -0.3 -1.3 -2.2 +0.5 -1.7 -2.9
CURB_MORE, CURB_TRIES = 2.5, 3         # 그래도 걸쳐 있으면 다음에는 이만큼씩 더 안쪽까지 밂 [mm], 모두 몇 번 (12-24: 0.7 mm 로는 두 번 다 안 움직임)
CURB_OUT, CURB_IN = 8.0, 0.7       # 걸친 블록 밀기: 벽에서 바깥으로 떨어져 내려가는 거리, 블록 끝을 벽 안쪽으로 넣는 거리 [mm]
OFF_MAX = 5.0              # 쥔 블록이 손 가운데에서 이보다 벗어났다고 나오면 안 믿음 [mm]
SHIFT_DY = {"H": 1.5, "V": 0.8, "U": 0.8, "W": 0.8, "T": 0.8, "D": 0.8, "C": 0.8}     # X 로 옮겨도 닿으면 Y 로도 옮겨 볼 거리 (블록을 가운데로 못 잡은 경우. 옆 벽까지 1.4~2.2 mm 뿐이라 5 는 안 됨) [mm]
FAR_DX = (8.0, 10.0, 6.0)  # 못 쟀을 때: 앞 블록에서 떨어지는 거리. 자리가 5 mm 틀려도 앞 블록 위로 내려가지 않음 [mm]
FAR_OVER = 6.0             # 계산한 자리보다 이만큼 더 앞까지 밀어 봄. 자리가 맞으면 약 6 N 에서 끝남 [mm]
FAR_BACK = 0.5             # 닿은 뒤 이만큼 물러나서 놓음 (누를 때 앞 블록에 걸리지 않게) [mm]
DROP_CLEAR_DZ = 20.0       # 놓는 높이보다 이만큼 위에서 접촉 감지 하강 시작 [mm]
DROP_Z_TOL = 1.5           # 이만큼 넘게 덜 내려갔으면 걸린 것 [mm]
SLIDE_FORCE, SLIDE_STIFFNESS = 8.0, 1000    # 쥔 채 붙이기: 멈추는 힘 [N], 강성 [N/m] (1 mm 먼저 닿으면 1 N 이라 미는 힘은 3~4 N 을 안 넘음)
                           # 4 N 이었을 때 0.3~0.8 mm 만에 4.2~4.6 N 으로 잘못 멈춰 틈이 남음 (2026-12-23 5·11번)
# 패턴 2 (가로 12장, 남는 틈 0.1~0.3 mm): 누른 뒤 뒤에서 밀어 붙임. 미는 높이는 1차 1~3줄과 같은 TCP Z 34
PACK_DZ, PACK_UP = 10.8, 25.0       # 미는 TCP Z = 자갈 + PACK_DZ, 그 위로 드는 거리 [mm]
PACK_LOW_TOL = 3.0         # 밀려고 내려간 손끝이 목표보다 이보다 높으면 블록 위로 지나갈 수 있어 밀지 않음 [mm]
SIDE_BELOW_TOP, SIDE_LOW_TOL = 3.0, 1.5     # 옆(Y)에서 밀 때 손끝: 누를 때 잰 윗면보다 이만큼 아래 (12-28 사용자 "위쪽을 밀게". 전에는 약 7.5), 이보다 더 높게 서면 안 밂 [mm]
PACK_CLEAR, PACK_DIST = 5.0, 20.0   # 블록 뒷면에서 떨어져 내려가는 거리, 최대로 미는 거리 [mm] (6 N 이 나오는 거리 6 포함)
TOP_DZ, TOP_HIGH = 15.8, 3.0        # 다 들어갔을 때 윗면 = 자갈 + TOP_DZ. 이보다 TOP_HIGH 넘게 높으면 덜 들어간 것
                                    # 가운데만 누르므로 (사용자 결정) 5 -> 3: 한쪽 끝만 6 mm 들려도 가운데는 3 mm 만 높음
V_RETRY_Y = 0.8            # 세로 블록이 옆 벽에 걸리면 Y 로 옮겨 볼 거리 [mm]
BACKOFF = 3.0
ROOM_FORCE = 10.0          # 마지막 줄 앞·걸린 뒤에 자리를 만들 때 미는 힘 [N] (앞의 여러 줄이 같이 붙게 조금 더 세게)
TURN_MAX, TURN_X = 1.0, 20.0           # 밀어 붙인 가로 블록이 벽과 이보다 틀어졌으면 [deg] 처진 쪽 끝 (가운데에서 이만큼) 을 다시 밂 [mm]
JAM_TRIES = 2              # 놓다가 이만큼 걸리면 더 넣어 보지 않고, 돌려놓고 옆을 정리한 뒤 자리를 다시 잼 (12-24 사용자)
LIFTS = 2                  # 놓은 블록이 솟아 있을 때 다시 집어 드는 횟수. 그래도 안 되면 사람에게 물음
LIFT_OVER, LIFT_BITE = 1.0, 4.0        # 다시 집을 때 손끝은 옆 블록 윗면보다 이만큼 위, 솟은 부분을 이만큼은 물어야 함 [mm]
PUT_BACKS = 2              # 걸린 블록을 적재대에 돌려놓고 자리를 만드는 횟수. 그래도 안 되면 사람에게 물음
PUSH_TIMEOUT = 20.0

# ---------- 툴 / TCP ----------
TOOL_NAME = "Tool Weight"
TCP_NAME = "GripperDA_v1"


def tilt_ori(ori, deg):
    """두산 자세 (RX, RY, RZ = ZYZ) 를 BASE Y 축으로 deg 만큼 돌린 자세. +면 그리퍼 위쪽이 +X 로 눕고 -X 쪽 손가락이 올라감."""
    a, b, c = (math.radians(v) for v in ori)
    t = math.radians(deg)
    # R = Rz(a) Ry(b) Rz(c) 의 셋째 열(도구 z)과 셋째 행만 있으면 ZYZ 를 다시 구할 수 있음
    ca, sa, cb, sb, cc, sc = math.cos(a), math.sin(a), math.cos(b), math.sin(b), math.cos(c), math.sin(c)
    col3 = (ca * sb, sa * sb, cb)
    row1 = (ca * cb * cc - sa * sc, -ca * cb * sc - sa * cc, ca * sb)
    row3 = (-sb * cc, sb * sc, cb)
    ct, st = math.cos(t), math.sin(t)
    zx, zy, zz = ct * col3[0] + st * col3[2], col3[1], -st * col3[0] + ct * col3[2]
    n31, n32 = -st * row1[0] + ct * row3[0], -st * row1[1] + ct * row3[1]
    return (math.degrees(math.atan2(zy, zx)), math.degrees(math.acos(max(-1.0, min(1.0, zz)))),
            ori[2] + (math.degrees(math.atan2(n32, -n31)) - ori[2] + 180.0) % 360.0 - 180.0)      # 원래 RZ 와 가까운 쪽 값


def layers_gone(before, after):
    """집기 전후 사진에서 그 칸이 몇 층 낮아졌는지 (eyes.rack 의 칸 값 둘). 못 쟀으면 None.
    크기만 안 맞아 ok 가 아닌 칸도 높이는 믿을 수 있으므로 씀. 블록도 적재판도 안 보이면(0층, ok 아님) 모름."""
    if after["count"] is None or (after["count"] == 0 and not after["ok"]):
        return None
    if before["count"] == 1 and after["count"] == 0:             # 마지막 한 장이 없어졌음. 빈 칸의 높이는 자갈 알갱이 등으로 들쭉날쭉 (2026-12-24 0.4층)
        return 1.0
    a, b = (r["count"] if r.get("layers") is None else r["layers"] for r in (before, after))
    return a - b


def wrap_deg(a):
    """각도를 (-180, 180] 으로."""
    while a > 180.0:
        a -= 360.0
    while a <= -180.0:
        a += 360.0
    return a


def main(args=None):
    # 12-14: 작업 노드가 시작 2~3 s 만에 스레드 안에서 죽음 (exit -6 / -11, 커널 로그: libc 안 NULL 참조).
    #        로그 파일이 비어서 어디서 죽는지 모름 -> 죽을 때 모든 스레드의 파이썬 위치를 파일에 남김
    import faulthandler
    import os
    crash_log = os.path.expanduser("~/.ros/log/block_place_stock_crash.log")
    _crash_f = open(crash_log, "a")
    _crash_f.write(f"\n===== 시작 {time.strftime('%Y-%m-%d %H:%M:%S')} pid {os.getpid()} =====\n")
    _crash_f.flush()
    faulthandler.enable(file=_crash_f, all_threads=True)

    rclpy.init(args=args)
    node = rclpy.create_node("block_place_stock", namespace=ROBOT_ID)
    DR_init.__dsr__node = node

    try:
        from DSR_ROBOT2 import (
            movel, amovel, movej, wait, check_motion, change_operation_speed,
            get_current_posx, get_current_tool_flange_posx, get_tool_force,
            set_robot_mode, set_tool, set_tcp, get_tcp,
            ROBOT_MODE_MANUAL, ROBOT_MODE_AUTONOMOUS,
            set_ref_coord, task_compliance_ctrl, release_compliance_ctrl,
            DR_BASE, DR_TOOL, DR_MV_MOD_ABS, DR_QSTOP, DR_SSTOP,
        )
        from DR_common2 import posx
        from dsr_msgs2.srv import MoveStop
    except ImportError as e:
        node.get_logger().error(f"DSR_ROBOT2 import 실패: {e}")
        rclpy.shutdown()
        return

    log = node.get_logger()

    # 잡는 깊이는 실행할 때 바꿀 수 있게 (빌드 없이 조정): ros2 run rokey block_place_stock --ros-args -p grip_depth:=30.0
    grip_depth = float(node.declare_parameter("grip_depth", GRIP_DEPTH).value)
    log.info(f"잡는 깊이 grip_depth = {grip_depth:.2f} mm (윗면 - 이 값에서 잡음)")

    # 설치 구역 기본값 (HMI [계획 적용]으로 바꿀 수 있음)
    area0 = str(node.declare_parameter("area", "upper").value)
    pattern0 = str(node.declare_parameter("pattern", "1").value)       # HMI 없이 돌릴 때의 패턴 (1, 3)
    if area0 not in AREA_KO:
        raise ValueError(f"area={area0} 없음. 가능한 값: upper, lower, both")
    log.info(f"설치 구역 기본값: {AREA_KO[area0]}")

    # HMI 연동 (hmi_link.py)
    use_hmi = bool(node.declare_parameter("hmi", True).value)
    wait_hmi = bool(node.declare_parameter("wait_hmi", True).value)
    use_flat = bool(node.declare_parameter("flat", False).value)        # false: ② 평탄화 건너뜀
    place_tilt = bool(node.declare_parameter("place_tilt", False).value)     # 가로 블록을 기울여서 바닥에 닿으면 놓기. false: 카메라로 잰 자갈 바로 위에서 놓기
    pick_check = bool(node.declare_parameter("pick_check", True).value)     # 집은 뒤 사진을 다시 찍어 한 장 줄었는지 확인 (05-1)
    relevel = bool(node.declare_parameter("relevel", True).value)           # 05-8: 놓기 전에 땅을 보고, 나쁘면 그 자리만 스크래퍼로 고름. false: 안 봄
    tamp_on = bool(node.declare_parameter("tamp", True).value)              # 05-8: 쓴 뒤 다짐판으로 두드림 (판이 들어갈 자리가 있을 때). false: 쓸기만
    old_way = tilt_test = bool(node.declare_parameter("old_way", False).value)  # true: 1차처럼 기울이고 옆으로도 밂
    triple = str(node.declare_parameter("stack", "slots").value) == "triple" and not old_way     # 적재대: triple = 3장씩 나란히 (자리 자유), slots = 4칸
    tamp_only = bool(node.declare_parameter("tamp_only", False).value)  # true: [시작]을 누르면 다지기만 (launch tamp_only:=true)
    use_inspect = bool(node.declare_parameter("inspect", False).value)  # false: ④ 단차 검사 건너뜀
    depth_inspect = bool(node.declare_parameter("depth_inspect", True).value) and not use_inspect     # HMI [④ 단차 검사]를 이 노드가 깊이로 직접 잼 (12-28). inspect:=true (롤러 검사 노드) 면 안 함
    discard_xy = [float(v) for v in node.declare_parameter("discard_xy", [0.0]).value][:2]   # 12-24 chan: 고정 자리 (안 주면 사진)
    discard_z = float(node.declare_parameter("discard_z", float("nan")).value)
    discard_fixed = len(discard_xy) == 2 and discard_z == discard_z
    discard_on = bool(node.declare_parameter("discard", True).value)                         # 항상 켬 (끄려면 -p discard:=false)
    if use_hmi:
        link = HmiLink(ROBOT_ID, n_cells=NUM_ROWS * NUM_COLS, rows=NUM_ROWS, cols=NUM_COLS,
                       stock_rows=2, stock_cols=2, max_stack=MAX_STACK,
                       calib={"floor_z": CL.GRAVEL, "block_t": BLOCK_H}, wait_start=wait_hmi, logger=log,
                       area=area0, inspect_here=depth_inspect)
    else:
        link = NullLink()

    # 12-14: DSR_ROBOT2 는 서비스를 찾기 전에 바로 요청을 보냄 -> 디스커버리 서버를 쓰면 찾는 데 약 0.8 s 걸려서
    #        첫 요청(set_robot_mode)이 사라지고 응답을 영원히 기다림 ([시작]을 눌러도 안 움직임).
    #        두산 서비스를 다 찾을 때까지 먼저 기다린다
    t_wait, dsr_clients = time.monotonic(), [c for c in node.clients if not c.srv_name.endswith(NO_SERVICE)]
    missing = [c.srv_name for c in dsr_clients if not c.wait_for_service(
        timeout_sec=max(0.1, 20.0 - (time.monotonic() - t_wait)))]
    if missing:
        log.warn(f"두산 서비스 {len(missing)}개를 20 s 안에 못 찾음 (bringup 확인): {missing[:5]}")
    else:
        log.info(f"두산 서비스 {len(dsr_clients)}개 찾음 ({time.monotonic() - t_wait:.1f} s)")

    # 12-15: 서비스를 찾아도 첫 요청이 사라져 멈추는 일이 또 있었다 (브링업 켠 지 12 s 만에 launch. 컨트롤러는
    #        ros2 service call 로 물으면 바로 답함). DSR_ROBOT2 는 시간 제한 없이 기다려서 한 번 사라지면 영원히 멈추고,
    #        HMI [홈]·그리퍼도 안 됨. 그래서 두산 함수를 부르기 전에 우리 클라이언트로 get_robot_mode 를
    #        3 s 제한으로 물어서, 답이 올 때까지 다시 묻는다 (최대 60 s). 답이 오면 요청·응답 길이 열린 것
    from dsr_msgs2.srv import GetRobotMode
    ping_cli = node.create_client(GetRobotMode, "dsr_controller2/system/get_robot_mode")
    t_ping, n_ping = time.monotonic(), 0
    while True:
        n_ping += 1
        fut = ping_cli.call_async(GetRobotMode.Request())
        rclpy.spin_until_future_complete(node, fut, timeout_sec=3.0)
        if fut.done() and fut.result() is not None:
            log.info(f"컨트롤러 응답 확인 ({n_ping}번째, {time.monotonic() - t_ping:.1f} s, 모드 {fut.result().robot_mode})")
            break
        fut.cancel()
        if time.monotonic() - t_ping > 60.0:
            log.error("컨트롤러가 60 s 동안 답하지 않음 -> 브링업 확인 후 launch 를 다시 띄우세요")
            node.destroy_node()
            rclpy.shutdown()
            return
        log.warn(f"컨트롤러 응답 없음 ({n_ping}번째) -> 다시 물어봄")

    eyes = Eyes(log)
    eyes.relevel = relevel and not old_way

    # 브링업이 모드를 자동으로 바꾸므로: 수동 -> 툴/TCP 설정 -> 자동
    set_robot_mode(ROBOT_MODE_MANUAL)
    set_tool(TOOL_NAME)
    set_tcp(TCP_NAME)
    set_robot_mode(ROBOT_MODE_AUTONOMOUS)
    wait(0.5)
    log.info("Robot mode -> AUTONOMOUS")

    def ensure_tcp(why):
        """공정 시작 전 TCP 확인 (12-15). 평탄화 정밀 모드는 F1_V5_TCP 로 바꿨다가 끝나면 되돌리는데,
        평탄화 노드가 강제로 꺼지면 되돌리지 못한 채 남는다. 이 노드는 켤 때 한 번만 TCP 를 정하므로 공정마다 다시 본다.
        컨트롤러는 TCP 선택을 수동 모드에서만 받으므로 켤 때와 같은 순서(수동 -> 설정 -> 자동)로. 그래도 다르면 멈춘다.
        자동으로 돌린 직후의 이동은 무시될 수 있어 1 s 기다린다 (feat scraper_pick mode_settle)."""
        cur = get_tcp()
        if cur == TCP_NAME:
            return
        log.warn(f"[{why}] TCP 가 '{cur}' 임 -> '{TCP_NAME}' 로 되돌림 (평탄화가 되돌리지 못했을 수 있음)")
        set_robot_mode(ROBOT_MODE_MANUAL)
        set_tcp(TCP_NAME)
        set_robot_mode(ROBOT_MODE_AUTONOMOUS)
        wait(1.0)
        if get_tcp() != TCP_NAME:
            raise StopJob(f"TCP 를 '{TCP_NAME}' 로 되돌리지 못함 (지금 '{get_tcp()}') - 펜던트에서 확인")

    def check_setup():
        """[시작]마다: TCP 길이, 카메라·그리퍼 신호, 순응 제어를 켰을 때 처지지 않는지 (높은 곳에서)."""
        from paving_stock.stock_depth import posx_to_T
        import numpy as np
        ensure_tcp("작업 시작")
        flange, tcp = list(get_current_tool_flange_posx(ref=DR_BASE))[:6], list(get_current_posx(ref=DR_BASE)[0])[:6]
        off = (np.linalg.inv(posx_to_T(flange)) @ posx_to_T(tcp))[:3, 3]
        if float(np.abs(off - [0, 0, TCP_LEN]).max()) > 0.5:
            stop_with("CONFIG_INVALID", f"TCP 길이가 {TCP_LEN:.0f} mm 가 아님 ({[round(float(v), 1) for v in off]}). 펜던트에서 확인")
        eyes.ready()
        go_travel(*tcp[:2])
        wait(0.3)
        z0 = get_current_posx(ref=DR_BASE)[0][2]
        set_ref_coord(DR_BASE)
        stiff = PLACE_STIFF_Z if old_way else STIFF_Z            # 실제 하강에 쓰는 강성으로 확인
        task_compliance_ctrl(stx=[3000, 3000, stiff, 200, 200, 200])
        try:
            wait(1.0)
            z1 = get_current_posx(ref=DR_BASE)[0][2]
        finally:
            release_compliance_ctrl()
        log.info(f"순응 제어 확인: 켰을 때 Z {z1 - z0:+.2f} mm (강성 {stiff:.0f} N/m)")
        prog["droop"] = max(0.0, z0 - z1)
        if abs(z1 - z0) > DROOP_MAX:
            stop_with("CONFIG_INVALID", f"순응 제어를 켜면 그리퍼가 {z1 - z0:+.1f} mm 움직임 (허용 {DROOP_MAX:.0f}). "
                                        f"'{TOOL_NAME}' 의 무게 설정이나 로봇 힘 센서 영점을 확인하세요")
        wait(0.3)

    def stop_with(code, msg):
        link.alarm(code, msg)
        raise StopJob(msg)

    link.on_speed = lambda v: change_operation_speed(int(v))     # HMI 속도 % (다음 동작부터, 컨트롤러 전체)

    # 놓는 자세 (그리퍼 방향). 잡는 자세는 RZ + PICK_DRZ
    # 12-14: 예전엔 '노드가 뜰 때의 현재 자세 = 놓는 자세'로 읽었음. HMI [홈]·관절 조작이 생긴 뒤 홈 자세(RY 138°)에서
    #        띄웠더니 그리퍼가 42° 기운 채로 적재대를 재러 다님 (처음 보는 동작, 측정도 전부 실패).
    #        -> 실기에서 쓰던 자세로 고정 (RY 180 = 그리퍼 수직 아래, RZ - RX = 0.5° 방향)
    current_pos, _ = get_current_posx(ref=DR_BASE)
    # RY 가 180 이면 그리퍼가 벌어지는 방향의 각 = RX - RZ (BASE X 기준). 인도가 틀어진 만큼 돌려 놓음
    RX, RY, RZ = PLACE_ORI
    RZ = wrap_deg(RX - RZ_YAW)
    RZ_PICK = wrap_deg(PLACE_ORI[2] + PICK_DRZ)
    RZ_WIDE = wrap_deg(RX - (90.0 + RZ_YAW))                    # 손가락이 인도 폭 방향으로 벌어지는 자세 (U, W 를 놓을 때)
    RZ_WIDE = wrap_deg(RZ_WIDE + 180.0 * round((RZ_PICK - RZ_WIDE) / 180.0))

    def put_rz():
        return RZ_WIDE if prog["wide"] else RZ

    def pick_rz(angle, d):
        """긴 변의 각이 angle 인 블록을 집는 RZ. H 는 긴 변의 양 끝, V 는 옆면을 잡음. 반 바퀴 중 평소 자세에 가까운 쪽."""
        rz = RX - (angle if d == "H" else angle - 90.0)
        near = RZ_PICK if d == "H" else RZ
        return wrap_deg(rz + 180.0 * round((near - rz) / 180.0))

    log.info(f"현재 위치: {[round(v, 2) for v in current_pos]} / 놓는 자세 고정 {PLACE_ORI} / 잡는 자세 RZ={RZ_PICK:.2f}")
    tilt = 180.0 - abs(current_pos[4])
    if abs(tilt) > 3.0:
        log.warn(f"지금 그리퍼가 수직에서 {abs(tilt):.0f}° 기울어 있음 (RY {current_pos[4]:.1f}) "
                 f"-> 첫 이동에서 수직으로 돌리며 올라감. 주변을 확인할 것")

    # ===================================== 3. 그리퍼 =====================================
    def grip():
        """오므림. 반환: 손끝 사이 폭 [mm]."""
        w = eyes.grip("close")
        link.gripper(True)
        log.info(f"오므리기 -> {w:.1f} mm")
        return w

    def release(width):
        w = eyes.grip(width)
        link.gripper(False)
        log.info(f"벌리기 {width} -> {w:.1f} mm")
        if abs(w - width) > 9:
            stop_with("GRIP_FAIL", f"그리퍼가 {width} mm 로 벌어지지 않음 ({w:.0f} mm)")

    # ===================================== 4. 이동 =====================================
    def move(x, y, z, vel=None, acc=None, rz=None, ori=None, tol=3.0):
        """ori: 기울인 자세 (RX, RY, RZ). 안 주면 평소처럼 수직 (RX, RY, rz). tol: 목표와 이보다 멀면 도착하지 못한 것 [mm]."""
        rx, ry, rz = ori or (RX, RY, put_rz() if rz is None else rz)
        link.checkpoint()                                       # HMI 일시정지면 여기서 기다림, 정지면 StopJob
        if vel is None:                                         # 나르기: 먼 쪽(FAR_X)이면 가속도 낮게
            far = max(x, get_current_posx(ref=DR_BASE)[0][0]) > FAR_X
            vel, acc = (FAR_VEL, FAR_ACC) if far else (VEL, ACC)
        log.info(f"이동 -> ({x:.2f}, {y:.2f}, {z:.2f}, RZ {rz:.1f})" + (f" 기울임 {180 - ry:.1f}°" if ori else ""))
        movel(posx(x, y, z, rx, ry, rz), vel=vel, acc=acc,
              ref=DR_BASE, mod=DR_MV_MOD_ABS)
        # 안전 정지나 갈 수 없는 자리면 movel 이 바로 끝나는데, 1차는 그대로 다음 동작을 했음 -> 도착했는지 확인
        for _ in range(5):
            now = get_current_posx(ref=DR_BASE)[0]
            if max(abs(now[k] - v) for k, v in enumerate((x, y, z))) < tol:
                return
            wait(0.1)
        link.checkpoint()
        stop_with("ROBOT_ERROR", f"목표 ({x:.0f}, {y:.0f}, {z:.0f}) 에 도착하지 못함 (지금 {[round(v) for v in now[:3]]})")

    def go_travel(x, y, rz=None):
        """지금 자리에서 이동 높이(TRAVEL_Z, 먼 쪽은 TRAVEL_FAR_Z)로 수직 상승 -> 그 높이로 (x, y) 위까지 이동 (자세도 여기서 바꿈)."""
        def high(px):
            return TRAVEL_Z if px < TRAVEL_FAR_X else TRAVEL_FAR_Z
        pos, _ = get_current_posx(ref=DR_BASE)
        if 180.0 - abs(pos[4]) > 2.0 or prog.get("tool"):                           # 기울인 채 멈췄던 경우: 자세 그대로 수직으로 먼저 (벽·블록 옆에서 안 돌게)
            move(pos[0], pos[1], max(pos[2], high(pos[0])), DOWN_VEL, DOWN_ACC, ori=(pos[3], pos[4], pos[5]))
        elif pos[2] < high(pos[0]) - 1.0:
            move(pos[0], pos[1], high(pos[0]), rz=pos[5])
        move(x, y, high(x), rz=rz)

    def move_down(x, y, z, rz=None):
        """목표 Z + COMPLY_DZ 까지 위치제어 -> 마지막 구간 순응제어 -> 접촉 없으면 위치제어로 보정."""
        rz = RZ if rz is None else rz
        move(x, y, z + COMPLY_DZ, DOWN_VEL, DOWN_ACC, rz=rz)

        log.info(f"순응 하강 -> ({x:.2f}, {y:.2f}, {z:.2f})")
        set_ref_coord(DR_BASE)
        task_compliance_ctrl(stx=DOWN_STX)
        try:
            movel(posx(x, y, z, RX, RY, rz), vel=DOWN_VEL, acc=DOWN_ACC,
                  ref=DR_BASE, mod=DR_MV_MOD_ABS)
            wait(0.3)
            pos, _ = get_current_posx(ref=DR_BASE)
            force = get_tool_force(DR_BASE)
        finally:
            release_compliance_ctrl()

        fz = force[2] if force != -1 else 0.0
        err = pos[2] - z
        log.info(f"하강 결과: 목표 Z={z:.2f}, 실제 Z={pos[2]:.2f} (차이 {err:+.2f}), Fz={fz:.2f} N")

        if abs(fz) >= DOWN_CONTACT_FZ:
            log.info("접촉 감지 -> 이 높이에서 정지")
        elif abs(err) > Z_TOL:
            log.info("접촉 없음 -> 위치제어로 목표 Z까지 보정")
            move(x, y, z, DOWN_VEL, DOWN_ACC, rz=rz)

    # ===================================== 5. 정지 서비스 =====================================
    # 컨트롤러 서비스 이름 = <namespace>/dsr_controller2/motion/move_stop (dsr_controller2.cpp svc_prefix_)
    stop_cli = node.create_client(MoveStop, "dsr_controller2/motion/move_stop")
    if not stop_cli.wait_for_service(timeout_sec=10.0):
        log.error("motion/move_stop 서비스를 찾지 못함 -> 접촉 정지가 안 되므로 종료")
        node.destroy_node()
        rclpy.shutdown()
        return

    def move_stop(mode=DR_QSTOP):
        req = MoveStop.Request()
        req.stop_mode = mode
        future = stop_cli.call_async(req)
        rclpy.spin_until_future_complete(node, future, timeout_sec=2.0)
        if not future.done():
            log.error("move_stop 응답 없음 (정지 안 됐을 수 있음)")

    # ===================================== 6. 적재대 윗면 측정 + 잡기 =====================================
    def tool_fz():
        f = get_tool_force(DR_TOOL)
        return f[2] if isinstance(f, list) else None

    def descend_contact(x, y, start_z, min_z, rz, vel, stiff_z, force_th, timeout, what, on_contact=None, on_base=None,
                        edge_z=None, ori=None, on_end=None, stiff_y=3000):
        """
        (x, y, start_z)에 있는 상태에서 순응 상태로 min_z 까지 천천히 내려가다 반력이 force_th 늘면 멈춘다.
        반환: (닿은 Z 또는 None, 안 닿은 이유 또는 None). 멈춘 자리에 그대로 있음 (순응은 풀고 나옴).
        edge_z (놓기, 12-16): 이 Z 보다 위에 있는 동안은 PLACE_EDGE_FZ / PLACE_EDGE_FXY 만 넘어도 닿음 (경계석). 옆 힘 최대값도 로그에 남김

        12-14 오판 수정: 기준 힘(f0)을 순응을 켜기 '전'에 재서, 켜는 순간 튀는 힘이 그대로 '닿음'이 됐음
          (적재대 4번 기둥: 시작 0.16 mm 만에 2.11 N -> 5개로 셈 / 1줄 2번 놓기: 0.2 mm 만에 4.39 N
           -> 12 mm 떠서 놓고 X 밀기도 그만큼 덜 내려감)
          -> 순응을 켜고 CONTACT_SETTLE 기다린 뒤 f0 를 잼, 기준 넘는 값이 CONTACT_HITS 번 연속일 때만 닿음
        """
        set_ref_coord(DR_BASE)
        task_compliance_ctrl(stx=[3000, stiff_y, stiff_z, 200, 200, 200])
        z, why = None, None
        try:
            wait(CONTACT_SETTLE)                                # 순응 켤 때 튀는 힘이 가라앉도록
            f0 = [v for v in (tool_fz() for _ in range(5)) if v is not None]
            if not f0:
                return None, "툴 힘 값을 읽지 못함"
            f0 = sum(f0) / len(f0)
            amovel(posx(x, y, min_z, *(ori or (RX, RY, rz))), vel=vel, acc=vel * 4, ref=DR_BASE, mod=DR_MV_MOD_ABS)
            t0, hits, df, moving = time.monotonic(), 0, 0.0, []
            trace = []                                          # 내려가는 동안의 (Z, dFx, dFy, dFz). 진짜 닿은 것과 헛느낌을 가르려고 남김 (12-28)
            side0, side, peak, in_edge = [], None, (0.0, 0.0, 0.0, 0.0), edge_z is not None     # 옆 힘 기준 / (크기, dFx, dFy, Z)
            while True:
                f = tool_fz()
                dt = time.monotonic() - t0
                if f is not None and dt < CONTACT_BLIND:
                    # 12-14: 가속하는 동안(약 0.25 s) 힘 추정이 멈춰 있을 때보다 2 N 쯤 밀려서 1.8 mm 에서 '닿음' 오판
                    #        (적재대 1·2번 기둥, 두 번 다). 가속이 끝나고 일정 속도일 때의 값을 기준으로 다시 잡음.
                    #        이 동안은 판정 안 함 (시작 높이가 윗면보다 15 mm 이상 위라서 여기서 닿을 일 없음)
                    if dt >= CONTACT_BLIND - 0.15:
                        moving.append(f)
                        if edge_z is not None:
                            side0.append(base_ft())
                    link.force(abs(f - f0), force_th)
                    time.sleep(0.02)
                    continue
                if moving:
                    f0, moving = sum(moving) / len(moving), []      # 움직이는 중 기준 (한 번만)
                    if on_base:                                 # 잡기 걸림 방향 계산의 기준 힘도 일정 속도일 때
                        on_base()
                    side0 = [v for v in side0 if v]
                    if side0:
                        side = [sum(v[i] for v in side0) / len(side0) for i in (0, 1)]
                th, dxy = force_th, 0.0
                if edge_z is not None:
                    z_now = get_current_posx(ref=DR_BASE)[0][2]
                    in_edge = z_now > edge_z
                    ft = base_ft() if side else None
                    if ft:
                        dx, dy = ft[0] - side[0], ft[1] - side[1]
                        dxy = (dx * dx + dy * dy) ** 0.5
                        if in_edge and dxy > peak[0]:
                            peak = (dxy, dx, dy, z_now)
                        if f is not None and (not trace or trace[-1][0] - z_now >= 1.0):
                            trace.append((z_now, dx, dy, f - f0))
                    if in_edge:
                        th = min(force_th, PLACE_EDGE_FZ)
                if f is not None:
                    df = abs(f - f0)
                    link.force(df, th)
                    hits = hits + 1 if df >= th or (in_edge and dxy >= PLACE_EDGE_FXY) else 0
                if hits >= CONTACT_HITS:
                    if on_contact:                              # 닿은 그 순간의 힘 (잡기 걸림 방향). 12-14: 멈추고 0.3 s 뒤에
                        on_contact()                            # 읽었더니 순응이라 힘이 풀려서 Fz 0.14 N 뿐 -> 멈추기 전에 읽음
                    move_stop(DR_SSTOP)
                    wait(0.3)                                   # 멈춘 뒤 안정화
                    z = get_current_posx(ref=DR_BASE)[0][2]
                    log.info(f"  {what} 닿음: 반력 {df:.2f} N ({CONTACT_HITS}번 연속), Z {z:.2f} "
                             f"(시작에서 {start_z - z:.2f} mm 내려감)"
                             + (f", 경계석 높이에서 닿음 (옆 힘 {dxy:.2f} N)" if in_edge else ""))
                    break
                if time.monotonic() - t0 > 0.5 and check_motion() == 0:
                    why = f"Z {min_z:.1f} 까지 내려가도 닿지 않음"
                    if on_end:                                  # 순응을 풀기 전 높이
                        on_end()
                    break
                if time.monotonic() - t0 >= timeout:
                    move_stop(DR_SSTOP)
                    why = f"{timeout:.0f}s 안에 닿지 않음"
                    break
                time.sleep(0.02)
        finally:
            wait(0.2)
            release_compliance_ctrl()
            set_ref_coord(DR_BASE)
        if edge_z is not None:                                  # 민감도(PLACE_EDGE_FXY) 조정용
            log.info(f"  {what}: 경계석 높이 구간 옆 힘 최대 {peak[0]:.2f} N (Fx {peak[1]:+.2f}, Fy {peak[2]:+.2f}, Z {peak[3]:.2f})")
            log.info(f"  {what}: 높이별 힘 변화 Z:Fx/Fy/Fz " + " ".join(f"{t[0]:.0f}:{t[1]:+.1f}/{t[2]:+.1f}/{t[3]:+.1f}" for t in trace))
        return z, why

    def descend_checked(x, y, start_z, min_z, rz, vel, stiff_z, force_th, timeout, what, edge_z=None, ori=None):
        """descend_contact + 시작하자마자(CONTACT_MIN_TRAVEL 안) 닿았다고 나오면 시작 높이로 돌아가서 한 번 더.
        반환: (닿은 Z 또는 None, 이유 또는 None, 두 번 다 바로 닿았는지)."""
        for attempt in (1, 2):
            if attempt == 2:
                log.warn(f"  {what}: 시작하자마자 닿았다고 나옴 (오판 의심) -> 시작 높이로 올라가서 다시")
                move(x, y, start_z, DOWN_VEL, DOWN_ACC, rz=rz, ori=ori)
            wait(0.3)
            z, why = descend_contact(x, y, start_z, min_z, rz, vel, stiff_z, force_th, timeout, what, edge_z=edge_z, ori=ori)
            if z is None or start_z - z >= CONTACT_MIN_TRAVEL:
                return z, why, False
        log.warn(f"  {what}: 두 번 다 시작하자마자 닿음 (Z {z:.2f})")
        return z, why, True

    def place_down(x, y, z_nom, edge=True, vel=PLACE_VEL):
        """
        블록을 든 채로 (x, y)에서 순응 상태로 천천히 내려가다 반력이 PLACE_CONTACT_FORCE 늘면 멈춘다 (1차 윗면 측정과 같은 방식).
        z_nom(티칭한 놓는 높이) + PLACE_CLEAR_DZ 에서 시작, z_nom - PLACE_MAX_SINK 까지.
        edge: 경계석 높이 구간에서 민감하게 판정 (PLACE_EDGE_*).
        반환: 멈춘 Z (닿은 높이, 안 닿았으면 하한 Z). 멈춘 자리에 그대로 있음 (아직 놓지 않음).
        이 Z 가 X·Y 밀기 높이의 기준 (push_z = 닿은 Z + LIFT_DZ - PUSH_DOWN_DZ).
        """
        start_z = z_nom + PLACE_CLEAR_DZ
        min_z = z_nom - PLACE_MAX_SINK
        move(x, y, start_z, DOWN_VEL, DOWN_ACC)
        log.info(f"놓기 누름 하강 -> Z {start_z:.2f} 에서 최대 {min_z:.2f} 까지 (기준 Z {z_nom:.2f})")
        landed, why, instant = descend_checked(x, y, start_z, min_z, RZ, vel, PLACE_STIFF_Z,
                                               PLACE_CONTACT_FORCE, PLACE_TIMEOUT, "바닥",
                                               edge_z=z_nom + PLACE_EDGE_DZ if edge else None)
        if landed is None and why == "툴 힘 값을 읽지 못함":
            log.warn("놓기: 툴 힘 값을 읽지 못함 -> 기존 방식(move_down)으로 놓음")
            move_down(x, y, z_nom)
            return get_current_posx(ref=DR_BASE)[0][2]
        if landed is None:
            log.warn(f"  놓기: {why} -> 여기서 놓음")
            landed = get_current_posx(ref=DR_BASE)[0][2]
        elif instant:
            log.warn(f"  놓기: 자갈이 시작 높이까지 높거나 힘 오판 -> 닿은 Z {landed:.2f} 로 진행 (밀기도 이 높이 기준)")
        log.info(f"  놓는 Z {landed:.2f} (기준 대비 {landed - z_nom:+.2f})")
        return landed

    prog = {"holding": False, "grip_up": 0.0, "tilt_offs": [], "bed": None, "droop": 0.0, "off_y": 0.0, "junk": None, "from": None,
            "wide": False, "aside": None, "unit": None,     # wide: U·W 를 들고 있음 / aside: 꺼내 두러 가는 중 / unit: 한 번에 놓는 칸들
            "picked": None}     # picked: 집었지만 적재대가 한 장 줄었는지 아직 확인 못 한 것 (칸 번호 0부터, 집기 전 값)
    # 이어서 하기용 진행 상황 (9. 작업에서 채움)

    slot_state = {"next": 0, "seen": [None] * N_SLOTS, "piles": [], "road": True}      # seen: 칸마다 이번 사진에서 잰 값 (eyes.rack)

    def defect_top(r):
        """맨 위가 불량이고 잡을 자리를 아는 칸 (버리기 대상)."""
        return bool(r and r["ok"] and r["count"] and r.get("pick") and r.get("defect") is True)

    def usable():
        """집을 수 있는 블록 수. 맨 위가 불량인 칸은 개수 - 1 (12-24 chan 사용자 "위에 불량 있으면 다 불량으로 판정하는 것 바꿔라":
        불량은 맨 위 한 장뿐 → 그 한 장만 빼고 셈. 버리기가 켜져 있으면 로봇이 버리고, 꺼져 있으면 작업자가 치움)."""
        if triple:
            return PI.usable(slot_state["piles"])
        return sum(r["count"] if r["usable"] else r["count"] - 1 if defect_top(r) else 0
                   for r in slot_state["seen"] if r)

    def rack_text():
        if triple:
            return PI.text(slot_state["piles"])
        return ", ".join(f"{k + 1}번 " + ("안 봄" if r is None else f"측정 실패({r['why']})" if not r["ok"] else
                                          f"{r['count']}개" + (" 불량" if r["defect"] else "")) for k, r in enumerate(slot_state["seen"]))

    def count_piles():
        """3장씩 쌓은 적재대: 사진 한 장으로 더미와 꺼내 둔 블록을 모두 찾음. 도로에 꺼내 둔 것이 있으면 (처음 한 번은 늘) 도로도 찍음."""
        link.stock(measuring=True)
        found = []
        if slot_state["road"]:
            go_travel(*get_current_posx(ref=DR_BASE)[0][:2])
            move(*ROAD_VIEW, ori=PLACE_ORI)
            wait(0.3)
            found = eyes.piles(list(get_current_posx(ref=DR_BASE)[0])[:6], road=True)
            slot_state["road"] = bool(found)
        go_travel(*get_current_posx(ref=DR_BASE)[0][:2])
        move(*RACK_VIEW, ori=PLACE_ORI)
        wait(0.3)
        ps = slot_state["piles"] = eyes.piles(list(get_current_posx(ref=DR_BASE)[0])[:6]) + found
        main_ = max((p for p in ps if p["layers"] > 1), key=lambda p: p["top_z"], default=None)
        # HMI 의 네 기둥: 더미의 세 줄과 나머지 (꺼내 둔 것)
        lines = list(main_["lines"]) if main_ and main_["known"] else [main_["total"] if main_ else 0, 0, 0]
        for i, n in enumerate([*lines, sum(p["total"] for p in ps) - sum(lines)]):
            link.stock(i, count=n, height=n * BLOCK_H, failed=False)
        link.stock(current=-1, measuring=False, nxt=None, piles=[{k: p[k] for k in ("x", "y", "angle", "layers", "lines", "total", "where")}
                                                                | {"blocks": [{k: b[k] for k in ("x", "y", "angle", "defect")} for b in p["blocks"]]} for p in ps])
        log.info(f"[재고] {rack_text()} -> 집을 수 있는 블록 {usable()}개")

    def count_stock():
        """적재대 위에서 사진을 찍어 4칸의 갯수·윗면 높이·블록 위치·불량을 한 번에 잼 (1차: 칸마다 눌러서 잼)."""
        if triple:
            return count_piles()
        link.stock(measuring=True)
        go_travel(*get_current_posx(ref=DR_BASE)[0][:2])
        move(*RACK_VIEW, ori=PLACE_ORI)
        wait(0.3)
        slot_state["seen"] = eyes.rack(list(get_current_posx(ref=DR_BASE)[0])[:6])
        for i, r in enumerate(slot_state["seen"]):
            link.stock(i, count=r["count"] if r["ok"] else None, height=r["count"] * BLOCK_H if r["ok"] else None, failed=not r["ok"])
        link.stock(current=-1, measuring=False)
        log.info(f"[재고] {rack_text()} -> 집을 수 있는 블록 {usable()}개")

    def base_ft():
        """BASE 기준 [Fx, Fy, Fz, Mx, My, Mz] (못 읽으면 None)."""
        f = get_tool_force(DR_BASE)
        return list(f) if isinstance(f, (list, tuple)) and len(f) >= 6 else None

    def pick_descend(i, x, y, top, grip_z, rz_pick):
        """벌린 그리퍼로 잡는 Z 까지 접촉 감지 하강. 걸리면 방향을 계산해 옮겨서 다시.
        반환: 실제로 내려간 (x, y). 끝까지 걸리면 HMI 에 물음 (retry: 처음 자리에서 다시 / skip: 이 칸 건너뜀 -> None)."""
        ox, oy = 0.0, 0.0                                       # 지금까지 옮긴 양
        attempt = 0
        while True:
            px, py = x + ox, y + oy
            start_z = top + (PICK_CLEAR_DZ if old_way else PICK_CLEAR_DZ_NEW)
            move(px, py, start_z, AIR_VEL, AIR_ACC, rz=rz_pick)
            wait(0.3)
            f0 = base_ft()
            hit = {}
            # 순응을 켜면 처지는 만큼 덜 내려가라고 함. 안 하면 약 3 mm 깊이 갔다가 올라와서 잡음 (2026-12-24 사용자)
            z, why = descend_contact(px, py, start_z, grip_z + (0.0 if old_way else prog["droop"]), rz_pick, PICK_VEL, PICK_STIFF_Z if old_way else STIFF_Z,
                                     PICK_CONTACT_FORCE, PICK_TIMEOUT, "잡기",
                                     on_contact=lambda: hit.update(ft=base_ft()),
                                     on_base=lambda: hit.update(base=base_ft()),
                                     on_end=lambda: hit.update(end=get_current_posx(ref=DR_BASE)[0][2]))
            f0 = hit.get("base") or f0                          # 내려가는 중(일정 속도) 기준이 있으면 그것
            low = hit.get("end")                                # 순응으로 멈춘 실제 높이
            if z is None and low is not None and low - grip_z > PICK_Z_TOL:
                z = low                                         # 얕게 잡을 때는 얹혀도 5 N 이 안 됨 -> 덜 내려갔으면 걸린 것
            if z is None:
                if why and "까지 내려가도" not in why:          # 시간 초과 등
                    log.warn(f"  잡기 하강: {why} -> 위치제어로 잡는 Z 까지")
                if old_way or low is None or abs(low - grip_z) > PICK_Z_TOL:
                    move(px, py, grip_z, DOWN_VEL, DOWN_ACC, rz=rz_pick)
                if ox or oy:
                    log.info(f"  잡기: ({ox:+.1f}, {oy:+.1f}) mm 옮겨서 성공")
                return px, py

            # 걸림: 잡는 Z 보다 위에서 닿음
            ft = hit.get("ft")
            msg = f"{spot_name(i)} 잡기: 잡는 Z {grip_z:.2f} 보다 {z - grip_z:.1f} mm 위(Z {z:.2f})에서 걸림"
            dx = dy = 0.0
            if f0 and ft:
                d = [b - a for a, b in zip(f0, ft)]
                log.warn(f"{msg}. 힘 변화 BASE Fx {d[0]:+.2f} Fy {d[1]:+.2f} Fz {d[2]:+.2f} N, "
                         f"Mx {d[3]:+.3f} My {d[4]:+.3f} Mz {d[5]:+.3f} Nm "
                         f"(시작 위치 ({px:.2f}, {py:.2f}), 이미 옮긴 양 ({ox:+.1f}, {oy:+.1f}))")
                if abs(d[2]) >= PICK_MIN_DFZ:
                    # 닿은 점 r (그리퍼 중심 기준) [mm]. 모멘트 단위가 Nm 이면 x1000
                    rx, ry = -d[4] / d[2], d[3] / d[2]
                    if max(abs(rx), abs(ry)) < 1.0:             # Nm 로 온 경우
                        rx, ry = rx * 1000.0, ry * 1000.0
                    n = (rx * rx + ry * ry) ** 0.5
                    log.warn(f"  닿은 점 추정: 그리퍼 중심에서 X {rx:+.1f}, Y {ry:+.1f} mm (거리 {n:.1f})")
                    if n > 1e-6:
                        dx = PICK_SHIFT_SIGN * PICK_RETRY_SHIFT * rx / n
                        dy = PICK_SHIFT_SIGN * PICK_RETRY_SHIFT * ry / n
            else:
                log.warn(f"{msg}. 힘 값을 못 읽음")
            move(px, py, start_z, DOWN_VEL, DOWN_ACC, rz=rz_pick)   # 들어 올림 (누른 채로 두지 않음)

            if not old_way:
                link.action(f"{spot_name(i)}: 걸림 -> 사진을 다시 찍음")
                return "look"
            attempt += 1
            if attempt <= PICK_RETRIES and (dx or dy):
                ox, oy = ox + dx, oy + dy
                log.warn(f"  -> ({dx:+.1f}, {dy:+.1f}) mm 옮겨서 다시 내려감 ({attempt}/{PICK_RETRIES})")
                link.action(f"{spot_name(i)}: 걸림 -> {PICK_RETRY_SHIFT:.0f} mm 옮겨서 다시 ({attempt}/{PICK_RETRIES})")
                continue
            go_travel(px, py, rz=rz_pick)
            choice = link.ask("GRIP_FAIL", f"{msg}. 옮겨서 {attempt - 1}번 다시 해도 걸림. 블록 위치를 손으로 맞춘 뒤 "
                                           "[재시도] / 이 칸 [건너뛰기] / [정지]", ["retry", "skip", "stop"])
            if choice == "skip":
                return None
            if choice != "retry":                               # HMI 없음(NullLink) 등
                raise StopJob("잡기 걸림")
            ox, oy, attempt = 0.0, 0.0, 0                       # 재시도: 처음 자리에서

    def spot_name(i):
        """로그·알림에 쓰는 집은 자리 이름. i: 칸 번호(0부터) 또는 이름."""
        return i if isinstance(i, str) else f"적재대 {i + 1}번 칸"

    def tallest():
        """많이 쌓인 순서의 칸 번호 (같으면 앞 칸부터)."""
        return sorted(range(N_SLOTS), key=lambda k: (-(slot_state["seen"][k]["count"] or 0), k))

    def pick_block(d, grip_up=0.0):
        """
        d: "H" | "V". grip_up: 평소보다 이만큼 위를 잡음.
        집을 때마다 사진을 새로 찍어 갯수와 불량을 확인하고, 집을 수 있는 칸 중 가장 많이 쌓인 칸에서 잡는다
        (옆 칸이 더 높지 않아 손끝이 걸리지 않음. old_way 는 1 -> 2 -> 3 -> 4 순서).
        잡는 Z = 카메라로 잰 윗면 - GRIP_DEPTH (V 는 V_DEPTH). 반환: 잡은 칸 번호(1부터) 또는 None(집을 것이 없음).
        """
        looks = 0
        while True:
            count_stock()
            bad = next((k for k in range(N_SLOTS) if defect_top(slot_state["seen"][k])), None)
            if bad is not None and discard_on:                  # 12-24 chan: 맨 위 불량 한 장을 철판에 버리고 다시 찍음
                discard_top(bad)
                continue
            if bad is not None and use_hmi:                     # 철판 좌표를 안 줬으면: 작업자가 맨 위 한 장만 치우고 [재시도]
                link.ask("STOCK_SHORT", f"적재대 {bad + 1}번 칸 맨 위 블록이 불량입니다 (아래 {slot_state['seen'][bad]['count'] - 1}개는 정상). "
                                        "맨 위 한 장만 치운 뒤 [재시도]", ["retry", "stop"])
                continue
            order = [(slot_state["next"] + k) % N_SLOTS for k in range(N_SLOTS)] if old_way else tallest()
            i = next((k for k in order if slot_state["seen"][k]["usable"]), None)
            if i is None:
                return None
            r = slot_state["seen"][i]
            x, y, top_z, angle = r["pick"]
            top, rz = top_z + K_TOP, pick_rz(angle, d)
            grip_z = top - grip_depth + grip_up
            log.info(f"--- 적재대 {i + 1}번 칸에서 잡기 ({'가로' if d == 'H' else '세로'}): {r['count']}층, ({x:.1f}, {y:.1f}), "
                     f"각 {angle:.1f}°, 윗면 Z {top:.2f} -> 잡는 Z {grip_z:.2f} ---")

            link.stock(current=i)
            if not old_way and eyes.width() < 10:               # 빈손(다문 상태)일 때만 가면서 미리 벌림
                eyes.open_start(OPEN[d])
            go_travel(x, y, rz=rz)                              # 기둥 위로 이동 + 회전
            release(OPEN[d])
            # 12-17 사용자 "덜 내려가다보니까 위치가 틀어진걸 모른다니까": 걸림 확인은 평소 깊이까지 하고, 괜찮으면 grip_up 만큼 올라와서 잡음
            #   V 는 깊이 내려가면 옆 칸 블록에 닿으므로 잡는 Z 까지만
            got = pick_descend(i, x, y, top, top - grip_depth if d == "H" and old_way else grip_z, rz)
            if got == "look":                                   # 걸림 -> 사진을 다시 찍어 새로 잰 위치로
                looks += 1
                if looks > PICK_RETRIES:
                    link.ask("GRIP_FAIL", f"적재대 {i + 1}번 칸: 사진을 다시 찍어 {looks}번 내려갔지만 모두 걸림. "
                                          "블록을 바로 놓은 뒤 [재시도] / [정지]", ["retry", "stop"])
                    if not use_hmi:
                        raise StopJob("잡기 걸림")
                    looks = 0
                slot_state["next"] = i                          # 같은 칸부터
                continue
            if got is None:                                     # 작업자가 건너뜀 -> 다시 찍고 다음 칸부터
                slot_state["next"] = (i + 1) % N_SLOTS
                continue
            x, y = got
            if d == "H" and grip_up > 0 and old_way:
                log.info(f"  잡기: 평소 깊이까지 걸림 없음 -> {grip_up:.0f} mm 올라와서 Z {grip_z:.2f} 에서 잡음")
                move(x, y, grip_z, DOWN_VEL, DOWN_ACC, rz=rz)
            if not old_way:                                     # 멈춘 그 높이에서 잡고, 실제 잡은 깊이로 놓는 높이를 계산
                got_up = grip_up + get_current_posx(ref=DR_BASE)[0][2] - grip_z
            else:
                got_up = grip_up
            w = grip()
            lo, hi = HELD[d]
            if not lo < w < hi:                                 # 못 잡음 (2차에서 폭을 읽을 수 있게 됨)
                release(OPEN[d])
                go_travel(x, y, rz=rz)
                link.ask("GRIP_FAIL", f"적재대 {i + 1}번 칸: 잡지 못함 (폭 {w:.1f} mm, 정상 {lo}~{hi}). "
                                      "블록을 바로 놓은 뒤 [재시도] / [정지]", ["retry", "stop"])
                if not use_hmi:
                    raise StopJob("잡기 실패")
                continue
            prog["grip_up"] = got_up
            prog["holding"] = True                              # 여기서부터 블록을 들고 있음 (이어서 하기용)
            prog["picked"] = (i, r)
            prog["from"] = (i, x, y, rz, get_current_posx(ref=DR_BASE)[0][2])      # 걸리면 돌려놓을 자리
            slot_state["next"] = (i + 1) % N_SLOTS
            if not old_way:
                move(x, y, grip_z + PICK_LIFT_DZ, PICK_LIFT_VEL, DOWN_ACC, rz=rz)
            move(x, y, TRAVEL_Z, AIR_VEL, AIR_ACC, rz=rz)
            confirm_pick(d)
            return i + 1

    notice_id = [0]

    def junk_spot(name):
        """불량을 버릴 자리 (X, Y, 판 높이). 못 찾아 작업자에게 물었으면 None (다시 찍고 처음부터)."""
        n = slot_state.setdefault("discarded", 0)
        if discard_fixed:                                       # -p discard_xy/discard_z: 고정 자리에 늘어놓음
            if n >= DISCARD_MAX:
                link.ask("STOCK_SHORT", f"불량 버리는 판이 찼습니다 ({n}개). 판을 비운 뒤 [재시도]", ["retry", "stop"])
                if not use_hmi:
                    raise StopJob("불량 판 가득 참")
                slot_state["discarded"] = n = 0
            dx, dy, dz = discard_xy[0], discard_xy[1] + n * DISCARD_STEP, discard_z
        else:
            spot, why = eyes.plate()
            if spot is None:                                    # 적재대 자세에서는 판이 일부만 보임 -> 판이 다 보이는 자세에서 한 번 더
                log.info(f"  불량 버릴 곳: {why} -> 판이 다 보이는 곳에서 다시 찍음")
                go_travel(*get_current_posx(ref=DR_BASE)[0][:2])
                move(*PL.BEDS["lower"]["view"], RACK_VIEW[2], ori=PLACE_ORI)
                wait(0.3)
                eyes.shoot(list(get_current_posx(ref=DR_BASE)[0])[:6])
                spot, why = eyes.plate()
            if spot is None:
                link.ask("STOCK_SHORT", f"{name} 맨 위 불량을 버릴 곳: {why}. "
                                        "보라 판을 비우거나(또는 맨 위 한 장을 손으로 치운) 뒤 [재시도]", ["retry", "stop"])
                if not use_hmi:
                    raise StopJob(f"불량 버릴 곳 없음 ({why})")
                return None
            dx, dy, dz = spot["x"], spot["y"], spot["z"]
        return dx, dy, dz

    def discard_top(i):
        """12-24 chan: 적재대 i 번 칸(0부터) 맨 위 불량 블록을 긴 변 양 끝으로 잡아 연보라 판의 빈 자리에 놓음.
        놓을 자리는 방금 찍은 적재대 사진에서 찾음 (eyes.plate). 잡기는 평소 가로 잡기와 같음 (pick_descend 접촉 감지 하강).
        판을 못 찾거나 빈 자리가 없거나 못 잡으면 HMI 에 물음."""
        r = slot_state["seen"][i]
        at = junk_spot(spot_name(i))
        if at is None:
            return
        dx, dy, dz = at
        x, y, top_z, angle = r["pick"]
        top, rz = top_z + K_TOP, pick_rz(angle, "H")
        grip_z = top - (grip_depth if old_way else H_DEPTH)     # 평소 가로 잡기와 같은 깊이
        log.warn(f"--- 불량 버리기: 적재대 {i + 1}번 칸 맨 위 ({x:.1f}, {y:.1f}), 각 {angle:.1f}° -> 보라 판 ({dx:.1f}, {dy:.1f}) ---")
        notice_id[0] += 1                                       # HMI 에 알림 팝업만 (멈추지 않음, 자동으로 버림)
        link.update(notice={"id": notice_id[0], "title": "불량 블록 버리기",
                            "msg": f"적재대 {i + 1}번 칸 맨 위 블록이 불량이라 보라 판에 버립니다 (아래 {r['count'] - 1}개는 사용)."})
        link.action(f"불량 블록 버리기: 적재대 {i + 1}번 칸 맨 위")
        link.stock(current=i)
        go_travel(x, y, rz=rz)
        release(OPEN["H"])
        got = pick_descend(i, x, y, top, grip_z, rz)
        if got in (None, "look"):                               # 걸림·작업자 건너뜀 → 다음 사진에서 다시
            go_travel(x, y, rz=rz)
            return
        x, y = got
        w = grip()
        lo, hi = HELD["H"]
        if not lo < w < hi:
            release(OPEN["H"])
            go_travel(x, y, rz=rz)
            link.ask("GRIP_FAIL", f"불량 블록(적재대 {i + 1}번 칸)을 잡지 못함 (폭 {w:.1f} mm). 손으로 치운 뒤 [재시도] / [정지]",
                     ["retry", "stop"])
            if not use_hmi:
                raise StopJob("불량 블록 잡기 실패")
            return
        prog["holding"], prog["junk"] = True, (dx, dy, dz, i)   # junk: 정지했다 이어서 해도 인도에 놓지 않고 마저 버림
        move(x, y, grip_z + PICK_LIFT_DZ, PICK_LIFT_VEL, DOWN_ACC, rz=rz)
        drop_junk()

    def drop_junk():
        """들고 있는 불량 블록을 보라 판에 놓음 (정지했다 이어서 할 때도 여기부터)."""
        dx, dy, dz, i = prog["junk"]
        go_travel(dx, dy, rz=pick_rz(0.0, "H"))                           # 판에서는 긴 변이 X (find_spot 도 긴 변 X 로 자리를 찾음)
        check_held("H")
        move(dx, dy, dz + K_TOP + DISCARD_TIP_DZ, DOWN_VEL, DOWN_ACC, rz=pick_rz(0.0, "H"))
        release(OPEN["H"])
        prog["holding"], prog["junk"] = False, None
        go_travel(dx, dy, rz=pick_rz(0.0, "H"))
        slot_state["discarded"] = slot_state.get("discarded", 0) + 1
        log.warn(f"  불량 버림: {spot_name(i)} -> 보라 판 ({dx:.1f}, {dy:.1f})")

    def confirm_pick(d):
        """05-1: 블록을 든 채 적재대를 다시 찍어, 집은 칸이 한 장만 줄었는지 확인. 확인될 때까지 재고를 빼지 않고 놓으러 가지 않음.
        든 블록은 화면 아래쪽에 있어 네 칸을 가리지 않음. 정지했다 이어서 할 때도 여기부터 다시."""
        check_held(d)
        i, before = prog["picked"]
        if pick_check:
            tries = 0
            while True:
                link.action(f"적재대 {i + 1}번 칸: 한 장만 집었는지 확인")
                count_stock()
                check_held(d)
                gone = layers_gone(before, slot_state["seen"][i])
                if gone is not None and abs(gone - 1) <= PICK_DROP_TOL:
                    log.info(f"  집기 확인: {i + 1}번 칸이 {gone:.2f}층 낮아짐")
                    break
                link.stock(i, count=None, failed=True)          # 확인 전에는 개수를 알 수 없음으로 둠
                why = "높이를 못 잼" if gone is None else f"{gone:.1f}층 낮아짐 (한 장이면 1층)"
                log.warn(f"  집기 확인 안 됨: {i + 1}번 칸 {why}")
                tries += 1
                if tries < 2:                                   # 한 번은 그냥 다시 찍어 봄
                    continue
                choice = link.ask("GRIP_FAIL", f"적재대 {i + 1}번 칸: 블록을 집었지만 {why}. 손에 든 블록이 한 장인지 보고, "
                                               "맞으면 [그대로 사용], 적재대를 고쳤으면 [재측정]", ["redo", "use", "stop"])
                if choice == "use":
                    log.warn("  작업자 확인: 한 장이 맞음")
                    break
                if choice != "redo":                            # HMI 없음(NullLink)
                    raise StopJob("집기 확인 안 됨")
        prog["off_y"] = 0.0
        if pick_check and not old_way:                          # 같은 사진에서 가운데를 잡았는지도 봄 (12-24 사용자)
            off = eyes.held_offset(d, (grip_depth - prog["grip_up"]) - K_TOP - BLOCK_H)
            ok = off is not None and abs(off) <= OFF_MAX
            seen = "못 잼" if off is None else f"블록 가운데가 손에서 Y {off:+.1f} mm"
            if d == "H":                                        # 사진 값이 실제 놓인 자리와 안 맞아 (12-24 위쪽 6번이 경계석에 걸침) 늘 같은 값만 씀
                off, ok = OFF_H, True
            elif ok:                                            # 세로는 옆 벽까지 1.4 mm 뿐이라 조금만
                off = min(max(off, -OFF_MAX_V), OFF_MAX_V)
            log.info(f"  쥔 위치: 사진으로 {seen} -> " + (f"놓을 때 {-off:+.1f} mm 옮김" if ok else "옮기지 않음"))
            prog["off_y"] = off if ok else 0.0
        prog["picked"] = None
        n = before["count"] - 1
        if not old_way:                                         # 다음 칸 표시용. 실제로는 다음 사진으로 다시 정함
            left = {k: n if k == i and not pick_check else q["count"] or 0 for k, q in enumerate(slot_state["seen"]) if q["usable"]}
            slot_state["next"] = max(left, key=left.get) if any(left.values()) else i
        link.stock(i, count=n, height=n * BLOCK_H, failed=False, current=-1, nxt=slot_state["next"])

    def check_held(d):
        """옮기는 중 떨어뜨리지 않았는지."""
        w, (lo, hi) = eyes.width(), HELD[d]
        if not lo < w < hi:
            prog["holding"], prog["junk"], prog["aside"], prog["wide"] = False, None, None, False
            stop_with("GRIP_FAIL", f"옮기는 중 블록을 떨어뜨림 (폭 {w:.1f} mm). 떨어진 블록을 치운 뒤 [정지] -> [시작]")

    # ===================================== 6-2. 3장씩 쌓은 적재대 (12-28 사용자) =====================================
    def grab_blocks(g, name, kind):
        """PI.grab 자리로 가서 잡아 이동 높이까지 듦. 잡았으면 True, 걸렸거나 못 잡았으면 빈손으로 올라와 False (사진부터 다시)."""
        x, y = g["x"], g["y"]
        top, rz = g["top_z"] + K_TOP, pick_rz(g["across"], "H")
        depth = PILE_DEPTH[kind]
        grip_z = top - depth
        log.info(f"--- {name} 잡기: ({x:.1f}, {y:.1f}), 벌어지는 방향 {g['across'] % 180:.1f}°, 윗면 Z {top:.2f} -> 잡는 Z {grip_z:.2f} ---")
        if eyes.width() < 10:                                   # 빈손(다문 상태)일 때만 가면서 미리 벌림
            eyes.open_start(OPEN[kind])
        go_travel(x, y, rz=rz)
        release(OPEN[kind])
        got = pick_descend(name, x, y, top, grip_z, rz)
        if got in (None, "look"):
            go_travel(x, y, rz=rz)
            return False
        x, y = got
        link.checkpoint()
        set_ref_coord(DR_BASE)
        task_compliance_ctrl(stx=[3000, 3000, GRIP_STIFF_Z, 200, 200, 200])
        try:
            wait(CONTACT_SETTLE)
            before = base_ft()
            w = grip()
            after, z = base_ft(), get_current_posx(ref=DR_BASE)[0][2]      # 닫으면서 밀려 올라간 높이까지 넣어 놓는 높이를 계산
        finally:
            release_compliance_ctrl()
            set_ref_coord(DR_BASE)
        if before and after:
            log.info(f"  {name}: 닫는 동안 위아래 힘 {after[2] - before[2]:+.1f} N, 손 높이는 잡는 Z 에서 {z - grip_z:+.1f} mm")
        lo, hi = HELD[kind]
        if not lo < w < hi:
            log.warn(f"  {name}: 잡지 못함 (폭 {w:.1f} mm, 정상 {lo}~{hi})")
            release(OPEN[kind])
            go_travel(x, y, rz=rz)
            return False
        prog["grip_up"] = grip_depth - depth + z - grip_z       # 멈춘 높이에서 잡으므로 실제 깊이로 놓는 높이를 계산
        prog["holding"], prog["picked"], prog["from"] = True, None, (name, x, y, rz, z)
        return True

    def raise_held(kind):
        """잡은 자리에서 천천히 조금 든 뒤 이동 높이까지. 빠졌으면 멈춤. 부르기 전에 무엇을 들고 있는지(aside, junk, wide)를 적어 둘 것."""
        name, x, y, rz, z = prog["from"]
        move(x, y, z + PICK_LIFT_DZ, PICK_LIFT_VEL, DOWN_ACC, rz=rz)
        check_held(kind)
        move(x, y, TRAVEL_Z, AIR_VEL, AIR_ACC, rz=rz)

    def aside_spot(kind, g):
        """꺼낸 묶음을 내려놓을 자리: 판의 빈 곳, 없으면 도로 (12-28 사용자). 둘 다 없어 작업자에게 물었으면 None. 방금 찍은 적재대 사진을 씀."""
        near = (g["x"], g["y"], g["across"] - 90.0)
        s, where = eyes.put_spot(kind, near), "판"
        if s is None:
            log.info("  판에는 손까지 들어갈 빈 곳이 없음 -> 도로를 봄")
            go_travel(*get_current_posx(ref=DR_BASE)[0][:2])
            move(*ROAD_VIEW, ori=PLACE_ORI)
            wait(0.3)
            eyes.piles(list(get_current_posx(ref=DR_BASE)[0])[:6], road=True)
            s, where = eyes.put_spot(kind, (ROAD_VIEW[0], 15.0, 0.0), road=True), "도로"
        if s is None:
            link.ask("STOCK_SHORT", "꺼낸 블록을 내려놓을 빈 곳이 판에도 도로에도 없습니다. 자리를 비운 뒤 [재시도]", ["retry", "stop"])
            if not use_hmi:
                raise StopJob("꺼낸 블록을 둘 곳 없음")
            return None
        return {"kind": kind, "x": s["x"], "y": s["y"], "rz": pick_rz(s["angle"] + 90.0, "H"), "floor": s["z"], "where": where}

    def drop_aside():
        """들고 있는 묶음을 꺼내 둘 자리에 내려놓음 (정지했다 이어서 할 때도 여기부터). 닿으면 바로 벌림 (12-28 사용자)."""
        a = prog["aside"]
        x, y, rz = a["x"], a["y"], a["rz"]
        z = a["floor"] + BLOCK_H + K_TOP - (grip_depth - prog["grip_up"])
        go_travel(x, y, rz=rz)
        while True:
            check_held(a["kind"])
            move(x, y, z + ASIDE_UP, rz=rz)
            wait(0.3)
            hit, why = descend_contact(x, y, z + ASIDE_UP, z - ASIDE_DOWN, rz, PLACE_VEL, STIFF_Z, PLACE_CONTACT_FORCE, PLACE_TIMEOUT, "꺼내 두기")
            if hit is not None and hit - z <= ASIDE_HIGH:
                break
            why = f"예상보다 {hit - z:.1f} mm 위에서 닿음" if hit is not None else why
            go_travel(x, y, rz=rz)
            link.ask("INSERT_FAIL", f"꺼낸 블록을 {a['where']} ({x:.0f}, {y:.0f}) 에 못 내려놓음: {why}. 그 자리를 비운 뒤 [재시도] / [정지]", ["retry", "stop"])
            if not use_hmi:
                raise StopJob("꺼낸 블록을 못 내려놓음")
        prog["holding"], prog["aside"], prog["grip_up"] = False, None, 0.0
        slot_state["road"] = slot_state["road"] or a["where"] == "도로"
        release(OPEN[a["kind"]])
        go_travel(x, y, rz=rz)
        log.info(f"  꺼내 둠: {a['where']} ({x:.1f}, {y:.1f}), 닿은 높이는 예상보다 {hit - z:+.1f} mm")

    def pick_pile(want, need=1, last_row=False):
        """깔 블록을 집어 듦. want: "H" 가로 칸 | "V" 세로 칸, need: 이어서 놓을 칸 수. 매번 사진을 새로 찍어 할 일을 정함 (piles.decide).
        반환: 집은 자리 이름 / None: 집을 것이 없음. 집은 장수가 need 보다 적으면 prog["unit"] 도 그만큼으로 줄임 (가로 한 장은 do_cell 이 놓으므로 None)."""
        fails = 0
        while True:
            count_stock()
            act = PI.decide(slot_state["piles"], need, last_row)
            if act is None:
                return None
            what, blocks, p = act
            g = PI.grab(blocks)
            name = ("도로의 블록" if p["where"] == "road" else "꺼내 둔 블록" if p["layers"] <= 1 else f"더미 {p['layers']}층") + (f" {len(blocks)}장" if len(blocks) > 1 else "")
            junk = aside = None
            if what == "discard":
                junk = junk_spot(name)
                if junk is None:
                    continue
                log.warn(f"  불량: {name} ({g['x']:.1f}, {g['y']:.1f}) -> 보라 판 ({junk[0]:.1f}, {junk[1]:.1f})")
                notice_id[0] += 1
                link.update(notice={"id": notice_id[0], "title": "불량 블록 버리기", "msg": f"{name} 에서 불량 한 장을 보라 판에 버립니다."})
                link.action("불량 블록 버리기")
            elif what == "aside":
                aside = aside_spot(g["kind"], g)
                if aside is None:
                    continue
                link.action(f"블록 {len(blocks)}장을 {aside['where']}의 빈 곳에 꺼내 두기")
            kind = {1: "W", 2: "C", 3: "T"}[len(blocks)] if what == "take" and want == "V" else g["kind"]
            if not grab_blocks(g, name, kind):
                fails += 1
                if fails > PICK_RETRIES:
                    link.ask("GRIP_FAIL", f"{name}: 사진을 다시 찍어 {fails}번 해 보았지만 못 집음. 블록을 바로 놓은 뒤 [재시도] / [정지]", ["retry", "stop"])
                    if not use_hmi:
                        raise StopJob("잡기 실패")
                    fails = 0
                continue
            fails = 0
            if junk:
                prog["junk"] = (*junk, name)                    # 멈췄다 이어서 해도 인도에 놓지 않고 마저 버림
            elif aside:
                prog["aside"] = aside
            else:
                prog["wide"] = kind in ("U", "W", "D")
                prog["unit"] = prog["unit"][:len(blocks)] if prog["unit"] and kind != "H" else None        # 들고 있는 장수와 늘 같게 (여기서 멈춰도 이어짐)
                prog["off_y"] = OFF_H if kind == "H" else 0.0
            raise_held(kind)
            if junk:
                drop_junk()
            elif aside:
                drop_aside()
            else:
                return name

    # ===================================== 7. 벽까지 밀기 (순응제어 + 접촉 감지 정지) =====================================
    def push_until_wall(axis, sign, label, max_dist=PUSH_MAX_DIST, contact_force=PUSH_CONTACT_FORCE,
                        stiffness=PUSH_STIFFNESS, free_mm=PUSH_FREE_MM, rebase_s=0.0, aim=False, hold_z=None):
        """순응제어(밀기 축만 부드럽게)로 axis 방향(sign)으로 천천히 이동, 반력이 contact_force 이상 변하면 정지.
        aim: 목표 자리까지 옮기는 것이라 끝까지 안 닿아도 정상 (쥔 채 붙이기).
        hold_z: 밀면서 지킬 TCP Z. 순응 제어를 켜면 처지는 만큼 높게 보냄 (쥔 채 붙이기).
        rebase_s > 0: 출발하고 이 시간 동안은 판정하지 않고 그때 힘을 기준으로 다시 잡음, 그 뒤에는 미는 반대 방향 힘만 닿음으로 봄."""
        link.checkpoint()
        start_pos, _ = get_current_posx(ref=DR_BASE)
        start = list(start_pos)
        target = list(start_pos)
        target[axis] += sign * max_dist
        if hold_z is not None:
            target[2] = hold_z + prog["droop"] * STIFF_Z / 3000.0       # 밀 때 Z 강성은 3000

        stx = [3000, 3000, 3000, 200, 200, 200]
        stx[axis] = stiffness

        set_ref_coord(DR_BASE)
        task_compliance_ctrl(stx=stx)
        wait(0.3)
        f0 = get_tool_force(DR_BASE)
        base_f = f0[axis] if f0 != -1 else 0.0

        log.info(f"{label} 밀기 시작 ({'XY'[axis]}={start[axis]:.2f}, 기준 F={base_f:.2f} N)")
        amovel(posx(*target), vel=PUSH_VEL, acc=PUSH_ACC, ref=DR_BASE, mod=DR_MV_MOD_ABS)

        hit = None
        t0 = time.monotonic()
        early = []
        loaded, t_pos = False, 0.0          # 블록이 한 번이라도 느껴졌나 / 마지막으로 위치를 읽은 시각
        try:
            while True:
                force = get_tool_force(DR_BASE)
                df = (force[axis] - base_f) if force != -1 else 0.0
                if rebase_s > 0:
                    if time.monotonic() - t0 < rebase_s:
                        if force != -1:
                            early = (early + [force[axis]])[-10:]
                        time.sleep(0.01)
                        continue
                    if early:
                        base_f, early = sum(early) / len(early), []
                        df = (force[axis] - base_f) if force != -1 else 0.0
                    if df * sign > 0:                           # 가는 방향으로 당기는 힘은 벽이 아님
                        df = 0.0
                link.force(abs(df), contact_force)
                if not loaded and abs(df) >= PUSH_LOAD_FORCE:
                    loaded = True                               # 여기서 블록을 만남 (끌기로 얼마나 따라왔는지 확인용)
                    at = get_current_posx(ref=DR_BASE)[0][axis]
                    log.info(f"  {label} 밀기: {'XY'[axis]}={at:.2f} 에서 처음 힘이 느껴짐 ({abs(at - start[axis]):.1f} mm 간 뒤)")

                if not loaded and time.monotonic() - t_pos >= 0.2:     # 0.2 s 마다 민 거리 확인 (서비스 호출 줄임)
                    t_pos = time.monotonic()
                    cur, _ = get_current_posx(ref=DR_BASE)
                    if abs(cur[axis] - start[axis]) >= free_mm:
                        move_stop()
                        log.warn(f"{label} 밀기: {free_mm:.0f} mm 가도록 블록이 안 느껴짐 (|dF| < {PUSH_LOAD_FORCE} N) "
                                 f"-> 이미 들어간 것으로 보고 멈춤 ({'XY'[axis]}={cur[axis]:.2f})")
                        link.action(f"{label} 밀기: 블록이 안 느껴져 멈춤 (이미 들어간 것으로 봄)")
                        break

                if abs(df) >= contact_force:
                    move_stop()
                    pos, _ = get_current_posx(ref=DR_BASE)
                    hit = pos[axis]
                    log.info(f"벽 접촉 감지: dF={df:.2f} N (기준 {contact_force} N), {'XY'[axis]}={hit:.2f}, "
                             f"민 거리 {abs(hit - start[axis]):.1f} mm")
                    break

                if check_motion() == 0 and aim:
                    log.info(f"{label}: 목표 자리까지 옮김 ({'XY'[axis]}={get_current_posx(ref=DR_BASE)[0][axis]:.2f}, 힘 {abs(df):.1f} N)")
                    break
                if check_motion() == 0:
                    log.warn(f"최대 거리 {max_dist}mm 이동, 벽 못 찾음")
                    break

                if time.monotonic() - t0 >= PUSH_TIMEOUT:
                    move_stop()
                    log.warn("밀기 시간 초과")
                    break

                time.sleep(0.01)
        finally:
            prog["felt"] = loaded                               # 민 동안 블록이 느껴졌는지 (off_curb)
            wait(0.3)
            release_compliance_ctrl()
            set_ref_coord(DR_BASE)

        return hit

    # ===================================== 8. 블록 1개 놓기 (1~3줄) =====================================
    def place_down_checked(place_x, place_y, z_nom, away_y, shift_x=PLACE_RETRY_SHIFT, vel=PLACE_VEL, side=None):
        """
        블록을 든 채 누름 하강. 닿은 Z 가 기준보다 PLACE_HIGH_DZ 넘게 높으면 옆 경계석(벽)에 걸친 것으로 보고
        놓지 않은 채 들어 올려 벽 반대쪽(+X shift_x, 그리고 away_y 방향 Y)으로 옮겨 다시 내림.
        away_y: -1 = 매번 -Y (1·2번 칸), +1 = 처음엔 +Y 5, 다음엔 그 절반 (3번 칸).
        side: 폭 여유가 한쪽 1 mm 남짓일 때. Y 는 이만큼만 +, - 로 옮겨 봄.
        반환: (닿은 Z, 실제로 놓은 X, Y). 블록은 아직 들고 있음 (벌리기 전).
        """
        x, y = place_x, place_y
        for attempt in range(PLACE_RETRIES + 1):
            landed = place_down(x, y, z_nom, edge=attempt < PLACE_RETRIES, vel=vel)     # 마지막은 그 자리에 놓으므로 확실히 닿을 때까지
            high = landed - z_nom
            if high <= PLACE_HIGH_DZ:
                if attempt:
                    log.info(f"  다시 놓기 {attempt}번째에 정상 높이 (기준 대비 {high:+.2f}), "
                             f"놓는 위치 X {x - place_x:+.1f}, Y {y - place_y:+.1f} mm 옮김")
                return landed, x, y
            if attempt == PLACE_RETRIES and side is not None:
                # 그 자리에 놓으면 앞 블록 위에 얹힘 -> 든 채로 올라가 물어봄 (1차에는 없던 경우)
                go_travel(x, y)
                link.ask("INSERT_FAIL", f"블록이 자리에 안 들어감 (기준 +{high:.1f} mm). 블록을 든 채 위에서 기다림. "
                                        "자리를 확인하고 [재시도] / [정지]", ["retry", "stop"])
                if not use_hmi:
                    raise StopJob("블록이 자리에 안 들어감")
                move(place_x, place_y, z_nom + APPROACH_DZ)
                return place_down_checked(place_x, place_y, z_nom, away_y, shift_x, vel, side)
            if attempt == PLACE_RETRIES:
                log.warn(f"  다시 놓기 {PLACE_RETRIES}번 해도 높게 닿음 (기준 대비 {high:+.2f}) -> 그 자리에 놓음")
                link.action(f"놓기: 경계석에 걸친 것 같음 (기준 +{high:.1f} mm), 그 자리에 놓음 (로그 확인)")
                return landed, x, y
            log.warn(f"  놓기: 기준보다 {high:.2f} mm 높게 닿음 (> {PLACE_HIGH_DZ}) -> 경계석에 걸친 것으로 보고 "
                     f"들어 올려 옮겨 다시 ({attempt + 1}/{PLACE_RETRIES})")
            link.action(f"놓기: 경계석에 걸침 의심 (+{high:.1f} mm) -> 옮겨서 다시 내림 ({attempt + 1}/{PLACE_RETRIES})")
            move(x, y, landed + APPROACH_DZ, DOWN_VEL, DOWN_ACC)        # 든 채로 수직 상승
            x += shift_x
            if side is not None:
                y = place_y + (side if attempt == 0 else -side)
            elif away_y < 0:
                y -= PLACE_RETRY_SHIFT
            elif away_y > 0:
                y = place_y + PLACE_RETRY_SHIFT / (attempt + 1)     # 5 -> 2.5 (5 에서도 걸리면 2번 블록에 닿은 것)
            move(x, y, z_nom + APPROACH_DZ, DOWN_VEL, DOWN_ACC)

    def push_held_y(x, y, landed, z_nom, usual_y, label):
        """벌리기 전에 블록을 쥔 채 +Y 로 밀어 벽(1번)이나 앞 블록에 붙임 (12-16).
        평소 자리(usual_y)보다 HELD_OVER 넘게 갔으면 타고 넘은 것으로 보고 되돌아와 다시 내림. 반환: (닿은 Z, 놓을 Y). 아직 들고 있음."""
        push_until_wall(axis=1, sign=+1, label=f"{label} +Y (쥔 채)", max_dist=usual_y + HELD_EXTRA - y,
                        contact_force=HELD_PUSH_Y_FORCE, stiffness=HELD_PUSH_Y_STIFFNESS)
        pos = get_current_posx(ref=DR_BASE)[0]
        y2 = pos[1]
        log.info(f"  {label}: 쥔 채 +Y 로 {y2 - y:+.1f} mm 밂 (Y {y:.2f} -> {y2:.2f}, 평소 자리 {usual_y:.2f})")
        if y2 <= usual_y + HELD_OVER:
            return landed, y2
        back = usual_y - 1.0
        log.warn(f"  {label}: 앞 블록·벽을 타고 넘은 것 같음 -> 쥔 채 Y {back:.2f} 로 되돌아가서 다시 내림")
        link.action(f"{label}: 쥔 채 밀기가 타고 넘어 되돌아옴 (로그 확인)")
        up = max(pos[2], z_nom + PLACE_CLEAR_DZ)
        move(x, y2, up, DOWN_VEL, DOWN_ACC)                     # 수직으로 든 뒤 옆으로
        move(x, back, up, DOWN_VEL, DOWN_ACC)
        landed = place_down(x, back, z_nom, edge=False)         # 바로 놓으므로 확실히 닿을 때까지
        if landed - z_nom > PLACE_HIGH_DZ:
            log.warn(f"  {label}: 되돌아와서도 높게 닿음 (기준 대비 {landed - z_nom:+.2f}) -> 그 자리에 놓음 (블록 확인 필요)")
        return landed, back

    def drop_in(job):
        """놓기: 앞 블록에서 조금 떨어진 곳에 내린 뒤, 쥔 채 제자리로 옮겨 붙이고 놓음. 걸리면 비키는 거리를 바꿔 다시.
        바로 위에서 내리면 1~2 mm 오차로도 밑면이 옆 블록 윗면에 걸린다. 반환: 놓은 (X, Y)."""
        d, side, tag, off = job["dir"], job["side"], job["tag"], prog["off_y"]
        x0, y0 = job["x"], job["y"] - off                       # 손의 자리. 블록 가운데는 손에서 off 만큼 +Y
        drop = job.get("drop", RELEASE_DZ)
        z = job["gravel"] + drop + BLOCK_H + K_TOP - (grip_depth - prog["grip_up"])      # 놓을 때 TCP Z
        seek = job["unit"] > 0 and not job["tight"]             # 앞에 블록이 있음 -> 밀어서 찾음. 첫 줄은 벽, 패턴 2 는 누른 뒤 밀어 붙임
        dxs = DROP_DX_LAST if job["last"] else DROP_DX
        over = NEAR_OVER if job["found"] else FAR_OVER
        if seek:
            dxs = NEAR_DX if job["found"] else FAR_DX
            if job["last"]:                                     # 앞 블록과 끝 벽 사이에서만
                room = job["far_x"] - x0 - W_HALF[d]
                dxs = [min(max(room * k, 0.8), FAR_DX[0]) for k in (0.5, 0.7, 0.3)]
            if job["found"] and job["direct"]:
                dxs = [0.0, *dxs]                               # 먼저 잰 자리로 바로
        tries = [(dx, side) for dx in dxs]
        tries = list(dict.fromkeys(tries))                      # 자리가 좁으면 같은 거리가 여러 번 나옴 (12-24: 같은 곳을 세 번 내려감)
        if seek:                                                # 1차처럼: 닿으면 들어 올려 옮겨 다시 내리고, 쥔 채 제자리로 밀어 붙임
            tries += [(dxs[1] if len(dxs) > 1 else dxs[0], side + s * SHIFT_DY[d]) for s in (-1, 1)]
        elif d != "H":                                          # 옆 벽에 걸린 경우
            tries += [(tries[0][0], V_RETRY_Y), (tries[0][0], -V_RETRY_Y)]
        go_travel(x0 + tries[0][0], y0 + side)
        while True:
            check_held(d)
            can_back = (job["unit"] > 0 or job["dir"] in "HUD") and not job["tight"] and job.get("backs", 0) < PUT_BACKS and prog["from"]
            link.phase("내려놓기")
            for k, (dx, dy) in enumerate(tries):
                x, y = x0 + dx, y0 + dy
                move(x, y, z + DROP_CLEAR_DZ)
                wait(0.3)
                end, touch = {}, {}
                # 순응을 켜면 처지는 만큼 덜 내려가라고 함. 안 하면 앞쪽 손끝이 앞 블록 윗면보다 낮아져 밂 (2026-12-24 실제)
                hit, why = descend_contact(x, y, z + DROP_CLEAR_DZ, z + prog["droop"], put_rz(), PLACE_VEL, STIFF_Z, PLACE_CONTACT_FORCE, PLACE_TIMEOUT,
                                           "놓기", on_contact=lambda: touch.update(ft=base_ft()), on_base=lambda: touch.update(base=base_ft()),
                                           on_end=lambda: end.update(z=get_current_posx(ref=DR_BASE)[0][2]),
                                           edge_z=z + DROP_Z_TOL)       # 옆 블록을 살짝 밟아도 (위 2 N, 옆 5 N) 멈춤. 3 N 만 봤더니 10번을 넘어뜨림
                if hit is None and "z" not in end:              # 힘 값을 못 읽음, 시간 초과
                    move(x, y, z + DROP_CLEAR_DZ, DOWN_VEL, DOWN_ACC)
                    stop_with("ROBOT_ERROR", f"놓으러 내려가다 멈춤: {why}")
                at = hit if hit is not None else end["z"]
                if hit is None or at - z <= DROP_Z_TOL:         # 안 닿고 끝까지 갔으면 걸린 것이 아님
                    if hit is None:
                        log.info(f"  {tag}: 내려간 높이는 놓는 높이 {at - z:+.1f} mm")
                    if at < z - 0.3:                            # 그래도 낮으면 붙이기 전에 수직으로 올림
                        move(x, y, z, DOWN_VEL, DOWN_ACC)
                    if abs(dy) > 0.01:
                        push_until_wall(axis=1, sign=1 if dy < 0 else -1, label=f"{tag} 붙이기 Y",
                                        max_dist=abs(dy) + (SIDE_OVER if job["dir"] == "H" and job["nth"] > 0 and job["pack"] * dy < 0 and not job["tight"] else 0.0),
                                        contact_force=SLIDE_FORCE, stiffness=SLIDE_STIFFNESS, aim=True, hold_z=max(at, z))
                        if job["dir"] == "H":                   # 옆 블록에 닿은 채 기울이지 않게 조금 물러남
                            q = get_current_posx(ref=DR_BASE)[0]
                            move(q[0], q[1] - job["pack"] * NEAR_BACK, max(q[2], z), DOWN_VEL, DOWN_ACC)
                    if dx > 0:
                        push_until_wall(axis=0, sign=-1, label=f"{tag} 붙이기 X", max_dist=dx + (over if seek else 0.0),
                                        contact_force=SLIDE_FORCE, stiffness=SLIDE_STIFFNESS, aim=True, hold_z=max(at, z))
                    px, py, pz = get_current_posx(ref=DR_BASE)[0][:3]
                    if seek and dx > 0:
                        if px < x0 - over + 0.5:            # 끝까지 갔는데 막는 것이 없음
                            log.warn(f"  {tag}: 앞 블록이 안 느껴짐 (X {px - x0:+.1f} mm 까지 밂) -> 계산한 자리에 놓음")
                            px = x0
                        else:
                            px += NEAR_BACK if job["found"] else FAR_BACK
                        move(px, py, max(pz, z), DOWN_VEL, DOWN_ACC)
                        px, py, pz = get_current_posx(ref=DR_BASE)[0][:3]
                    log.info(f"  {tag}: 계산한 자리에서 X {px - x0:+.2f}, Y {py - y0:+.2f} mm, 블록 밑면 자갈 위 {pz - z + drop:.1f} mm 에 놓음")
                    check_held(d)
                    if place_tilt and d == "H" and not job["last"]:     # 세로는 바로 위에서 놓음. 마지막 줄은 뒤쪽 손가락이 끝 벽에 닿으므로 기울이지 않음 (1차 4줄과 같음)
                        qx, qy = lay_down(job, px, py, 0.0 if seek else PLACE_TILT_GAP)
                        return qx, qy + off
                    release(AFTER[d])
                    prog["holding"], prog["grip_up"] = False, 0.0
                    return px, py + off
                ft, base = touch.get("ft"), touch.get("base")
                if ft and base and abs(ft[2] - base[2]) >= 1.0:         # 어느 쪽이 닿았는지 기록 (조정용, 움직임에는 안 씀)
                    dfz = ft[2] - base[2]
                    log.info(f"  {tag}: 닿을 때 힘 변화 Fx {ft[0] - base[0]:+.1f} Fy {ft[1] - base[1]:+.1f} Fz {dfz:+.1f} N, "
                             f"Mx {ft[3] - base[3]:+.3f} My {ft[4] - base[4]:+.3f} Nm")
                log.warn(f"  {tag}: 놓는 높이보다 {at - z:.1f} mm 위에서 걸림 (비킴 X {dx:+.1f}, Y {dy:+.1f}) -> 들어 올림 ({k + 1}/{len(tries)})")
                move(x, y, z + DROP_CLEAR_DZ, DOWN_VEL, DOWN_ACC)
                if can_back and k + 1 >= JAM_TRIES:
                    break
            go_travel(x0, y0)
            if can_back:
                job["backs"] = job.get("backs", 0) + 1
                log.warn(f"  {tag}: {k + 1}번 걸림 -> 블록을 적재대에 돌려놓고 자리를 만든 뒤 다시 ({job['backs']}/{PUT_BACKS})")
                if put_back(d):
                    return None
                go_travel(x0, y0)
            link.ask("INSERT_FAIL", f"{tag}: {len(tries)}번 모두 걸림. 블록을 든 채 위에서 기다림. 자리를 확인하고 [재시도] / [정지]", ["retry", "stop"])
            if not use_hmi:
                raise StopJob("블록이 자리에 안 들어감")

    def lay_down(job, x, y, gap):
        """붙인 자리 (x, y) 에서 앞을 들어 기울이고, 뒤쪽 모서리가 자갈에 닿을 때까지 내려 놓음. 반환: 눕고 난 뒤 블록 가운데 (X, Y)."""
        d, tag = job["dir"], job["tag"]
        deg, half = PLACE_TILT, W_HALF[d]
        b = (grip_depth - prog["grip_up"]) - K_TOP - BLOCK_H    # 쥔 손(TCP) 기준 블록 바닥 높이
        t = math.radians(deg)
        flat_x = x + gap
        gx = flat_x + half - (half * math.cos(t) + b * math.sin(t))         # 뒤쪽 아래 모서리가 눕고 난 뒤의 뒷면 자리에 오는 TCP X
        dz = half * math.sin(t) - b * math.cos(t)                           # TCP Z = 뒤쪽 모서리 Z + dz
        ori = tilt_ori((RX, RY, RZ), deg)
        z0 = job["gravel"] + RELEASE_DZ + dz                    # 모서리 높이는 그대로 두고 앞만 듦
        z1 = job["gravel"] - PLACE_TILT_MIN + prog["droop"] + dz            # 순응을 켜면 처지는 만큼 덜 내려가라고 함
        move(gx, y, z0, TILT_VEL, TILT_ACC, ori=ori)
        wait(0.3)
        end = {}
        hit, why = descend_contact(gx, y, z0, z1, RZ, PLACE_TILT_VEL, STIFF_Z, PLACE_CONTACT_FORCE, PLACE_TIMEOUT, "기울여 내리기",
                                   ori=ori, on_end=lambda: end.update(z=get_current_posx(ref=DR_BASE)[0][2]))
        if hit is None and "z" not in end:                      # 힘 값을 못 읽음, 시간 초과
            stop_with("ROBOT_ERROR", f"{tag}: 기울여 내려가다 멈춤: {why}")
        up = (hit if hit is not None else end["z"]) - dz - job["gravel"]
        text = (
            f"  {tag}: {deg:.0f}° 기울여 내림, 뒤쪽 모서리가 자갈 {up:+.1f} mm 에서 {'닿음' if hit is not None else '멈춤'} -> 놓음")
        if up > PLACE_TILT_HIGH:                # rclpy 는 같은 줄에서 등급이 바뀌면 오류를 내 작업이 멈춤 (12-30) → 줄을 나눔
            log.warn(text)
        else:
            log.info(text)
        check_held(d)
        release(AFTER[d])
        prog["holding"], prog["grip_up"] = False, 0.0
        move(gx, y, z0 + PLACE_TILT_UP, DOWN_VEL, DOWN_ACC, ori=ori)        # 기울인 채 수직으로 올라간 뒤 세움
        move(flat_x, y, z0 + PLACE_TILT_UP, TILT_VEL, TILT_ACC)
        return flat_x, y

    def press_in(job, x, y, resume=False, lift=None):
        """다문 손끝으로 가운데를 순응 제어로 누르고, 그 높이로 다 들어갔는지 확인. lift: 잡았던 깊이 (주면 솟은 블록은 다시 집어 들고 True)."""
        start = job["gravel"] + RELEASE_DZ + BLOCK_H + K_TOP + 8.0      # 블록이 놓은 높이에 걸려 있어도 그 위
        if resume:
            go_travel(x, y)
        link.phase("누르기")
        pos = get_current_posx(ref=DR_BASE)[0]
        move(pos[0], pos[1], max(pos[2], start + 6.0), DOWN_VEL, DOWN_ACC)      # 벌린 손을 블록 위로 뺀 뒤 다묾
        w = grip()
        if w > 5:
            stop_with("GRIP_FAIL", f"그리퍼가 다물어지지 않음 ({w:.1f} mm). 블록이 딸려 올라왔는지 확인하세요")
        while True:
            link.checkpoint()
            move(x, y, start)
            wait(0.3)
            try:
                z, why = descend_contact(x, y, start, ROW4_PRESS_MIN_Z, RZ, ROW4_PRESS_VEL, ROW4_PRESS_STIFF_Z,
                                         ROW4_PRESS_FORCE, ROW4_PRESS_TIMEOUT, f"{job['tag']} 누르기")
            finally:
                move(x, y, start, DOWN_VEL, DOWN_ACC)
            if z is None:
                stop_with("INSERT_FAIL", f"{job['tag']}: 누를 블록이 없음 ({why}). 놓은 자리를 확인하세요")
            top = z - K_TOP
            job["top_z"] = z
            want = job["gravel"] + TOP_DZ
            log.info(f"  {job['tag']}: 누른 뒤 가운데 윗면 {top:.1f} mm (정상 약 {want:.0f})")
            if top <= want + TOP_HIGH:
                return
            if lift is not None and lift_again(job, x, y, lift):
                return True
            link.ask("INSERT_FAIL", f"{job['tag']}: 블록이 덜 들어감 (윗면 {top:.0f} mm, 정상 {want:.0f}). 눌러 넣거나 바로잡은 뒤 "
                                    "[재시도](다시 누름) / [정지]", ["retry", "stop"])
            if not use_hmi:
                raise StopJob("블록이 덜 들어감")

    def place_one(job, away_y, usual_y):
        """놓기: 놓는 위치 위 -> 누름 하강(걸림이면 옮겨서 다시) -> (H 만 쥔 채 +Y 밀기) -> 벌리기.
        반환: (H 를 평소 깊이로 잡았을 때의 놓인 Z, 놓은 X, Y)."""
        d, up, place_x, place_y = job["dir"], prog["grip_up"], job["x"], job["y"]
        z_nom = job["place_z"] + up                             # 위쪽을 잡은 만큼 손이 높음
        go_travel(place_x, place_y)                             # 놓는 자세로 돌려서 놓는 위치 위로
        check_held(d)
        move(place_x, place_y, z_nom + PLACE_FAST_DZ)
        link.phase("내려놓기")
        if d == "V":                                            # 먼 쪽 벽이 가까우면 X 로는 안 옮김
            room = job["end_x"] - place_x - W_HALF["V"] > 2 * PLACE_RETRY_SHIFT + CL.FAR_CLEAR
            landed_z, x, y = place_down_checked(place_x, place_y, z_nom, 0, shift_x=PLACE_RETRY_SHIFT if room else 0.0, side=V_RETRY_Y)
        else:
            landed_z, x, y = place_down_checked(place_x, place_y, z_nom, away_y)
            if landed_z - z_nom <= PLACE_HIGH_DZ:               # 경계석에 걸친 채면 들지 않음 (타고 넘을 수 있음)
                move(x, y, landed_z + HELD_LIFT, DOWN_VEL, DOWN_ACC)
            landed_z, y = push_held_y(x, y, landed_z, z_nom, usual_y, f"{job['cell']}번")
        release(AFTER[d])
        prog["holding"], prog["grip_up"] = False, 0.0
        return landed_z - up, x, y

    def place_one_tilt(place_x, place_y, away_y, cell, usual_y, row_no, face_x, place_z):
        """1~3줄 (12-17). face_x: 앞에 있는 벽(1줄) 또는 앞줄 블록 뒷면의 X. 평소 자리에서 자갈 높이를 재고 +Y 로 붙인 뒤, 들어서 기울이고 벽 앞까지 가서 뒤쪽 모서리부터 대고 놓음.
        벽에 걸리거나 못 가면 평소 자리에 내려놓음. 반환: (평소 깊이로 잡았을 때의 놓인 Z, 놓은 블록 가운데 X, Y)."""
        up = prog["grip_up"]
        z_nom, label = place_z + up, f"{row_no}줄 {cell}번 (기울여 놓기)"
        go_travel(place_x, place_y)
        check_held("H")
        move(place_x, place_y, z_nom + PLACE_FAST_DZ)
        link.phase("내려놓기")
        landed, x, y = place_down_checked(place_x, place_y, z_nom, away_y, vel=TILT_FLAT_VEL)
        high = landed - z_nom > PLACE_HIGH_DZ
        if not high:
            prog["bed"] = (row_no, place_y, landed)
            move(x, y, landed + HELD_LIFT, DOWN_VEL, DOWN_ACC)
        landed, y = push_held_y(x, y, landed, z_nom, usual_y, label)
        out = None
        # 높게 걸렸어도 +Y 로 민 뒤에는 자리가 날 수 있으니 계속 기울임 (12-17 사용자 "그냥 기울이는걸 계속 하면 되지않을까?").
        # 자갈 높이는 같은 줄 앞 칸에서 잰 값을 씀 (인도가 바뀌면 Y 가 크게 달라 안 씀)
        bed = prog["bed"]
        if high and bed and bed[0] == row_no and abs(bed[1] - place_y) < TILT_BED_DY:
            log.warn(f"  {label}: 높게 닿음 (Z {landed:.2f}) -> +Y 로 밀었으니 앞 칸 자갈 높이 {bed[2]:.2f} 로 계속 기울여 놓아 봄")
            landed = bed[2]
            move(x, y, get_current_posx(ref=DR_BASE)[0][2] + HELD_LIFT, DOWN_VEL, DOWN_ACC)
            squeezed = True
        else:
            squeezed = False
        if high and not squeezed:
            log.warn(f"  {label}: 높게 닿았고 같은 줄에서 잰 자갈 높이가 없어서 기울여 놓기 안 함 -> 그 자리에 놓음")
        else:
            y -= TILT_BACK_Y
            log.info(f"  {label}: +Y 로 붙인 뒤 {TILT_BACK_Y:.1f} mm 뗌 (Y {y:.2f} 로)")
            b = grip_depth - K_TOP - BLOCK_H - up               # 쥔 손(TCP 228) 기준 블록 바닥 높이

            def corner(deg, side):
                """기울였을 때 블록 아래 모서리 (side +1 뒤쪽, -1 앞쪽) 의 TCP 기준 (X, Z)."""
                t = math.radians(deg)
                return (side * BLOCK_HALF_X * math.cos(t) + b * math.sin(t), -side * BLOCK_HALF_X * math.sin(t) + b * math.cos(t))

            ori = tilt_ori((RX, RY, RZ), TILT_DEG)
            rear_x, rear_z = corner(TILT_DEG, 1)
            z_touch = landed + b - rear_z                       # 뒤쪽 모서리가 자갈에 닿을 TCP Z
            z_go = z_touch + TILT_CLEAR_DZ
            z_tilt = z_go + TILT_UP_DZ
            pos = get_current_posx(ref=DR_BASE)[0]
            move(pos[0], y, pos[2], TILT_VEL, TILT_ACC)         # 올라가기 전에 먼저 옆 벽·블록에서 뗌
            wait(0.2)
            log.info(f"  {label}: 뗀 뒤 실제 Y {get_current_posx(ref=DR_BASE)[0][1]:.2f} (민 자리 {pos[1]:.2f})")
            move(pos[0], y, z_tilt, DOWN_VEL, DOWN_ACC)
            move(x, y, z_tilt, DOWN_VEL, DOWN_ACC)

            # 1) 기울여서 블록 앞면을 벽에 대 봄
            front_x = corner(TILT_DEG, -1)[0]
            z_s = landed + b - corner(TILT_DEG, 1)[1] + TILT_SENSE_DZ
            offs = prog["tilt_offs"]                            # 1줄에서 (닿은 X - 계산한 X)
            ref = TILT_X_OFF + (sum(offs) / len(offs) if row_no > 1 and offs else 0.0)
            x_hit = face_x - front_x + ref                      # 벽에 닿을 예상 TCP X
            x_s = x_hit + TILT_SENSE_START
            x_end = face_x - front_x + TILT_X_OFF - TILT_SENSE_OVER     # 여기보다 더는 안 감
            log.info(f"  {label}: {TILT_DEG:.0f}° 기울여 벽 대 보기 X {x_s:.2f} -> 최대 {x_end:.2f} (예상 벽 X {x_hit:.2f}, Z {z_s:.2f})")
            move(x, y, z_tilt, TILT_VEL, TILT_ACC, ori=ori)
            move(x_s, y, z_tilt, DOWN_VEL, DOWN_ACC, ori=ori)
            why, z = None, None
            if squeezed:                                        # 자리가 아직 없을 수 있으니 옆 블록 윗면보다 위에서부터 힘을 보며 내려감
                z0 = z_s + TILT_SQUEEZE_DZ
                move(x_s, y, z0, DOWN_VEL, DOWN_ACC, ori=ori)
                z, no, _ = descend_checked(x_s, y, z0, z_s, RZ, TILT_DOWN_VEL, TILT_DOWN_STIFF_Z, TILT_CONTACT,
                                           PLACE_TIMEOUT, f"{label} 들어갈 자리", ori=ori)
                if z is None and "까지 내려가도" not in no:
                    why = no
                elif z is not None and z > z_s + TILT_HIGH_DZ:
                    why = f"자리가 없음 (Z {z:.2f} 에서 닿음, 자갈이면 {z_s:.2f})"
                elif z is not None:
                    z_s = z + TILT_SENSE_DZ
            else:
                move(x_s, y, z_s + TILT_CLEAR_DZ, DOWN_VEL, DOWN_ACC, ori=ori)
            if why is None:
                move(x_s, y, z_s, TILT_VEL, TILT_ACC, ori=ori)
                hit = push_until_wall(axis=0, sign=-1, label=f"{label} 벽 느끼기", max_dist=x_s - x_end,
                                      contact_force=TILT_WALL_FORCE, stiffness=TILT_WALL_STIFF, rebase_s=TILT_REBASE_S)
                now = get_current_posx(ref=DR_BASE)[0][0]
                wall_x, felt = face_x + ref, False
                if hit is None:
                    log.warn(f"  {label}: X {now:.2f} 까지 가도 벽이 안 느껴짐 -> 좌표로 놓음")
                    wall_x += TILT_BLIND_X
                else:                                               # 벽이든 쌓인 돌이든 닿은 곳보다 더 가지 않음
                    wall_x, felt = now + front_x, True
                    if row_no == 1:
                        offs.append(now - x_hit)
                    log.info(f"  {label}: 벽을 X {now:.2f} 에서 느낌 (예상 {x_hit:.2f}) -> 벽 면 X {wall_x:.2f}")
                # 2) 느낀 자리를 기준으로 벽 바로 앞에 뒤쪽 모서리부터 내림
                flat_x = wall_x + TILT_GAP_X + BLOCK_HALF_X         # 눕고 난 뒤 블록 가운데 X
                goal = flat_x + BLOCK_HALF_X - rear_x
                flat_x -= TILT_X_OFF                                # 실제 자리 (위는 TILT_X_OFF 가 섞인 값): 뒤에서 밀러 내려갈 자리의 기준
                z = None
                if felt:
                    # 벽을 느낀 각도·높이 그대로 조금 물러나 바로 벌림 (12-17 사용자 "꺽고 왜 굳이 올려? 그대로 두면 될거같은데").
                    # 뒤쪽 모서리가 자갈 위 약 TILT_SENSE_DZ 에 떠 있으므로 바닥에 다시 대 보지도 않음
                    out = z_s
                    log.info(f"  {label}: 그 높이 그대로 {goal - now:.1f} mm 물러나 X {goal:.2f} 에서 벌림")
                    move(goal, y, out, TILT_VEL, TILT_ACC, ori=ori)
                else:
                    # 벽을 못 느꼈으면 벽·돌 위일 수 있으니 들어서 옮긴 뒤, 천천히 내려 어디에 닿는지 확인하고 놓음
                    log.info(f"  {label}: 들어서 X {goal:.2f} 로 옮겨 놓음, 뒤쪽 모서리가 닿을 예상 Z {z_touch:.2f}")
                    move(now, y, z_go, DOWN_VEL, DOWN_ACC, ori=ori)
                    move(goal, y, z_go, DOWN_VEL, DOWN_ACC, ori=ori)
                    wait(0.3)
                    z, no, _ = descend_checked(goal, y, z_go, z_touch - TILT_SINK, RZ, TILT_DOWN_VEL, TILT_DOWN_STIFF_Z, TILT_CONTACT,
                                            PLACE_TIMEOUT, f"{label} 뒤쪽 모서리", ori=ori)
                    if z is None and "까지 내려가도" not in no:
                        why = no
                    elif z is not None and z > z_touch + TILT_HIGH_DZ:
                        why = f"예상보다 {z - z_touch:.1f} mm 높은 Z {z:.2f} 에서 닿음 (벽에 걸린 것으로 봄)"
                    else:                                           # 자갈이 낮아도 앞 손끝이 벽 윗면 위에 있게 z_touch 아래로는 안 감
                        out = max(z if z is not None else z_touch, z_touch) + TILT_RELEASE_DZ
                        move(goal, y, out, DOWN_VEL, DOWN_ACC, ori=ori)
            if out is None:
                log.warn(f"  {label}: {why} -> 세워서 평소 자리 X {x:.2f} 에 내려놓음")
                link.action(f"{label}: 벽 앞에 못 놓아서 평소 자리에 놓음 (로그 확인)")
                pos = get_current_posx(ref=DR_BASE)[0]
                move(pos[0], pos[1], z_tilt, DOWN_VEL, DOWN_ACC, ori=ori)
                move(x, y, z_tilt, DOWN_VEL, DOWN_ACC, ori=ori)
                move(x, y, z_tilt, TILT_VEL, TILT_ACC)
                landed = place_down(x, y, z_nom, edge=False, vel=TILT_FLAT_VEL)
                move(x, y, landed + HELD_LIFT, DOWN_VEL, DOWN_ACC)
        release(AFTER["H"])
        prog["holding"], prog["grip_up"] = False, 0.0
        if out is not None:
            log.info(f"  {label}: X {goal:.2f}, Y {y:.2f}, Z {out:.2f} 에서 놓음 ("
                     f"누운 블록 가운데 예상 X {flat_x:.2f})")
            move(goal, y, z_tilt, DOWN_VEL, DOWN_ACC, ori=ori)  # 기울인 채 수직으로 올린 뒤 세움
            move(flat_x, y, z_tilt, TILT_VEL, TILT_ACC)
            x = flat_x
        return landed - up, x, y

    def descend_push_y(x, place_y, shift_dy, push_z):
        """
        +Y 밀기 시작점(놓은 Y - shift_dy)으로 접촉 감지 하강. 안 닿으면 그대로,
        닿으면 들어 올려 shift_dy 를 PUSH_Y_STEP 씩 줄여(블록 쪽으로) 다시. 부르기 전에 이동 높이에 있어야 함.
        반환: 밀기 높이까지 내려갔으면 True. 끝까지 닿으면 들어 올린 채 False.
        """
        start_z = push_z + PUSH_Y_CLEAR_DZ
        for attempt in range(PUSH_Y_RETRIES + 1):
            dy = shift_dy - attempt * PUSH_Y_STEP
            y = place_y - dy
            move(x, y, start_z, DOWN_VEL, DOWN_ACC)
            z, why, _ = descend_checked(x, y, start_z, push_z, RZ, PUSH_Y_DOWN_VEL, PUSH_Y_DOWN_STIFF_Z,
                                        PUSH_Y_DOWN_FORCE, PICK_TIMEOUT, "+Y 밀기 하강")
            if z is None and "까지 내려가도" not in why:        # 힘 값 못 읽음, 시간 초과
                log.warn(f"  +Y 밀기 하강: {why} -> 기존 방식(move_down)으로 내려감")
                move_down(x, y, push_z)
                return True
            if z is None:
                z = get_current_posx(ref=DR_BASE)[0][2]
            high = z - push_z
            if high <= PUSH_Y_Z_TOL:
                if abs(high) > Z_TOL:
                    move(x, y, push_z, DOWN_VEL, DOWN_ACC)
                if attempt:
                    log.info(f"  +Y 밀기: {attempt}번 닿아서 시작 거리 {shift_dy:.0f} -> {dy:.0f} mm 로 줄임 (Y {y:.2f})")
                return True
            log.warn(f"  +Y 밀기 하강: 밀기 높이보다 {high:.1f} mm 위(Z {z:.2f})에서 닿음 "
                     f"(시작 거리 {dy:.0f} mm, Y {y:.2f}, {attempt + 1}번째)")
            move(x, y, start_z, DOWN_VEL, DOWN_ACC)             # 들어 올린 뒤 옆으로
        log.warn(f"  +Y 밀기: {PUSH_Y_RETRIES}번 줄여도 닿음 -> +Y 밀기 건너뜀")
        link.action("+Y 밀기: 내려갈 자리가 없어 건너뜀 (로그 확인)")
        return False

    def push_one(place_x, place_y, shift_dy, landed_z, resume=False, contact_force=PUSH_CONTACT_FORCE,
                 stiffness=PUSH_STIFFNESS, free_mm=PUSH_FREE_MM, half=BLOCK_HALF_X, end_x=9999.0):
        """1~3줄 밀기: -X 벽까지, (shift_dy 를 주면) +Y 벽까지. 이어서 하기 때 이것만 다시 해도 됨 (벽에 닿으면 멈춤)."""
        if resume:                                              # 멈춘 자리에서 오므로 수직 상승 먼저
            go_travel(place_x, place_y)
        # 밀기 높이도 실제로 놓인 높이 기준 (자갈 때문에 블록이 PLACE_Z보다 높거나 낮게 놓일 수 있음)
        push_z = landed_z + LIFT_DZ - PUSH_DOWN_DZ
        lift_z = landed_z + LIFT_DZ
        start_x = place_x + SHIFT_DX - (BLOCK_HALF_X - half)    # 블록 뒷면에서 떨어진 거리는 1차와 같게
        if start_x + TIP_HALF_X + 2.0 > end_x:                  # 손끝이 먼 쪽 벽 위에서 출발하면 벽에 안 닿는 높이로
            push_z = max(push_z, FAR_WALL_PUSH_Z)

        link.phase("누르기")
        # 들고 -> 오므리고 -> +X 쪽으로 이동 -> 내림 -> -X로 벽(앞줄 블록)까지 밀기
        move(place_x, place_y, lift_z, AIR_VEL, AIR_ACC)
        grip()
        move(start_x, place_y, lift_z)
        move_down(start_x, place_y, push_z)
        hit_x = push_until_wall(axis=0, sign=-1, label="-X", contact_force=contact_force, stiffness=stiffness,
                                free_mm=free_mm)

        pos, _ = get_current_posx(ref=DR_BASE)
        move(pos[0] + BACKOFF, pos[1], pos[2], DOWN_VEL, DOWN_ACC)
        move(pos[0] + BACKOFF, pos[1], lift_z, DOWN_VEL, DOWN_ACC)

        hit_y = None
        if shift_dy is not None:
            # -Y 쪽으로 이동 -> 내림 (닿으면 1 mm 씩 블록 쪽으로 당겨 다시) -> +Y로 벽까지 밀기
            move(place_x, place_y - shift_dy, lift_z)
            if not descend_push_y(place_x, place_y, shift_dy, push_z):
                move(place_x, place_y, lift_z)
                return hit_x, None
            hit_y = push_until_wall(axis=1, sign=+1, label="+Y", contact_force=HELD_PUSH_Y_FORCE, stiffness=HELD_PUSH_Y_STIFFNESS)

            pos, _ = get_current_posx(ref=DR_BASE)
            move(pos[0], pos[1] - BACKOFF, pos[2], DOWN_VEL, DOWN_ACC)
            move(pos[0], pos[1] - BACKOFF, lift_z, DOWN_VEL, DOWN_ACC)

        return hit_x, hit_y

    # ===================================== 8-1. 4줄 블록 1개 놓기 (block_place_only.py 위치 + X 밀기) =====================================
    def place_one_row4(job, away_y, usual_y):
        """마지막 줄 놓기 (먼 쪽 벽에 걸침. 걸림이면 Y 로만 옮겨서 다시). 반환: (놓인 Z, 놓은 X, Y)."""
        d, up, place_x, place_y = job["dir"], prog["grip_up"], job["x"], job["y"]
        z_nom = job["place_z"] + LAST_DZ + up
        go_travel(place_x, place_y)
        check_held(d)
        move(place_x, place_y, z_nom + PLACE_FAST_DZ)
        link.phase("내려놓기")
        landed_z, x, y = place_down_checked(place_x, place_y, z_nom, away_y, shift_x=0.0,       # X 는 그대로 (12-16 사용자)
                                            side=V_RETRY_Y if d == "V" else None)
        if d == "H":
            landed_z, y = push_held_y(x, y, landed_z, z_nom, usual_y, f"마지막 줄 {job['cell']}번")
        release(AFTER[d])
        prog["holding"], prog["grip_up"] = False, 0.0
        move(x, y, landed_z + APPROACH_DZ, DOWN_VEL, DOWN_ACC)
        return landed_z - up, x, y

    def descend_over_curb(x, y, name="4줄 3번 +Y 밀기"):
        """4줄 3번 +Y 밀기 시작점: -Y 경계석 위로 내려감. 닿으면 1 mm 들어서 그 높이로. 반환: 밀 수 있으면 True."""
        start_z = ROW4_PUSH_Y_Z3 + PUSH_Y_CLEAR_DZ
        move(x, y, start_z, DOWN_VEL, DOWN_ACC)
        z, why, _ = descend_checked(x, y, start_z, ROW4_PUSH_Y_Z3, RZ, PUSH_Y_DOWN_VEL, PUSH_Y_DOWN_STIFF_Z,
                                    PUSH_Y_DOWN_FORCE, PICK_TIMEOUT, f"{name} 하강")
        if z is None and "까지 내려가도" not in why:            # 힘 값 못 읽음, 시간 초과: 경계석 높이를 모르므로 안 밈
            log.warn(f"  {name} 하강: {why} -> 밀기 건너뜀")
            move(x, y, start_z, DOWN_VEL, DOWN_ACC)
            return False
        if z is None:
            z = get_current_posx(ref=DR_BASE)[0][2]
            if z - ROW4_PUSH_Y_Z3 <= PUSH_Y_Z_TOL:
                move(x, y, ROW4_PUSH_Y_Z3, DOWN_VEL, DOWN_ACC)
                return True
        push_z = z + 1.0
        if push_z > ROW4_PUSH_Y_Z3_MAX:
            log.warn(f"  {name}: 경계석이 높음 (Z {z:.2f} 에서 닿음) -> 건너뜀")
            link.action(f"{name}: 경계석이 높아 건너뜀 (로그 확인)")
            move(x, y, start_z, DOWN_VEL, DOWN_ACC)
            return False
        log.info(f"  {name}: 경계석에 Z {z:.2f} 에서 닿음 -> 1 mm 들어 Z {push_z:.2f} 에서 밈")
        move(x, y, push_z, DOWN_VEL, DOWN_ACC)
        return True

    def push_y_row4(x, place_y, cell):
        """4줄 +Y 밀기 (x = 블록 가운데). 부르기 전에 이동 높이에 있어야 함. 반환: 멈춘 Y 또는 None."""
        up = ROW4_PULL_Z + APPROACH_DZ
        shift = ROW4_PUSH_Y_SHIFT[cell - 1]
        move(x, place_y - shift, up)
        ok = descend_over_curb(x, place_y - shift) if cell == 3 else descend_push_y(x, place_y, shift, ROW4_PUSH_Y_Z)
        hit_y = None
        if ok:
            hit_y = push_until_wall(axis=1, sign=+1, label=f"4줄 {cell}번 +Y", max_dist=ROW4_PUSH_Y_DIST,
                                    contact_force=ROW4_PUSH_Y_FORCE, stiffness=ROW4_PUSH_STIFFNESS)
            pos, _ = get_current_posx(ref=DR_BASE)
            move(pos[0], pos[1] - BACKOFF, pos[2], DOWN_VEL, DOWN_ACC)
        pos, _ = get_current_posx(ref=DR_BASE)
        move(pos[0], pos[1], up, DOWN_VEL, DOWN_ACC)
        return hit_y

    def pull_row4(job, place_x, place_y, name):
        """마지막 줄: 다문 손으로 끝 벽 위에서 -X 로 두 번 밂 (벽에 걸친 채 한 번, 떨어진 뒤 벽 바로 위에서 한 번). 반환: 멈춘 X."""
        d = job["dir"]
        pull_x = place_x + ROW4_PULL_DX - (BLOCK_HALF_X - W_HALF[d])
        pull_y = place_y + (ROW4_PULL_DY if d == "H" and not prog["unit"] else 0.0)      # 3장이 붙어 있으면 가운데를 (비키면 옆 블록도 같이 밂)
        far_x = job.get("end_x", job["x"] + W_HALF[d])          # 끝 벽 (자리 계산이 벽을 안 주면 블록 뒷면 자리)
        move(pull_x, pull_y, ROW4_PULL_Z + APPROACH_DZ)
        move(pull_x, pull_y, ROW4_PULL_Z, DOWN_VEL, DOWN_ACC)
        hit_x = push_until_wall(axis=0, sign=-1, label=f"{name} -X", max_dist=ROW4_PUSH_MAX_DIST,
                                contact_force=ROW4_PUSH_FORCE, stiffness=ROW4_PUSH_X_STIFFNESS)

        pos, _ = get_current_posx(ref=DR_BASE)
        move(pos[0] + BACKOFF, pos[1], pos[2], DOWN_VEL, DOWN_ACC)
        move(pos[0] + BACKOFF, pos[1], ROW4_PULL_Z + APPROACH_DZ, DOWN_VEL, DOWN_ACC)
        # 블록이 벽에서 자갈로 떨어지면 윗면이 손끝보다 낮아져 더 안 밀림 (앞 블록과 6~13 mm 틈).
        #   -> 경계석 바로 위 높이로 내려가 한 번 더 밂 (2차 추가. 1차 4줄 3번 +Y 밀기와 같은 내려가기)
        x2 = min(pull_x, far_x + TIP_HALF_X + 12.0)
        move(x2, pull_y, ROW4_PULL_Z + APPROACH_DZ)
        if descend_over_curb(x2, pull_y, f"{name} 다시 -X 밀기"):
            hit_x = push_until_wall(axis=0, sign=-1, label=f"{name} 다시 -X", max_dist=ROW4_PUSH_MAX_DIST,
                                    contact_force=ROW4_PUSH_FORCE, stiffness=ROW4_PUSH_X_STIFFNESS)
            pos, _ = get_current_posx(ref=DR_BASE)
            move(pos[0] + BACKOFF, pos[1], pos[2], DOWN_VEL, DOWN_ACC)
            move(pos[0] + BACKOFF, pos[1], ROW4_PULL_Z + APPROACH_DZ, DOWN_VEL, DOWN_ACC)
        return hit_x

    def close_above(job, x, y, resume):
        """놓은 블록 위로 손을 빼서 다묾."""
        if resume:
            go_travel(x, y)
        pos = get_current_posx(ref=DR_BASE)[0]
        up = job["gravel"] + RELEASE_DZ + BLOCK_H + K_TOP + 14.0        # 블록이 놓은 높이에 걸려 있어도 그 위
        move(pos[0], pos[1], max(pos[2], up), DOWN_VEL, DOWN_ACC)
        w = grip()
        if w > 5:
            stop_with("GRIP_FAIL", f"그리퍼가 다물어지지 않음 ({w:.1f} mm). 블록이 딸려 올라왔는지 확인하세요")

    def push_down(x, y, z, what, tol=PACK_LOW_TOL):
        """밀기 전에 다문 손끝을 블록 옆 z 까지 내림. 정말 내려갔을 때만 True.
        move_down 은 실제 로봇에서 하강이 끝나기 전에 높이를 읽어 허공을 '접촉'으로 봤고, 손끝이 블록 윗면 위로 지나감 (2026-12-24)."""
        move(x, y, z + COMPLY_DZ, DOWN_VEL, DOWN_ACC)
        wait(0.3)
        hit, why = descend_contact(x, y, z + COMPLY_DZ, z + prog["droop"], RZ, PLACE_VEL, STIFF_Z, PLACE_CONTACT_FORCE, PLACE_TIMEOUT, what)
        if hit is None and "까지 내려가도" not in why:
            move(x, y, z + PACK_UP, DOWN_VEL, DOWN_ACC)
            stop_with("ROBOT_ERROR", f"{what} 하강이 멈춤: {why}")
        at = get_current_posx(ref=DR_BASE)[0][2]
        log.info(f"  {what} 하강: 목표보다 {at - z:+.1f} mm")
        if at - z > tol:
            move(x, y, z + PACK_UP, DOWN_VEL, DOWN_ACC)
            return False
        return True

    def put_back(d):
        """쥔 블록을 집었던 적재대 자리에 돌려놓음 (12-24 사용자: 걸리면 내려놓고 밀어서 자리를 만든 뒤 다시). 못 하면 든 채 False."""
        if not prog["from"]:
            return False
        i, x, y, rz, z = prog["from"]
        check_held(d)
        link.action(f"블록을 {spot_name(i)}에 돌려놓기")
        go_travel(x, y, rz=rz)
        move(x, y, z + PICK_CLEAR_DZ, rz=rz)
        wait(0.3)
        hit, why = descend_contact(x, y, z + PICK_CLEAR_DZ, z + prog["droop"], rz, PLACE_VEL, STIFF_Z, PLACE_CONTACT_FORCE, PLACE_TIMEOUT, "돌려놓기")
        at = get_current_posx(ref=DR_BASE)[0][2]
        if (hit is None and "까지 내려가도" not in why) or at - z > 5.0:      # 그 칸에 다른 것이 있음
            log.warn(f"  돌려놓지 못함: 집은 높이보다 {at - z:+.1f} mm 에서 멈춤")
            go_travel(x, y, rz=rz)
            return False
        release(OPEN[d])
        prog["holding"], prog["grip_up"], prog["picked"], prog["from"], prog["wide"] = False, 0.0, None, None, False
        go_travel(x, y, rz=rz)
        log.info(f"  {spot_name(i)}에 돌려놓음 (집은 높이 {at - z:+.1f} mm)")
        return True

    def pack(job, x, y, force=ROW_PUSH_FORCE):
        """패턴 2 의 1~3줄: 누른 뒤 뒤에서 -X 로 밀어 앞 블록(벽)에 붙임. 줄마다 1 mm 씩 남으면 마지막 줄이 안 들어감. 손은 다문 채."""
        z = job["gravel"] + PACK_DZ
        bx = x + W_HALF[job["dir"]] + TIP_HALF_X + PACK_CLEAR
        up = z + PACK_UP
        pos = get_current_posx(ref=DR_BASE)[0]
        move(pos[0], pos[1], max(pos[2], up), DOWN_VEL, DOWN_ACC)
        for extra in (0.0, 3.0, 6.0):                           # 블록 끝에 걸리면 더 뒤에서
            move(bx + extra, y, up)
            if push_down(bx + extra, y, z, "뒤에서 밀기"):
                break
        else:
            stop_with("INSERT_FAIL", f"{job['tag']}: 뒤에서 밀 높이까지 손끝이 내려가지 못함. 블록 뒤를 확인하세요")
        hit = push_until_wall(axis=0, sign=-1, label=f"{job['tag']} 붙여 밀기 -X",
                              max_dist=PACK_DIST + force - ROW_PUSH_FORCE, contact_force=force, stiffness=SLIDE_STIFFNESS, hold_z=z)
        pos = get_current_posx(ref=DR_BASE)[0]
        move(pos[0] + BACKOFF, pos[1], pos[2], DOWN_VEL, DOWN_ACC)
        move(pos[0] + BACKOFF, pos[1], up, DOWN_VEL, DOWN_ACC)
        if hit is None:
            stop_with("INSERT_FAIL", f"{job['tag']}: 뒤에서 밀었는데 블록이 앞에 붙지 않음. 블록 자리를 확인하세요")
        return hit

    def push_one_row4(job, place_x, place_y, usual_y, landed_z, side_y=True, resume=False):
        """마지막 줄 밀기: 뒤쪽에서 -X 로 당기듯 밀기 -> (H 만) 옆에서 +Y 밀기 -> 윗면 누르기.
        usual_y: 다 밀렸을 때 블록 가운데 Y. side_y False 면 옆에서 +Y 밀기 안 함. 반환: (-X 에서 멈춘 X, +Y 에서 멈춘 Y)."""
        d, cell, name = job["dir"], job["cell"], f"마지막 줄 {job['cell']}번"
        link.phase("누르기")
        if resume:                                              # 멈춘 자리에서 오므로 수직 상승 먼저
            go_travel(place_x, place_y)
        grip()
        hit_x = pull_row4(job, place_x, place_y, name)
        hit_y = push_y_row4(job["fx"], place_y, cell) if side_y else None
        y, risky = place_y, landed_z - job["place_z"] - LAST_DZ > PLACE_HIGH_DZ
        if hit_y is not None:
            y = hit_y + PRESS_FROM_HIT_Y
            if y > usual_y + PRESS_HIT_Y_TOL:
                log.warn(f"  {name}: +Y 밀기가 평소보다 멀리(Y {hit_y:.2f}) 감 -> 평소 자리 Y {usual_y:.2f} 를 누름 (블록 확인 필요)")
                y, risky = usual_y, True
        xs = [job["fx"] + ROW4_PRESS_BACK, job["fx"]] if d == "H" else [job["fx"]]
        press_block(xs, y, name, landed_z, risky)
        return hit_x, hit_y

    def press_block(xs, y, label, landed_z, risky=False):
        """다문 손끝으로 블록 윗면을 아래로 누름 (뒤쪽 -> 가운데). 부르기 전에 블록 위로 들려 있어야 함.
        시작 높이는 놓은 Z 기준. risky(타고 넘었을 수 있음)면 예전처럼 높은 데서 시작. 끝나면 시작 높이에 있음 (다음 이동이 수직 상승부터 함)."""
        start_z = ROW4_PRESS_START_Z if risky else min(ROW4_PRESS_START_Z, landed_z + PRESS_START_DZ)
        pos, _ = get_current_posx(ref=DR_BASE)
        up = max(pos[2], start_z)
        if pos[2] < start_z - 1.0:
            move(pos[0], pos[1], start_z, DOWN_VEL, DOWN_ACC)
        for x, where in zip(xs, ("뒤쪽", "가운데")[-len(xs):]):     # 자리가 하나면 가운데 (1~3줄, 12-18)
            link.checkpoint()
            move(x, y, up)
            if up - start_z > 1.0:
                move(x, y, start_z, DOWN_VEL, DOWN_ACC)
            up = start_z                                        # 두 번째 자리는 낮은 높이로 바로 옆으로
            wait(0.3)
            try:
                z, why = descend_contact(x, y, start_z, ROW4_PRESS_MIN_Z, RZ, ROW4_PRESS_VEL, ROW4_PRESS_STIFF_Z,
                                         ROW4_PRESS_FORCE, ROW4_PRESS_TIMEOUT, f"{label} {where} 누르기")
                if z is None:
                    log.warn(f"  {label} {where} 누르기: {why}")
            finally:
                move(x, y, start_z, DOWN_VEL, DOWN_ACC)

    # ===================================== 9. 작업 =====================================
    # 놓을 순서: 인도마다 (양쪽이면 위쪽 먼저) 패턴 코드 순서. 가로 묶음은 +Y 쪽부터 3장
    def build_jobs(area):
        codes = link.codes() if use_hmi else None
        if codes:                       # 준비 중에 HMI 계획이 먼저 올 수 있음 -> area 인자가 아니라 계획에 있는 인도로
            area = "both" if len(codes) > 1 else next(iter(codes))
        else:
            codes = {a: PL.CODES[pattern0] for a in (["upper", "lower"] if area == "both" else [area])}
        out = []
        for a in (["upper", "lower"] if area == "both" else [area]):
            out += cells_of(a, codes[a], CL.bed(a))
        return out, codes

    def cells_of(area, code, bed):
        got = CL.cells(code, bed, old_way)
        for k, c in enumerate(got):
            c["tag"] = f"{AREA_KO[area]} {k + 1}번 ({'가로' if c['dir'] == 'H' else '세로'})"
        return got

    jobs, codes0 = build_jobs(area0)
    cur_area = [area0, codes0]
    beds = {}                           # 이번에 카메라로 잰 인도 (area -> cells.bed)

    def look_bed(area):
        """그 인도에 처음 놓기 전: 사진을 찍어 벽·자갈 높이를 재고 놓을 자리를 다시 계산. 이미 놓여 있는 블록은 건너뜀."""
        if area in beds:
            return
        link.action(f"{AREA_KO[area]}: 카메라로 놓을 자리 재기")
        go_travel(*get_current_posx(ref=DR_BASE)[0][:2])
        move(*PL.BEDS[area]["view"], RACK_VIEW[2], ori=PLACE_ORI)
        wait(0.3)
        code = cur_area[1][area]
        bed, done = eyes.bed(area, code, list(get_current_posx(ref=DR_BASE)[0])[:6])
        first_n = next(k for k, j in enumerate(jobs) if j["area"] == area)
        if prog.get("from_file"):                               # 12-29 chan (P-4): 다시 켠 뒤 불러온 기록과 사진 비교
            m = sum(1 for j in jobs if j["area"] == area)
            order = [first_n + i for i in CL.put_order(jobs[first_n:first_n + m])]
            undo, msg = compare_photo(prog["from_file"], done, order)
            text = (f"{AREA_KO[area]} 진행 기록과 사진 비교: {msg}")
            if undo or "더 많음" in msg:                # rclpy 는 같은 줄에서 등급이 바뀌면 오류를 내 작업이 멈춤 (12-30) → 줄을 나눔
                log.warn(text)
            else:
                log.info(text)
            link.action(f"{AREA_KO[area]} 기록과 사진 비교: {msg}")
            for k in undo:
                prog["done"][k] = False
                link.cell(k, CELL_WAIT, "")
            if undo:
                keep()
        for k, c in enumerate(cells_of(area, code, bed)):
            jobs[first_n + k].update(c)
            if CL.put_order(jobs[first_n:first_n + 12]).index(k) < done and not prog["done"][first_n + k]:
                prog["done"][first_n + k] = True
                link.cell(first_n + k, CELL_DONE, "")
        beds[area] = bed
        log.info(f"{AREA_KO[area]}: 벽 X {bed['x'][0]:.1f} ~ {bed['x'][1]:.1f}, 가운데 선 {bed['mid'][1] - PL.BEDS[area]['mid'][1]:+.1f} mm, "
                 f"자갈 Z {bed['gravel']:.1f} -> 놓는 Z {bed['place_z']:.2f}" + (f", 이미 놓인 {done}개는 건너뜀" if done else ""))

    def fix_tilted(k, push):
        """기운 블록을 다문 손끝으로 눌러 눕힘. push: 먼저 뒤에서 앞으로 밀어 붙임 (뒤가 비어 있을 때만: 마지막 줄이 아니고 뒷줄을 아직 안 놓음)."""
        job = jobs[k]
        x, y = job.get("at") or (job["x"], job["y"])
        free = not job["last"] and not any(prog["done"][i] and j["area"] == job["area"] and j["unit"] > job["unit"] for i, j in enumerate(jobs))
        push = push and free
        log.warn(f"  {job['tag']}: 기울어 있음 -> {'뒤에서 밀고 ' if push else ''}누름")
        link.action(f"{job['tag']}: 기운 블록 바로잡기")
        if push:
            close_above(job, x, y, True)
            pack(job, x, y)
        press_in(job, x, y, resume=True)

    def off_curb(k, side, snug=False, more=0.0):
        """경계석에 걸친 블록: 다문 손끝을 바깥에서 경계석 위까지 내린 뒤 안쪽으로 밀어 떨어뜨리고 누름 (12-24 사용자).
        손끝이 벽 안쪽 CURB_IN + more 까지만 감. 벽에서 떨어진 만큼은 다음 사진에서 빈틈을 보고 다시 붙임 (align).
        snug: 걸친 것이 아니라 옆 블록에 붙이기 (아래쪽 인도 4번. 경계석 위로 나온 윗부분을 옆 블록에 닿을 때까지 밂)."""
        job = jobs[k]
        x, y = job.get("at") or (job["x"], job["y"])
        axis, s = "XY".index(side[1]), 1 if side[0] == "+" else -1
        tip, wall = (TIP_HALF_X, TIP_HALF_Y)[axis], CL.wall_at(job, side)
        p = [x, y]
        p[axis] = wall + s * (tip + CURB_OUT)
        top = job["gravel"] + PACK_DZ + PACK_UP
        # 경계석에 닿을 때까지 내리지 않음 (12-24 실제: 손끝이 레고 돌기에 걸려 5번이 1 mm 만에 멈춤). 누를 때 잰 블록 윗면에서 정함
        z = (job.get("top_z") or job["gravel"] + TOP_DZ + K_TOP) - CURB_BELOW_TOP
        z = max(z, job["gravel"] + CURB_TIP_MIN + K_TOP)
        if snug:
            link.action(f"{job['tag']}: 옆 블록에 붙이기")
        else:
            log.warn(f"  {job['tag']}: {side} 쪽 경계석에 걸침 -> 바깥에서 안으로 밂")
            link.action(f"{job['tag']}: 경계석에 걸친 블록 밀어 넣기")
        close_above(job, x, y, True)
        go_travel(*p)
        want = y + s * ((WOOD_W / 2 if job["dir"] == "H" else 37.5) + tip) if axis == 1 else None      # 이보다 CURB_SHORT 넘게 못 가면 블록에 닿기 전에 걸린 것
        for n in range(3):
            if not push_down(*p, z, "경계석 위에서 밀기"):
                log.warn(f"  {job['tag']}: 경계석보다 높은 곳에 닿아 밀지 않음")
                return
            move(*p, z + prog["droop"] * STIFF_Z / 3000.0, DOWN_VEL, DOWN_ACC)      # 순응을 켜면 처지는 만큼 더 띄움
            push_until_wall(axis=axis, sign=-s, label=f"{job['tag']} 경계석에서 {'붙이기' if snug else '밀기'} {'XY'[axis]}",
                            max_dist=PACK_DIST if snug else CURB_OUT + CURB_IN + more, contact_force=ROW_PUSH_FORCE if snug else CURB_FORCE,
                            stiffness=SLIDE_STIFFNESS, aim=True, hold_z=z)
            q = list(get_current_posx(ref=DR_BASE)[0][:3])
            short = s * (q[axis] - want) if snug and want is not None else 0.0
            log.info(f"  {job['tag']}: 경계석 위 손끝 높이 {q[2] - z:+.1f} mm (목표 대비)" + (f", 블록에 닿을 자리까지 {short:+.1f} mm" if snug else ""))
            back = list(q)
            back[axis] += s * BACKOFF
            move(*back, DOWN_VEL, DOWN_ACC)
            move(back[0], back[1], top, DOWN_VEL, DOWN_ACC)
            if short <= CURB_SHORT:
                break
            log.warn(f"  {job['tag']}: 블록에 닿기 전에 걸림 ({short:.1f} mm 모자람) -> {CURB_RAISE:.1f} mm 높여 다시 ({n + 1}/3)")
            z += CURB_RAISE
        else:
            log.warn(f"  {job['tag']}: 경계석 위에서 밀지 못함. 놓인 자리 그대로 두고 계속")
            return
        if snug:
            job["at"] = (x, job["fy"] + (x - job["fx"]) * math.tan(math.radians(PL.YAW)))
            return
        job["curb_felt"] = prog["felt"]
        press_in(job, x, y, resume=True)

    def look_placed(area, job=None, near=None):
        """작업면을 찍어 이미 놓은 블록이 서거나 기울지 않았는지 확인 (12-24: 11번이 10번을 넘어뜨렸는데 모르고 계속함). 반환: (job 앞 블록의 뒷면 X, near 의 -Y 쪽 옆면 Y)."""
        fixes = 0
        while True:
            ks = [k for k, j in enumerate(jobs) if prog["done"][k] and j["area"] == area]
            go_travel(*get_current_posx(ref=DR_BASE)[0][:2])
            move(*PL.BEDS[area]["view"], RACK_VIEW[2], ori=PLACE_ORI)
            wait(0.3)
            front, bad, edge = eyes.look(job, [jobs[k] for k in ks], list(get_current_posx(ref=DR_BASE)[0])[:6], near)
            if not bad:
                return front, edge
            text = ", ".join(f"{jobs[ks[i]]['tag']} {kind}" for i, kind in bad)
            log.warn(f"  놓인 블록 이상: {text}")
            # 양 끝 벽(X) 쪽으로 들린 것도 기욺과 같이 누름: 끝 벽 바깥은 팔이 안 닿고, 실제로는 옆으로 밀 때 떠오른 것이었음 (12-24 12번)
            bad = [(i, "기욺" if kind[:4] in ("걸침+X", "걸침-X") else kind) for i, kind in bad]
            if fixes < 2 and len(bad) == 1 and bad[0][1] == "기욺":     # 기울기만 했으면 스스로 고쳐 봄 (12-24 사용자). 섰거나 빠졌으면 사람이
                fixes += 1
                fix_tilted(ks[bad[0][0]], push=fixes == 2)
                continue
            untouched = all(not jobs[ks[i]].get("curb_felt", True) for i, _ in bad)
            if fixes < CURB_TRIES + untouched and all(kind in ("걸침+Y", "걸침-Y") for _, kind in bad):
                for i, kind in bad:
                    # 경계석 안쪽 5.7 mm 까지 밀어도 손끝이 블록에 안 닿으면 걸친 것이 아님: 사람을 부르기 전에 옆 블록에 닿을 때까지 밂
                    # (12-28 실제 위쪽 6번: 0.6~0.8 N 으로 허공만 세 번씩 밀고 옆 밀기는 안 함)
                    snug = fixes >= CURB_TRIES
                    if snug:
                        log.warn(f"  {jobs[ks[i]]['tag']}: 경계석 쪽에서 밀어도 블록에 안 닿음 -> 걸친 것이 아니라 보고 옆 블록에 닿을 때까지 밂")
                    off_curb(ks[i], kind[2:], more=CURB_MORE * fixes, snug=snug)
                    jobs[ks[i]]["loose"] = True
                fixes += 1
                continue
            link.ask("INSERT_FAIL", f"{text}: 경계석에 걸쳤거나 서 있거나 기울었거나 빠져 있음. 손으로 바로 놓은 뒤 [재시도](다시 찍음) / [정지]", ["retry", "stop"])
            fixes = 0
            if not use_hmi:
                raise StopJob("놓인 블록이 바르지 않음")

    def push_side(k, end=0.0):
        """가로 블록 k 를 옆에서 다문 손끝으로 밀어 벽·옆 블록에 붙임 (위쪽 인도 +Y, 아래쪽 인도 -Y). 손끝이 들어갈 자리가 없으면 안 함.
        end: 블록 가운데가 아니라 X 로 이만큼 떨어진 곳을 밂 (틀어진 블록 펴기)."""
        job = jobs[k]
        s = job.get("pack", 1)
        x, y = job.get("at") or (job["x"], job["y"])
        x += end
        mid = PL.BEDS[job["area"]]["mid"]
        wall = mid[1] + job["shift"] + (x - mid[0]) * math.tan(math.radians(PL.YAW)) - PL.HALF_WIDTH       # -Y 쪽 벽
        wall += 0.0 if s > 0 else 2 * PL.HALF_WIDTH             # 손끝이 내려갈 쪽 벽
        need = WOOD_W / 2 + TIP_HALF_Y                          # 손끝이 옆면에 닿을 때 가운데 사이 거리
        room = s * (y - wall) - need - TIP_HALF_Y - 1.0
        by = y - s * (need + min(PACK_CLEAR, room))
        if room < 1.0:
            log.warn(f"  {job['tag']}: 옆에 손끝이 들어갈 자리가 없어 못 밂")
            return
        z, tol = job["gravel"] + PACK_DZ, PACK_LOW_TOL
        if job.get("top_z"):                                    # 누를 때 윗면을 쟀으면 위쪽을 밂. 못 쟀으면(다시 켠 뒤) 블록 위로 지나가지 않게 예전 높이
            z, tol = max(z, job["top_z"] - SIDE_BELOW_TOP), SIDE_LOW_TOL
            log.info(f"  {job['tag']}: 옆에서 밀 높이 = 윗면보다 {job['top_z'] - z:.1f} mm 아래")
        close_above(job, x, y, True)
        move(x, by, z + PACK_UP)
        if not push_down(x, by, z, "옆에서 밀기", tol):
            log.warn(f"  {job['tag']}: 옆에서 밀 높이까지 못 내려가 밀지 않음")
            return
        hit = push_until_wall(axis=1, sign=s, label=f"{job['tag']} 옆에서 붙이기 {'+' if s > 0 else '-'}Y", max_dist=PACK_DIST, contact_force=ROW_PUSH_FORCE,
                              stiffness=SLIDE_STIFFNESS, hold_z=z)
        pos = get_current_posx(ref=DR_BASE)[0]
        move(pos[0], pos[1] - s * BACKOFF / 2, pos[2], DOWN_VEL, DOWN_ACC)
        move(pos[0], pos[1] - s * BACKOFF / 2, z + PACK_UP, DOWN_VEL, DOWN_ACC)
        if hit is not None:
            x -= end
            job["at"] = (x, job["fy"] + (x - job["fx"]) * math.tan(math.radians(PL.YAW)))

    def make_room(n, force=ROW_PUSH_FORCE):
        """이 칸 앞줄을 뒤에서 -X 로 밀어 붙여 틈을 없앰 (줄의 첫 블록을 놓기 전, 뒤가 비어 있을 때만)."""
        for k, j in enumerate(jobs):
            if j["area"] == jobs[n]["area"] and j["unit"] == jobs[n]["unit"] - 1:
                x, y = j.get("at") or (j["x"], j["y"])
                close_above(j, x, y, True)
                hit = pack(j, x, y, force)
                j["at"] = (hit - TIP_HALF_X - W_HALF[j["dir"]], y)

    def align(area):
        """누르기만 한 블록: 방금 찍은 사진에서 맞추는 쪽에 빈틈이 있을 때만 밂 (12-24 사용자). 하나라도 밀었으면 True."""
        moved = False
        for k, job in enumerate(jobs):
            if job["area"] != area or not prog["done"][k] or not job.get("loose"):
                continue
            wall = job["dir"] == "V" or job["nth"] == 0
            gap, what = eyes.side_gap(job), "바깥벽" if wall else "옆 블록"
            short = eyes.end_short(job) if wall else None       # 벽에 맞추는 블록은 끝이 기준선에 닿았는지로 봄 (12-24 사용자: 1·2번이 안 맞는데 안 밂)
            if short is not None:
                log.info(f"  {job['tag']}: 블록 끝이 기준선보다 {short:+.1f} mm 모자람 (빈틈 " + ("못 잼" if gap is None else f"{gap:.1f}") + ")")
                near = short <= END_MIN and (job["dir"] == "V" or gap is None or gap <= GAP_MIN)
                gap = short if job["dir"] == "V" else max(short, gap or 0.0)
            else:
                near = gap is not None and gap <= GAP_MIN
            if near:
                x = (job.get("at") or (job["x"], job["y"]))[0]
                log.info(f"  {job['tag']}: {what}과 빈틈 {max(gap, 0.0):.1f} mm -> 안 밂")
                job["at"] = (x, job["fy"] + (x - job["fx"]) * math.tan(math.radians(PL.YAW)))
            else:
                log.info(f"  {job['tag']}: {what}과 빈틈 " + ("을 못 잼" if gap is None else f"{gap:.1f} mm") + " -> 밀어 붙임")
                if job["dir"] == "H" and job["nth"] < 2:
                    push_side(k)
                    job["turn"] = 2                             # 다음 사진에서 틀어졌는지 봄 (straighten)
                else:                                           # 세로와 줄의 마지막 칸은 옆에 손끝이 들어갈 자리가 없어 도로 쪽 경계석 위에서 밂
                    off_curb(k, "+Y" if job["pack"] < 0 else "-Y", snug=True)
                moved = True
            job["loose"] = False
        return moved

    def straighten(area):
        """밀어 붙인 가로 블록이 사진에서 벽과 틀어져 있으면 처진 쪽 끝을 밂 (12-24: 틀어진 10번 옆에 11번이 끼임). 밀었으면 True."""
        moved = False
        for k, job in enumerate(jobs):
            if job["area"] != area or not prog["done"][k] or not job.get("turn"):
                continue
            a = eyes.side_angle(job)
            if a is None or abs(a) <= TURN_MAX:
                log.info(f"  {job['tag']}: 민 뒤 벽과 틀어진 각 " + ("못 잼" if a is None else f"{a:+.1f}°"))
                job["turn"] = 0
                continue
            log.warn(f"  {job['tag']}: 벽과 {a:+.1f}° 틀어짐 -> {'뒤쪽' if a * job['pack'] < 0 else '앞쪽'} 끝을 밀어 폄")
            push_side(k, end=TURN_X if a * job["pack"] < 0 else -TURN_X)
            job["turn"] -= 1
            moved = True
        return moved

    def lift_again(job, x, y, grip_up):
        """덜 들어가 솟은 블록을 다시 집어 듦 (12-24 사용자: 기울면 다시 잡아 들고 다시 놓기). 옆 블록보다 솟은 부분만 물어 손끝이 옆에 안 닿음.
        집었으면 True. 못 집으면 손을 벌려 위로 빠지고 False."""
        d, tag, top = job["dir"], job["tag"], job["top_z"] - K_TOP
        flat = job["gravel"] + TOP_DZ                           # 옆 블록 윗면
        if job.get("lifts", 0) >= LIFTS or not prog["from"] or top - flat < LIFT_OVER + LIFT_BITE:
            return False
        job["lifts"] = job.get("lifts", 0) + 1
        z = flat + LIFT_OVER + K_TOP
        log.warn(f"  {tag}: 덜 들어감 (윗면 {top:.1f} mm) -> 다시 집어 듦 ({job['lifts']}/{LIFTS})")
        link.action(f"{tag}: 덜 들어간 블록 다시 집기")
        go_travel(x, y)
        release(OPEN[d])
        move(x, y, z + DROP_CLEAR_DZ)
        wait(0.3)
        hit, why = descend_contact(x, y, z + DROP_CLEAR_DZ, z + prog["droop"], RZ, PLACE_VEL, STIFF_Z, PLACE_CONTACT_FORCE, PLACE_TIMEOUT, "다시 집기")
        at = get_current_posx(ref=DR_BASE)[0][2]
        w = grip() if hit is None and "까지 내려가도" in why and abs(at - z) < LIFT_BITE / 2 else 0.0
        if HELD[d][0] < w < HELD[d][1]:
            b = top - BLOCK_H - at                              # 손에서 본 블록 밑면 높이
            i, fx, fy, rz, fz = prog["from"]
            prog["from"] = (i, fx, fy, rz, fz + (grip_depth - grip_up) - K_TOP - BLOCK_H - b)
            prog["holding"], prog["grip_up"], prog["step"] = True, grip_depth - K_TOP - BLOCK_H - b, "place"
            prog["off_y"] = 0.0                                 # 이번에는 블록 가운데를 잡음
            move(x, y, at + PICK_LIFT_DZ, PICK_LIFT_VEL, PICK_LIFT_VEL)
            go_travel(x, y)
            check_held(d)
            return True
        log.warn(f"  {tag}: 다시 집지 못함 (높이 {at - z:+.1f} mm, 폭 {w:.1f} mm)")
        release(OPEN[d])
        go_travel(x, y)
        return False

    def tamp_rear(job):
        """패턴 2: 방금 찍은 자리에서 앞줄 뒷면을 사진으로 재어 job["tamp_rear"] 에 적음. 가로 세 장 중 가장 튀어나온 블록에 맞춤. 못 재면 None."""
        row = [j for k, j in enumerate(jobs) if prog["done"][k] and j["area"] == job["area"] and j["unit"] == job["unit"] - 1]
        ends = {j["cell"]: (j.get("at") or (j["fx"], j["fy"]))[0] + W_HALF[j["dir"]] for j in row}
        if not ends:
            return
        want = ends.get(job["cell"], max(ends.values()))
        probe = dict(job, x=want + W_HALF[job["dir"]] + CL.GAP_LINE)
        front, _, _ = eyes.look(probe, row, list(get_current_posx(ref=DR_BASE)[0])[:6])
        if front is not None and abs(front - want) <= FRONT_MAX:
            job["tamp_rear"] = front + max(ends.values()) - want
            log.info(f"  {job['tag']}: 다짐판 자리용 앞줄 뒷면 X {job['tamp_rear']:.1f}")

    def look_front(n):
        """집기 전(빈손): 작업면을 찍어 앞 블록 뒷면을 재고 이 칸의 놓을 자리를 거기에 맞춤. 첫 줄(벽)과 패턴 2(누른 뒤 밀어 붙임)는 안 함."""
        job = jobs[n]
        if old_way or not any(prog["done"][k] and j["area"] == job["area"] for k, j in enumerate(jobs)):
            return
        link.action(f"{n + 1}번 칸 ({job['tag']}): 앞 블록 위치 재기")
        measure = job["unit"] > 0 and not job["tight"]
        job["rear"] = job["tamp_rear"] = None
        near = next((k for k, j in enumerate(jobs) if j["area"] == job["area"] and j["unit"] == job["unit"] and j["cell"] == job["cell"] - job.get("pack", 1)), None)
        side = jobs[near] if near is not None and job["dir"] == "H" else None
        want = job["x"] - W_HALF[job["dir"]] - CL.GAP_LINE
        y0 = job["y"]
        for again in (False, True):                             # 자리가 모자라면 이미 놓인 블록을 밀어 자리를 만들고 다시 찍음 (12-24 사용자)
            front, edge = look_placed(job["area"], job if measure else None, side)
            short = (not again and measure and near is None and front is not None and abs(front - want) <= FRONT_MAX
                     and (job["last"] or job.get("backs") or not fit_x(front, job)[2]))        # 마지막 줄은 손가락 자리도 있어야 해서 늘 밂
            if not again and align(job["area"]):                # 밀었으면 다시 찍음
                if short and not any(j.get("turn") for j in jobs if j["area"] == job["area"]):     # 앞줄도 밀 것이면 이어서 밀고 한 번만 찍음 (12-24 사용자)
                    log.info(f"  {job['tag']}: 같은 사진에서 다음 블록 자리도 모자람 -> 사진 없이 이어서 뒤에서 밂")
                else:
                    front, edge = look_placed(job["area"], job if measure else None, side)
                    short = short or (measure and near is None and front is not None and abs(front - want) <= FRONT_MAX and not fit_x(front, job)[2])
            while straighten(job["area"]):                      # 블록마다 두 번까지
                front, edge = look_placed(job["area"], job if measure else None, side)
            pushed = False
            s = job.get("pack", 1)
            if not again and edge is not None and s * (edge - y0) < WOOD_W / 2 - SIDE_TOL:         # 누른 뒤 이미 밀었으므로 사진 오차보다 클 때만
                log.info(f"  {job['tag']}: 옆 블록이 {WOOD_W / 2 - s * (edge - y0):.1f} mm 들어와 있음 -> 벽 쪽으로 밀어 자리 만들기")
                push_side(near)
                pushed = True
            if short:
                log.info(f"  {job['tag']}: {'마지막 줄' if job['last'] else '남은 틈이 모자람'} -> 앞줄을 뒤에서 밀어 자리 만들기")
                make_room(n, ROOM_FORCE if job["last"] or job.get("backs") else ROW_PUSH_FORCE)
                pushed = True
            if not again and not pushed and near is not None and job["dir"] == "H" and job.get("backs"):
                push_side(near)                                 # 걸려서 돌아온 칸: 옆 블록을 한 번 더 붙임
                pushed = True
            if not pushed:
                break
        if edge is not None and s * (edge - y0) < WOOD_W / 2 - SIDE_TOL:     # 밀어도 모자라면 이 블록이 비켜 놓임 (남은 폭 안에서만)
            job["y"] = y0 - s * min(WOOD_W / 2 + 0.3 - s * (edge - y0), SIDE_ROOM)
            log.info(f"  {job['tag']}: 옆 블록 옆면 Y {edge:.1f} -> 놓는 Y 를 {job['y'] - y0:+.1f} mm 옮김")
        if job["unit"] > 0 and job["tight"]:                    # 12-31 사용자 "템핑은 무조건": 패턴 2 도 다짐판 자리를 잡게 뒷면만 잼 (놓을 자리는 그대로)
            tamp_rear(job)
        if not measure:
            return
        if front is None or abs(front - want) > FRONT_MAX:
            job["found"] = False
            log.warn(f"  {job['tag']}: 앞 블록 뒷면을 사진으로 못 잼 ({'경계 없음' if front is None else f'{front - want:+.1f} mm'}) -> 떨어져 내려서 밀어 찾음")
            return
        job["rear"] = job["tamp_rear"] = front                  # 다짐판 자리도 이 값으로 (계산값은 12-24 실제로 2.3 mm 달라 블록을 건드림)
        x, gap, direct = fit_x(front, job)
        log.info(f"  {job['tag']}: 앞 블록 뒷면 X {front:.1f} (계산보다 {front - want:+.1f} mm) -> 틈 {gap:.1f} mm, 놓는 X {x:.2f}"
                 + ("" if direct else ", 남은 틈이 모자라 살짝 밀어 붙임"))
        job.update(x=x, y=job["y"] + (x - job["x"]) * math.tan(math.radians(PL.YAW)), found=True, direct=direct)

    # ===================================== 05-8. 놓을 자리만 다시 평탄화 =====================================
    def slide(p, vel, base):
        """스크래퍼·받침 가까이에서 천천히 이동. 힘이 base 에서 LV.FORCE 넘게 변하면 멈춤. 반환: 끝까지 갔는지."""
        link.checkpoint()
        amovel(posx(*p), vel=vel, acc=DOWN_ACC, ref=DR_BASE, mod=DR_MV_MOD_ABS)
        far = math.dist(p[:3], get_current_posx(ref=DR_BASE)[0][:3])
        t0 = time.monotonic()
        while True:
            f = base_ft()
            df = math.dist(f[:3], base[:3]) if f else 0.0
            link.force(df, LV.FORCE)
            if df > LV.FORCE:
                move_stop()
                log.warn(f"  스크래퍼: 힘 {df:.0f} N -> 멈춤 (한도 {LV.FORCE:.0f})")
                wait(0.3)
                return False
            if check_motion() == 0:
                if math.dist(get_current_posx(ref=DR_BASE)[0][:3], p[:3]) < 3.0:
                    return True
                if time.monotonic() - t0 > 1.0:                 # 정지 버튼이나 안전 정지로 중간에 섬
                    link.checkpoint()
                    stop_with("ROBOT_ERROR", "스크래퍼를 움직이다 중간에 멈춤")
            if time.monotonic() - t0 > far / vel + 15.0:
                move_stop()
                stop_with("ROBOT_ERROR", "스크래퍼 이동이 시간 안에 끝나지 않음")
            time.sleep(0.02)

    def rest_force():
        """가만히 있을 때의 힘 (0.5 s 평균)."""
        wait(0.3)
        got = [f for f in (base_ft() for _ in range(10) if not wait(0.05)) if f]
        if not got:
            stop_with("ROBOT_ERROR", "힘 값을 읽지 못함")
        return [sum(v) / len(got) for v in zip(*got)]

    def carry(p):
        """들고 있는 자세 그대로 올라가 p 위 이동 높이까지. 먼 쪽은 낮게."""
        now = get_current_posx(ref=DR_BASE)[0]
        high = lambda x: LV.CARRY if x < TRAVEL_FAR_X else TRAVEL_FAR_Z
        move(*now[:2], max(now[2], high(now[0])), DOWN_VEL, DOWN_ACC, ori=now[3:6])
        move(*p[:2], high(p[0]), 100, 100, ori=p[3:6])

    def dock(up):
        return [*LV.PICK[:2], LV.PICK[2] + up, *LV.PICK[3:]]

    def take_tool():
        """받침에서 스크래퍼를 쥠. 못 쥐면 사람에게 묻고 다시."""
        while True:
            link.action("스크래퍼 집기")
            carry(dock(0))
            release(45)
            base = rest_force()
            ok = slide(dock(30), 50, base) and slide(dock(0), 10, base)
            w = grip() if ok else None
            if ok and LV.HIGH_GRIP[0] < w <= LV.HIGH_GRIP[1]:   # 홈 위쪽을 묾: 사람에게 묻기 전에 조금 낮춰 한 번 더 (12-30)
                log.info(f"  스크래퍼 홈 위를 문 듯 (폭 {w:.1f} mm) -> {LV.PICK_LOWER:.0f} mm 낮춰 다시")
                release(45)
                ok = slide(dock(10), 10, base) and slide(dock(-LV.PICK_LOWER), 10, base)
                w = grip() if ok else None
            if ok and abs(w - LV.HELD) <= LV.HELD_TOL:
                prog["tool"] = True
                move(*dock(30)[:3], 10, DOWN_ACC, ori=LV.PICK[3:])
                return
            if ok:
                release(45)
            move(*dock(70)[:3], DOWN_VEL, DOWN_ACC, ori=LV.PICK[3:])
            carry(dock(0))
            if link.ask("GRIP_FAIL", f"스크래퍼를 못 쥠 ({'내려가다 걸림' if not ok else f'폭 {w:.1f} mm, 정상 {LV.HELD}'}). 받침의 스크래퍼를 바로 꽂은 뒤 [재시도] / [정지]",
                        ["retry", "stop"]) != "retry":
                raise StopJob("스크래퍼를 못 쥠")

    def put_tool():
        """쥔 도구(스크래퍼 또는 다짐판)를 제자리에 돌려놓음. 정지했다 이어서 할 때도 부름."""
        if prog["tool"] == "tamp":
            return put_plate()
        link.action("스크래퍼 돌려놓기")
        while abs(eyes.width() - LV.HELD) > LV.HELD_TOL:        # 멈춘 사이에 빠짐
            if link.ask("GRIP_FAIL", "스크래퍼가 손에 없음. 받침에 바로 꽂은 뒤 [재시도](빈손으로 계속) / [정지]", ["retry", "stop"]) != "retry":
                raise StopJob("스크래퍼가 손에 없음")
            if abs(eyes.width() - LV.HELD) > LV.HELD_TOL:
                prog["tool"] = False
                return
        carry(dock(0))
        while True:
            base = rest_force()
            if slide(dock(30), 50, base) and slide(dock(5), 10, base):      # 집은 높이까지 내리면 받침에 먼저 닿음 (1차 실기)
                break
            move(*dock(70)[:3], 10, DOWN_ACC, ori=LV.PICK[3:])
            if link.ask("GRIP_FAIL", "스크래퍼를 받침에 넣다 걸림. 받침을 확인하고 [재시도] / [정지]", ["retry", "stop"]) != "retry":
                raise StopJob("스크래퍼를 받침에 못 넣음")
        release(45)
        prog["tool"] = False
        move(*dock(30)[:3], 10, DOWN_ACC, ori=LV.PICK[3:])
        move(*dock(70)[:3], DOWN_VEL, DOWN_ACC, ori=LV.PICK[3:])

    def stroke(act, ar):
        """한 번 쓸기. 반환: 힘에 걸리지 않고 끝까지 갔는지."""
        a, b = LV.poses(act, ar)
        carry(a)
        base = rest_force()
        ok = slide([*a[:2], a[2] + 45 - act[5], *a[3:]], 50, base)          # 날끝이 경계석보다 약 13 mm 위
        ok = ok and slide([*a[:2], a[2] + 8, *a[3:]], 10, base) and slide(a, 2, base) and slide(b, 10, base)
        now = get_current_posx(ref=DR_BASE)[0]
        move(*now[:2], LV.CARRY if now[0] < TRAVEL_FAR_X else TRAVEL_FAR_Z, DOWN_VEL, DOWN_ACC, ori=now[3:6])
        return ok

    def plate_dock(up):
        return [*LV.PLATE_PICK[:2], LV.PLATE_PICK[2] + up, *LV.PLATE_PICK[3:]]

    def take_plate():
        """거치대에서 다짐판을 쥠. 반환: 쥐었는지. 못 쥐면 이번 작업에서는 다지지 않음 (쓸기만으로 계속)."""
        link.action("다짐판 집기")
        carry(plate_dock(0))
        release(LV.PLATE_OPEN)
        base = rest_force()
        if slide(plate_dock(50), 50, base) and slide(plate_dock(0), 10, base):
            with open(LV.MARK, "w"):                            # 쥐기 직전에 남김: 여기서 꺼져도 다음에 켤 때 앎
                pass
            w = grip()
            if LV.PLATE_HELD[0] < w < LV.PLATE_HELD[1] and not LV.PLATE_GRIP[0] <= w <= LV.PLATE_GRIP[1]:
                log.warn(f"  다짐판을 비뚤게 쥔 것 같음 (폭 {w:.1f} mm) -> 거치대에서 놓았다가 다시 쥠")
                move(*plate_dock(1)[:3], 3, DOWN_ACC, ori=LV.PLATE_PICK[3:])      # 돌려놓을 때와 같은 높이에서 벌림
                release(LV.PLATE_OPEN)
                move(*plate_dock(0)[:3], 3, DOWN_ACC, ori=LV.PLATE_PICK[3:])
                w = grip()
            if LV.PLATE_GRIP[0] <= w <= LV.PLATE_GRIP[1]:
                prog["tool"] = "tamp"
                log.info(f"  다짐판을 쥠 (폭 {w:.1f} mm)")
                move(*plate_dock(40)[:3], 20, DOWN_ACC, ori=LV.PLATE_PICK[3:])
                return True
            why = f"폭 {w:.1f} mm"
            move(*plate_dock(1)[:3], 3, DOWN_ACC, ori=LV.PLATE_PICK[3:])
            release(LV.PLATE_OPEN)
            os.remove(LV.MARK)
        else:
            why = "내려가다 걸림"
        move(*plate_dock(60)[:3], 20, DOWN_ACC, ori=LV.PLATE_PICK[3:])
        carry(plate_dock(0))
        prog["no_tamp"] = True
        log.warn(f"  다짐판을 못 쥠 ({why}) -> 이번에는 다지지 않고 쓸기만 함. 거치대를 확인하세요")
        return False

    def put_plate():
        """다짐판을 거치대에 돌려놓음."""
        link.action("다짐판 돌려놓기")
        while eyes.width() < LV.PLATE_HELD[0]:
            if link.ask("GRIP_FAIL", "다짐판이 손에 없음. 거치대에 꽂은 뒤 [재시도](빈손으로 계속) / [정지]", ["retry", "stop"]) != "retry":
                raise StopJob("다짐판이 손에 없음")
            if eyes.width() < LV.PLATE_HELD[0]:
                prog["tool"] = False
                if os.path.exists(LV.MARK):
                    os.remove(LV.MARK)
                return
        carry(plate_dock(0))
        while True:
            base = rest_force()
            if slide(plate_dock(40), 50, base) and slide(plate_dock(8), 10, base) and slide(plate_dock(1), 3, base):      # 끝은 천천히 (12-29 14:39 여기서 47 N 안전 정지)
                break
            move(*plate_dock(60)[:3], 10, DOWN_ACC, ori=LV.PLATE_PICK[3:])
            if link.ask("GRIP_FAIL", "다짐판을 거치대에 넣다 걸림. 거치대를 확인하고 [재시도] / [정지]", ["retry", "stop"]) != "retry":
                raise StopJob("다짐판을 거치대에 못 넣음")
        release(LV.PLATE_OPEN)
        prog["tool"] = False
        if os.path.exists(LV.MARK):
            os.remove(LV.MARK)
        move(*plate_dock(40)[:3], 20, DOWN_ACC, ori=LV.PLATE_PICK[3:])
        move(*plate_dock(80)[:3], DOWN_VEL, DOWN_ACC, ori=LV.PLATE_PICK[3:])

    def tap(x, y, z, low, lift=LV.TAP_LIFT):
        """닿은 높이 z 위 lift (10 mm) 에서 low 까지 LV.TAPS 번 두드리기 (순응 제어). 한도를 넘으면 바로 들고, 다음부터 덜 내려감.
        반환: (가장 큰 힘, 두드린 횟수, 한도를 넘은 횟수, 끝까지 했는지). 닿은 높이까지 줄여도 넘으면 그만둠."""
        up = [x, y, z + lift, *LV.PLATE_ORI]
        hits = overs = 0
        move(*up[:3], 30, DOWN_ACC, ori=LV.PLATE_ORI)
        set_ref_coord(DR_BASE)
        task_compliance_ctrl(stx=[3000, LV.PLATE_SOFT_Y, LV.TAP_STIFF, 200, 200, 200])
        peak = 0.0
        try:
            wait(0.3)
            f0 = [v for v in (tool_fz() for _ in range(5)) if v is not None]
            if not f0:
                stop_with("ROBOT_ERROR", "툴 힘 값을 읽지 못함")
            f0 = sum(f0) / len(f0)
            for _ in range(LV.TAPS):
                link.checkpoint()
                hits += 1
                for p in ([x, y, low, *LV.PLATE_ORI], up):
                    over, least = False, (z + lift - low) / LV.TAP_VEL
                    amovel(posx(*p), vel=LV.TAP_VEL, acc=LV.TAP_ACC, ref=DR_BASE, mod=DR_MV_MOD_ABS)
                    t0 = time.monotonic()
                    while True:
                        f = tool_fz()
                        df = abs(f - f0) if f is not None else 0.0
                        peak = max(peak, df)
                        link.force(df, LV.TAP_ABORT)
                        if df > LV.TAP_ABORT and p is not up:
                            move_stop()
                            over = True
                            break
                        dt = time.monotonic() - t0
                        if dt >= least and check_motion() == 0:
                            break
                        if dt > 5.0:
                            move_stop()
                            stop_with("ROBOT_ERROR", "두드리는 이동이 시간 안에 끝나지 않음")
                        time.sleep(0.02)                        # 더 자주 물으면 브링업 통신이 끊긴 적이 있음 (1차, 1.3014)
                    if over:
                        overs += 1
                        wait(0.2)
                        if low >= z:
                            return peak, hits, overs, False
                        low = min(low + LV.TAP_EASE, z)
        finally:
            wait(0.3)
            release_compliance_ctrl()
        return peak, hits, overs, True

    def feel_arm():
        """plate_touch 가 쓰는 로봇."""
        from types import SimpleNamespace as NS
        return NS(dr=NS(DR_BASE=DR_BASE, DR_MV_MOD_ABS=DR_MV_MOD_ABS, set_ref_coord=set_ref_coord, task_compliance_ctrl=lambda s: task_compliance_ctrl(stx=s),
                        release_compliance_ctrl=release_compliance_ctrl, amovel=amovel, check_motion=check_motion, get_tool_force=lambda ref: base_ft() or stop_with("ROBOT_ERROR", "툴 힘 값을 읽지 못함")),
                  ws=NS(check=lambda p: None), posx=posx, _move_stop=move_stop, current_pos=lambda: list(get_current_posx(ref=DR_BASE)[0])[:6],
                  movel=lambda p, vel, acc: move(*p[:3], vel, acc, ori=tuple(p[3:])))

    def feel_end(x, y, hit, sign):
        """줄 끝 자리에서 땅에 닿은 뒤(hit): 조금 들어 X 로 끝 경계석을 살살 대 보고 (순응 제어), 붙여서 두드릴 X 를 돌려줌 (12-30 사용자). 못 찾으면 None."""
        from paving_inspect.plate_touch import FeelError, find_end
        c = LV.END_TOUCH
        up = hit + c["up_mm"]
        move(x, y, up, 10, DOWN_ACC, ori=LV.PLATE_ORI)
        try:
            return find_end(feel_arm(), x, y, up, LV.PLATE_ORI, sign, c, log, sleep=time.sleep, clock=time.monotonic)
        except FeelError as e:
            log.warn(f"  {e} -> 지금 자리에서 두드림")
            return None

    def feel_curbs(x, y, hit, c):
        """판이 (x, y) 홈 안에서 땅에 닿은 뒤(hit): 조금 들어 양쪽 경계석을 살살 대 보고 두드릴 Y 들을 돌려줌 (plate_touch, 12-30 사용자). 못 찾으면 [y].
        끝나면 판은 홈 안 (x, y) 에 떠 있음."""
        from paving_inspect.plate_touch import FeelError, find_ys
        arm = feel_arm()
        up = hit + c["up_mm"]
        move(x, y, up, 10, DOWN_ACC, ori=LV.PLATE_ORI)
        try:
            return find_ys(arm, x, y, up, LV.PLATE_ORI, c, log, sleep=time.sleep, clock=time.monotonic)
        except FeelError as e:
            log.warn(f"  {e} -> 지금 자리에서 한 번만 두드림")
            return [y]

    def tamp_ground(spots, z, ar, gravel, whole=False, count=(0, None)):
        """다짐판으로 자리마다 두드리고 판을 돌려놓음. 예상보다 높은 데서 닿으면 (경계석·블록에 걸침) 두드리지 않고 그만둠.
        whole: 인도 전체 (② 평탄화 뒤). 이미 설계 높이여도 고르게 두드리고, 못 두드리는 자리는 건너뛰고 다음 자리로.
        이미 쥐고 있으면 다시 안 집고, 다 두드린 뒤 쥔 채로 둠 (부른 쪽이 돌려놓음). count: (앞 인도에서 끝낸 자리 수, 전체 자리 수)."""
        high = LV.PLATE_HIGH_WHOLE if whole else LV.PLATE_HIGH
        method, touch = LV.plate_method(log)
        prog["tapped"] = 0
        if prog["tool"] != "tamp":
            if not take_plate():
                return False
            prog["plate_dy"] = []                               # 손 안에서 판이 치우친 양. 다시 쥐면 달라짐
        for i, (x, y) in enumerate(spots, 1):
            link.action(f"다지기 {count[0] + i}/{count[1] or len(spots)}")
            u, v = ar.to_local(np.array([[x, y, 0.0]]))[0, :2]
            want = float(np.median(z[LV.box(u - 30, u + 30, v - 32, v + 32)])) + LV.PLATE_TCP
            cam = y                                             # 정해 둔 자리
            y += float(np.median(prog["plate_dy"])) if prog["plate_dy"] else 0.0
            carry([x, y, 0.0, *LV.PLATE_ORI])
            top = want + LV.PROBE_FROM                          # 순응을 켜면 10 mm 쯤 처지므로 넉넉히 위에서
            x0, y0 = x, y
            for dx, dy in LV.PLATE_SHIFT:                       # 경계석에 걸치면 두드리지 않고 들어서 옆이나 앞뒤로 옮겨 다시 (12-29 사용자)
                x, y = x0 + dx, y0 + dy
                move(x, y, top, DOWN_VEL, DOWN_ACC, ori=LV.PLATE_ORI)
                hit, why = descend_contact(x, y, top, want - LV.PLATE_LOW, RZ, 10, LV.PROBE_STIFF, PLACE_CONTACT_FORCE, PLACE_TIMEOUT, "다짐판 대기",
                                           ori=LV.PLATE_ORI, stiff_y=LV.PLATE_SOFT_Y)
                if hit is None:
                    break
                if hit <= want + high:
                    prog["plate_dy"].append(y - cam)            # 들어간 자리를 기억해 다음 자리에 씀
                    break
                log.warn(f"  다지기 {i}/{len(spots)}: 예상보다 {hit - want:.1f} mm 위에서 닿음 (경계석에 걸친 듯, 앞뒤 {dx:+.1f}, 옆 {dy:+.1f} mm 자리) -> 두드리지 않고 옮겨서 다시")
                move(x, y, top, DOWN_VEL, DOWN_ACC, ori=LV.PLATE_ORI)
            if hit is None or hit > want + high:
                log.warn(f"  다지기 {i}/{len(spots)}: " + (f"예상보다 {hit - want:.1f} mm 위에서 닿음 (경계석에 걸친 듯)" if hit is not None else f"땅에 안 닿음 ({why})") + (" -> 이 자리는 건너뜀" if whole else " -> 이번 작업에서는 다지지 않음"))
                move(x, y, top, 30, DOWN_ACC, ori=LV.PLATE_ORI)
                if whole:
                    continue
                prog["no_tamp"] = True
                break
            low = None if whole else LV.tap_low(hit, want, gravel)
            if low is None:                                     # 12-31 사용자 "템핑은 무조건": 이미 설계 바닥이어도 인도 전체를 다질 때만큼 두드림
                low = hit - LV.TAP_WHOLE
            log.info(f"  다지기 {i}/{len(spots)}: 모래 높이 Z {want:.1f}, 닿은 Z {hit:.1f} -> Z {low:.1f} 까지 (모래에서 {want - low:.1f} mm 아래)")
            # 기존: 닿은 자리에서 한 번 -> tap(x, y, hit, low). plate_edge.yaml 의 method: fixed 로 돌아감
            ys = feel_curbs(x, y, hit, touch) if method == "touch" else [y]
            if len(ys) > 1 or ys != [y]:
                prog["plate_dy"][-1] = sum(ys) / len(ys) - cam  # 다음 자리는 잰 가운데로 내려감
            # 인도 전체 다짐의 양 끝 자리 (블록이 없을 때만): 끝 경계석까지 밀어 붙이고, 홈에서 안 빠지게 조금씩만 들며 두드림
            sign = (-1 if i == 1 else 1) if whole and method != "touch" and LV.END_TOUCH and len(spots) > 1 and i in (1, len(spots)) else 0
            end_x = feel_end(x, y, hit, sign) if sign else None
            if end_x is not None:
                x = end_x
            peak = hits = overs = 0
            felt, depth, done = ys != [y], hit - low, []
            if felt:
                move(x, y, top, 30, DOWN_ACC, ori=LV.PLATE_ORI)     # 홈에서 곧게 올라온 뒤 옆으로
            for n, yi in enumerate(ys + [y] * felt):                          # 붙인 자리가 모두 걸치면 처음 자리에서
                if felt:
                    if done and n == len(ys):
                        break
                    move(x, yi, top, DOWN_VEL, DOWN_ACC, ori=LV.PLATE_ORI)
                    h, why = descend_contact(x, yi, top, want - LV.PLATE_LOW, RZ, 10, LV.PROBE_STIFF, PLACE_CONTACT_FORCE, PLACE_TIMEOUT, "다짐판 대기",
                                             ori=LV.PLATE_ORI, stiff_y=LV.PLATE_SOFT_Y)
                    if h is None or h > want + high:            # 경계석에 얹힌 채로는 두드리지 않음
                        log.warn(f"  다지기 {i}/{len(spots)}: 붙인 자리 Y {yi:.1f} 에서 " + (f"{h - want:.1f} mm 위에서 닿음" if h is not None else f"땅에 안 닿음 ({why})") + " -> 두드리지 않음")
                        move(x, yi, top, 30, DOWN_ACC, ori=LV.PLATE_ORI)
                        ok = True
                        continue
                    hit, low = h, min(h, max(low, h - depth))   # 앞에서 두드려 내려간 만큼 더 깊이 가지 않게
                p1, h1, o1, ok = tap(x, yi, hit, low, LV.TAP_LIFT if end_x is None else LV.END_TOUCH["up_mm"])
                peak, hits, overs = max(peak, p1), hits + h1, overs + o1
                done.append(yi)
                if felt:
                    move(x, yi, top, 30, DOWN_ACC, ori=LV.PLATE_ORI)
                if not ok:
                    break
            ys, y = done or [y], done[-1] if done else y
            prog["tapped"] += bool(done) and ok
            log.info(f"  다지기 {i}/{len(spots)}: X {x:.1f}, 닿은 높이 예상보다 {hit - want:+.1f} mm, {hits}번 두드림, 최대 {peak:.0f} N"
                     + (f" (양쪽 경계석에 붙여 Y {ys[0]:.1f}, {ys[-1]:.1f})" if len(ys) > 1 else "")
                     + (f" ({'앞' if sign < 0 else '끝'} 경계석에 붙임)" if end_x is not None else "")
                     + (f", {LV.TAP_ABORT:.0f} N 을 {overs}번 넘어 그때마다 {LV.TAP_EASE:.0f} mm 덜 내려감" if overs else ""))
            if end_x is not None:                               # 경계석을 긁으며 올라오지 않게 먼저 떨어짐
                x -= sign * 2.0
                move(x, y, hit + LV.END_TOUCH["up_mm"], 10, DOWN_ACC, ori=LV.PLATE_ORI)
            move(x, y, top, 30, DOWN_ACC, ori=LV.PLATE_ORI)
            if not ok:
                log.warn(f"  닿은 높이까지만 내려가도 {LV.TAP_ABORT:.0f} N 을 넘음 -> 이번 작업에서는 다지지 않음")
                prog["no_tamp"] = True
                break
        if whole:
            carry([spots[0][0], spots[0][1], 0.0, *LV.PLATE_ORI])      # 먼 쪽에서는 낮게 다니므로, 가까운 자리까지 와서 높이 올린 뒤 거치대로 (올 때와 같은 길)
            return True
        put_plate()
        return True

    def tamp_edges(a, spots, z, ar, ecfg, count):
        """12-30 ycs 방식 (plate_cover.cover): 카메라로 틈을 보며 판을 경계석과 벽에 붙여 자리마다 두 번 (카메라 쪽, 반대쪽) 다짐. 인도 전체를 다질 때만.
        두드리기와 '높게 닿으면 걸침' 확인은 tamp_ground 와 같음. 끝나면 판은 쥔 채. 반환: 판을 쥐었는지. prog["tapped"]: 빠짐없이 다진 자리 수."""
        from paving_inspect.depth_step import posx_to_matrix
        from paving_inspect.plate_cover import EdgeAbort, cover
        from paving_task.eyes import EyeError
        prog["tapped"] = 0
        if prog["tool"] != "tamp":
            if not take_plate():
                return False
            prog["plate_dy"] = []
        xs, y0, cam, bed = [x for x, _ in spots], spots[0][1], ecfg["camera"], beds[a]
        folder, shot_n = os.path.join(os.path.expanduser("~/c1_logs/tamp_edge"), time.strftime("%Y%m%d_%H%M%S_") + a), [0]

        def see(tag):
            wait(0.5)                                           # 멈추기 전에 찍힌 영상이 늦게 오는 것을 거름 (eyes._grab 과 같음)
            depths, K = eyes.depth_shots(cam["frames"], 0.05)
            T = posx_to_matrix(list(get_current_posx(ref=DR_BASE)[0])[:6]) @ eyes.g2c
            link.checkpoint()
            shot_n[0] += 1
            try:                                                # 실물 사진으로 값을 맞춰 볼 수 있게 남김
                os.makedirs(folder, exist_ok=True)
                np.savez_compressed(os.path.join(folder, f"{shot_n[0]:02d}_{tag}.npz"), depths=np.stack(depths), K=K, T=T)
            except OSError as e:
                log.warn(f"  다짐판 사진 저장 실패: {e}")
            return depths, K, T

        def tamp_at(x, y, out):
            u, v = ar.to_local(np.array([[x, y, 0.0]]))[0, :2]
            want = float(np.median(z[LV.box(u - 30, u + 30, v - 32, v + 32)])) + LV.PLATE_TCP
            top, name = want + LV.PROBE_FROM, f"다지기 {out['spot']}/{len(xs)} {'카메라 쪽' if out['pass'] == 'near' else '반대쪽'}"
            link.action(f"다지기 {count[0] + out['spot']}/{count[1] or len(xs)}")
            move(x, y, top, DOWN_VEL, DOWN_ACC, ori=LV.PLATE_ORI)
            hit, why = descend_contact(x, y, top, want - LV.PLATE_LOW, RZ, 10, LV.PROBE_STIFF, PLACE_CONTACT_FORCE, PLACE_TIMEOUT, "다짐판 대기",
                                       ori=LV.PLATE_ORI, stiff_y=LV.PLATE_SOFT_Y)
            if hit is None or hit > want + LV.PLATE_HIGH_WHOLE:
                log.warn(f"  {name}: " + (f"예상보다 {hit - want:.1f} mm 위에서 닿음 (경계석에 걸친 듯)" if hit is not None else f"땅에 안 닿음 ({why})") + " -> 두드리지 않음")
                move(x, y, top, 30, DOWN_ACC, ori=LV.PLATE_ORI)
                return
            peak, hits, overs, ok = tap(x, y, hit, hit - LV.TAP_WHOLE)
            out["ok"] = ok
            log.info(f"  {name}: X {x:.1f}, Y {y:.1f}, 닿은 높이 예상보다 {hit - want:+.1f} mm, {hits}번 두드림, 최대 {peak:.0f} N"
                     + (f", {LV.TAP_ABORT:.0f} N 을 {overs}번 넘음" if overs else ""))
            move(x, y, top, 30, DOWN_ACC, ori=LV.PLATE_ORI)
            if not ok:
                raise EdgeAbort(f"닿은 높이까지만 내려가도 {LV.TAP_ABORT:.0f} N 을 넘음")

        class Arm:                                              # plate_cover 가 쓰는 두 가지만
            movel = staticmethod(lambda p, vel, acc: move(*p[:3], vel, acc, ori=tuple(p[3:])))
            current_pos = staticmethod(lambda: list(get_current_posx(ref=DR_BASE)[0])[:6])

        yc, half = y0 - LV.CAM_DY, ecfg["nominal_width_mm"] / 2
        near = {"y": (yc - half, yc + half), "x": tuple(bed["x"]), "walls": tuple(bed["x"])}
        rec = {}
        carry([xs[0], y0, 0.0, *LV.PLATE_ORI])
        try:
            cover(Arm, see, xs, y0, LV.PLATE_ORI, ecfg["zero_tcp_z"], ecfg, near, (0.0, LV.CAM_DY), tamp_at, log, rec, sleep=wait)
        except (EdgeAbort, EyeError) as e:                      # 남은 자리는 안 다짐 -> 합격이 아니므로 HMI 가 물음
            log.warn(f"  {AREA_KO[a]} 다지기를 그만둠: {e}")
        for k in range(1, len(xs) + 1):
            got = [r for r in rec.get("spots", []) if r["spot"] == k]
            prog["tapped"] += len(got) == 2 and all(r.get("ok") for r in got)       # 한쪽이라도 건너뛰면 다 다진 자리가 아님
        carry([xs[0], y0, 0.0, *LV.PLATE_ORI])                  # tamp_ground 와 같은 길로 돌아옴
        return True

    def level_ground(n):
        """05-8: 이 칸과 이어서 놓을 같은 방향 칸들의 땅을 사진으로 보고, 솟거나 파였으면 그 자리만 고름 (빈손일 때만).
        스크래퍼를 한 번 집으면 쓸기 -> 든 채 재기를 만족할 때까지 되풀이하고 한 번만 내려놓음 (12-24 사용자). 안 되면 놓지 않고 사람에게 물음."""
        if not eyes.relevel:
            return
        job, tag = jobs[n], jobs[n]["tag"]
        order = [k for k in CL.put_order(jobs) if jobs[k]["area"] == job["area"]]
        ks = []
        for k in order[order.index(n):]:                        # 가로는 같은 줄, 세로는 이어진 세로
            if prog["done"][k] or jobs[k]["dir"] != job["dir"] or (job["dir"] == "H" and jobs[k]["unit"] != job["unit"]) or len(ks) == 3:
                break
            ks.append(k)
        group = [jobs[k] for k in ks]
        ar = LV.area_of(beds[job["area"]])
        done = [k for k in order if prog["done"][k]]
        started = job["dir"] == "H" and any(jobs[k]["unit"] == job["unit"] for k in done)      # 줄에 이미 놓은 블록이 있으면 75 mm 날이 안 들어감

        def front():
            us = [ar.to_local(np.array([[*(jobs[k].get("at") or (jobs[k]["fx"], jobs[k]["fy"])), 0.0]]))[0][0] + LV.HALF[jobs[k]["dir"]][0] for k in done]
            return max(us, default=0.0)

        def see():
            """작업면 위에서 찍은 땅 지도 (스크래퍼를 들고 있어도 인도는 안 가려짐)."""
            go_travel(*get_current_posx(ref=DR_BASE)[0][:2])
            move(*PL.BEDS[job["area"]]["view"], RACK_VIEW[2], ori=PLACE_ORI)
            wait(0.3)
            eyes.look(None, [jobs[k] for k in done], list(get_current_posx(ref=DR_BASE)[0])[:6])
            return eyes.ground(ar)

        def judge(z):
            got = [LV.check(z, ar, j) for j in group]
            text = ", ".join(f"{j['tag']} {c['off']:+.1f} mm (양 끝 차이 {c['tilt']:.1f}, 자국 {c['hole']:.1f}, 경계석 옆 {c['rim']:.1f})" for j, c in zip(group, got))
            log.info(f"  땅 확인: {text}")
            return got, text

        def again():
            """도구를 돌려놓은 뒤: 놓인 블록을 건드렸는지, 앞 블록이 그대로인지 빈손으로 다시 봄. 반환: 땅 지도."""
            if done:
                look_front(n)
                return eyes.ground(ar)
            return see()

        def spots(over):
            """over 칸들을 다질 다짐판 자리. 안 쓰거나 안 들어가면 []."""
            if not tamp_on or prog["no_tamp"] or started:
                return []
            back = job.get("tamp_rear") if done else beds[job["area"]]["x"][0]
            if back is None:
                log.info("  놓인 블록 뒷면을 사진으로 못 재서 다지지 않음 (쓸기만)")
                return []
            got, wall = LV.tamp_spots(beds[job["area"]], over, back), beds[job["area"]]["x"][1]
            log.info(f"  다짐판 자리: 블록 뒷면 X {back:.1f} ~ 끝 벽 X {wall:.1f} -> " + (", ".join(
                f"X {x:.1f} (블록 쪽 {x - LV.PLATE / 2 - back:.1f}, 벽 쪽 {wall - x - LV.PLATE / 2:.1f} mm)" for x, _ in got) or "판이 안 들어감, 쓸기만"))
            return got

        def tamp(z):
            """메꾼 자리를 다짐. v2 는 남은 곳 전체를 고르므로 다지기도 남은 곳 전체 (패턴 2 마지막 줄은 제 차례에 판이 안 들어가 지금 다져야 함).
            못 다지면 넘어가지 않고 물음 (12-31 사용자 "템핑은 무조건"). HMI 가 없으면 예전처럼 쓸기만으로 계속. 반환: 도구를 썼는지."""
            used = False
            while tamp_on and not started:
                can = spots([jobs[k] for k in order if not prog["done"][k]] if use_hmi else group)
                if can:
                    used = tamp_ground(can, z, ar, job["gravel"]) or used
                    if not prog["no_tamp"]:
                        return used
                    bad = "다짐판을 못 쥐었거나 걸려서 다 다지지 못함"
                elif done and job.get("tamp_rear") is None:
                    bad = "놓인 블록 뒷면을 사진으로 못 재서 다지지 못함"
                else:
                    return used                                 # 판이 안 들어가는 자리 (로그에 남음)
                if not use_hmi or link.ask("INSERT_FAIL", f"{tag}: {bad}. 거치대와 작업면을 확인한 뒤 [재시도](다시 다짐) / [그대로 사용](안 다지고 진행) / [정지]",
                                           ["retry", "use", "stop"]) != "retry":
                    return used
                prog["no_tamp"] = False
                z = again()
                if z is None:
                    return True
            return used

        def patch(cells, most):
            """v2 에 맡겨 고름 (12-29 사용자): 영역은 블록을 안 놓은 곳 전체 (12-30 사용자), 목표 높이는 그곳의 평균. 반환: v2 의 답, 못 하면 None."""
            if z is None:
                return None
            back = front()
            if done and job.get("rear"):                        # 사진으로 잰 앞 블록 뒷면
                back = max(back, float(ar.to_local(np.array([[job["rear"], ar.center[1], 0.0]]))[0][0]))
            region, exclude, goal = LV.patch_area(z, ar, group, back)
            top = eyes.curb_top(ar)                             # 두 카메라 보정이 1 mm 쯤 달라, 높이가 아니라 연석 윗면에서의 깊이로 알림
            if top is None or not 0 <= top - goal <= 20:
                log.warn("  연석 윗면을 못 재서 v2 에 맡기지 못함")
                return None
            go_travel(*get_current_posx(ref=DR_BASE)[0][:2])    # 이동 높이로 올라간 뒤 넘김
            release(45)                                         # v2 는 폭 70~79 mm 면 무엇을 쥔 줄 알고 거절함
            return link.run_patch(job["area"], region, exclude, top - goal, most, cells, LV.row_area(ar, group, back))

        if use_hmi:
            prog["no_tamp"] = False                             # 앞에서 한 번 못 다졌다고 남은 작업 내내 빼지 않음
        owed = False                                            # 메꾸기에 들어왔는데 아직 안 다졌는지
        z, rounds = eyes.ground(ar) if done else see(), 0       # 놓은 블록이 있으면 look_front 가 방금 찍었음
        more = LV.ahead(z, ar, [jobs[k] for k in order[order.index(n) + len(ks):]]) if z is not None and not started else []
        if more:
            log.warn(f"  땅 확인: 마지막 줄 ({', '.join(j['tag'] for j in more)})의 자갈이 솟아 있음 -> 앞쪽이 비어 있는 지금 함께 폄")
            group.extend(more)
        while True:
            why = ""
            got, text = judge(z) if z is not None else ([], "땅 높이를 못 잼")
            if got and not any(c["bad"] for c in (got[:1] if started else got)) and (started or not any(c["dent"] for c in got)):
                if not owed or not tamp_on or started:
                    return
                owed = False                                    # 손으로 고른 뒤 [재시도]: 고른 자리도 다지고 다시 봄
                if tamp(z):
                    z = again()
                    continue
                return
            if got and not started:                             # 만족할 때까지: 쓸고, 든 채 재고, 다음 쓸기를 다시 정함
                log.warn(f"  {tag}: 땅이 고르지 않음 -> 그 자리만 다시 평탄화")
                rng, dig, best, stuck, count = np.random.default_rng(0), prog["dig"], LV.score(got), 0, 0
                owed, can, used = True, spots(group), False                      # 다질 수 있으면 쓸기는 합격까지만, 많아야 SWEEPS 번 (12-24 사용자)
                rounds += 1
                cells = f"{'·'.join(str(k + 1) for k in ks)}번 칸"
                most = LV.SWEEPS if can else LV.TRIES
                done_v2 = patch(cells, LV.TRIES)                # 12-30: 남은 곳 전체라 3번으로는 모자람. v2 는 합격하면 먼저 끝냄
                if done_v2:
                    ensure_tcp("메꾸기 뒤")
                    count, z = done_v2.get("strokes") or 0, see()
                    got, text = judge(z) if z is not None else ([], "땅 높이를 못 잼")
                    why = "" if got else "메꾼 뒤 땅 높이를 못 잼"
                    if done_v2.get("why") == "worse" and any(c["bad"] for c in got):       # 12-30: 되풀이하지 않고 사람에게 물음
                        why = "쓸수록 나빠져 메꾸기를 멈춤"
                    if got and count == 0 and not any(c["bad"] for c in got):      # 12-30 사용자 "v2방식대로": v2 가 합격이라 하면 작은 자국은 직접 쓸지 않고 놓음
                        log.info(f"  {tag}: v2 기준 합격 -> 쓸지 않음" + (" (작은 자국은 남음)" if any(c["dent"] for c in got) else ""))
                elif use_hmi:                                   # 12-31 사용자 "예비쓸기는 하지마": v2 가 못 하면 옛 방식으로 직접 쓸지 않고 사람에게 물음
                    why = "v2 가 메꾸기를 못 함"
                while not done_v2 and not why and count < most and stuck < LV.STUCK and LV.score(got) > 0:
                    link.action(f"{n + 1}번 칸 ({tag}): 다시 평탄화, 쓸 길 계산 ({count}번 쓸었음)")
                    link.think(cells, count, most)
                    try:
                        act, _ = LV.plan(z, ar, group, front(), rng, dig)
                    finally:
                        link.think(None)
                    if act is None:
                        log.info(f"  더 나아질 쓸기가 없음 ({count}번 쓸었음)")
                        break
                    if not prog["tool"]:
                        take_tool()
                    count += 1
                    link.action(f"{n + 1}번 칸 ({tag}): 다시 평탄화 {count}번째 쓸기")
                    log.info(f"  쓸기 {count}: u {act[0]:.0f}->{act[2]:.0f}, v {act[1]:.0f}->{act[3]:.0f}, 날 각도 {act[4]:.0f}°, 날 높이 {act[5]:.1f} (파는 깊이 {dig:.1f} 로 봄)")
                    if not stroke(act, ar):
                        why = "쓸다가 힘이 걸려 멈춤"
                        break
                    was, z = z, see()
                    if z is None:
                        why = "스크래퍼를 든 채 땅 높이를 못 잼"
                        break
                    dig = prog["dig"] = LV.learn(was, z, act, front(), dig)
                    got, text = judge(z)
                    now = LV.score(got)
                    log.info(f"  쓸기 {count} 뒤: 모자란 정도 {best:.1f} -> {now:.1f}, 실제로 판 깊이 {dig:.1f} mm 로 맞춤")
                    stuck = 0 if now < best - 0.3 else stuck + 1
                    best = min(best, now)
                    if can and not any(c["bad"] or c["dent"] for c in got):
                        break
                    if stuck and not any(c["bad"] for c in got):        # 12-24 실제 9번: +2.2 로 합격인데 더 쓸다가 +3.0 으로 망침
                        log.info(f"  더 쓸어도 안 나아지고 이미 합격 기준 안 -> 그만 쓸기 ({count}번 쓸었음)")
                        break
                if prog["tool"]:
                    put_tool()
                    used = True
                if not why and got:                             # 12-31 사용자 "템핑은 무조건": 쓸지 않았거나 조금 낮아도 다짐
                    owed = False
                    used = tamp(z) or used
                if used:
                    z = again()
                    got, text = judge(z) if z is not None else ([], "땅 높이를 못 잼")
                if not why and got and not any(c["bad"] for c in got):
                    log.info(f"  {tag}: 다시 평탄화 {count}번 뒤 합격" + (" (작은 자국은 남음)" if any(c["dent"] for c in got) else ""))
                    return
                if can and not why and got and rounds < LV.ROUNDS and not prog["no_tamp"]:
                    log.info(f"  아직 고르지 않음 -> 쓸기와 다지기를 한 번 더 ({rounds + 1}/{LV.ROUNDS})")
                    continue
            mL = LV.amount(z, ar, group) if z is not None else 0.0
            if not why and got and max(c["rim"] for c in got) > LV.RIM_MAX:
                why = f"경계석 쪽에 돌이 {max(c['rim'] for c in got):.1f} mm 쌓임"
            why = f"{why or '땅이 고르지 않음'}: {text}. 자갈이 {abs(mL):.0f} mL " + ("모자람" if mL > 0 else "남음")
            if started:
                why += ". 줄에 이미 놓인 블록이 있어 스크래퍼가 안 들어감"
            choice = link.ask("INSERT_FAIL", f"{tag}: {why}. 손으로 고른 뒤 [재시도](다시 잼) / [그대로 사용](이대로 놓음) / [정지]", ["retry", "use", "stop"])
            if choice == "use":
                log.warn(f"  {tag}: 작업자 확인: 이 땅에 그대로 놓음")
                return
            if choice != "retry":                               # HMI 없음(NullLink)
                raise StopJob("땅이 고르지 않음")
            z, rounds = again(), 0

    # 진행 상황 (이어서 하기용). 정지해도 노드가 살아 있는 동안 유지됨
    prog["done"] = [False] * len(jobs)   # 칸마다 끝났는지
    prog["cur"] = None                   # 하던 칸 (0부터), 없으면 None
    prog["step"] = None                  # 하던 칸의 단계: "pick" | "place" | "push"
    prog["landed"] = None                # 하던 칸 블록이 실제로 놓인 Z (밀기 다시 할 때)
    prog["placed"] = None                # 하던 칸 블록을 실제로 놓은 (X, Y) (다시 놓기로 옮겼을 수 있음)
    prog["measured"] = False             # 적재대를 한 번이라도 다 쟀는지
    prog["swept"] = False                # ② 쓸기를 끝내고 다지기 전인지 (이어서 할 때 다지기부터)
    prog["tapped"] = 0
    prog["flat_done"] = False            # ② 평탄화를 끝냈는지 (이어서 할 때 건너뜀)
    prog["dig"] = LV.DIG                 # 스크래퍼 날이 제 높이보다 더 파는 깊이 (쓸 때마다 다시 맞춤)
    prog["tool"] = False                 # 쥔 도구: True 스크래퍼, "tamp" 다짐판 (쓰다가 정지하면 이어서 할 때 먼저 돌려놓음)
    prog["no_tamp"] = False              # 다짐판을 못 쥐었거나 걸려서 이번에는 안 다짐
    prog["inspected"] = False            # ④ 단차 검사를 끝냈는지
    results = {}                         # 칸 번호 -> (tag, 잡은 적재대 칸, X접촉, Y접촉, Y밀기 여부)
    prog["from_file"] = None             # 12-29 chan (P-4): 파일에서 불러온 끝난 칸 (인도 사진과 비교 전), 없으면 None

    def keep(finished=False):
        """12-29 chan (P-4): 진행 기록 파일 갱신. 실패해도 작업은 계속."""
        try:
            save_progress(PROGRESS_FILE, cur_area[0], cur_area[1], prog["done"], finished=finished,
                          holding=bool(prog["holding"]), tool=bool(prog["tool"]), cur=prog["cur"])
        except OSError as e:
            log.warn(f"진행 기록 파일을 못 씀 ({PROGRESS_FILE}): {e}")

    def restore():
        """12-29 chan (P-4): [시작] 때 한 번. 노드를 다시 켠 뒤 처음이고 아직 하나도 안 놓았으면 파일에서 끝난 칸을 불러옴."""
        if any(prog["done"]) or prog["cur"] is not None or prog["holding"]:
            return
        d, why = load_progress(PROGRESS_FILE, cur_area[0], cur_area[1], len(jobs))
        if d is None:
            log.info(f"진행 기록: {why}")
            return
        prog["done"] = list(d["done"])
        prog["from_file"] = list(d["done"])
        for k, ok in enumerate(d["done"]):
            if ok:
                link.cell(k, CELL_DONE, "")
        n = sum(d["done"])
        log.warn(f"진행 기록 불러옴 ({d.get('ts')}): {n} / {len(jobs)}개 끝남 → 인도를 찍어 기록과 비교한 뒤 이어서 놓음")
        link.action(f"지난 진행 {n}개 불러옴 ({d.get('ts')}). 인도 사진과 비교 후 이어서")
        if d.get("holding") or d.get("tool"):
            log.warn("기록상 블록이나 공구를 쥔 채 꺼졌음: 그리퍼를 확인하세요 (공구는 그리퍼 폭으로 다시 확인함)")

    # 12-15 chan (사용자 "정지하고 계획 적용하면 다 초기화"): 정지·완료 뒤 HMI [계획 적용] = 처음부터 다시.
    #   블록을 들고 있거나 밀기 중이면 안 함 (그대로 이어서 하기). 놓인 블록은 작업자가 치운다고 봄
    def can_reset():
        if prog["holding"]:
            return "블록을 들고 있음"
        if prog["tool"]:
            return "스크래퍼나 다짐판을 들고 있음"
        if prog["step"] == "push":
            return "놓은 블록 밀기 전/중"
        return None

    def reset_job():
        area = link.area() or area0
        jobs[:], cur_area[1] = build_jobs(area)
        cur_area[0] = area
        beds.clear()
        prog.update(done=[False] * len(jobs), cur=None, step=None, landed=None, placed=None,
                    measured=False, flat_done=False, swept=False, inspected=False, reset=True, tilt_offs=[], bed=None, picked=None, unit=None)
        results.clear()
        prog["from_file"] = None
        try:
            os.remove(PROGRESS_FILE)                            # 12-29 chan (P-4)
        except FileNotFoundError:
            pass
        except OSError as e:
            log.warn(f"진행 기록 파일을 못 지움: {e}")
        log.info(f"HMI [계획 적용]: 진행 상황 초기화, 처음부터 ({AREA_KO[area]} {len(jobs)}개)")

    link.can_reset, link.on_reset = can_reset, reset_job

    def flat_again():
        """평탄화가 걸려 멈춘 뒤 HMI [재시도] (12-30 사용자): 자세 그대로 곧게 올라가고, 스크래퍼를 쥐고 있으면 받침에 돌려놓음."""
        if LV.HELD_RANGE[0] <= eyes.width() <= LV.HELD_RANGE[1]:
            prog["tool"] = True
            put_tool()
        now = get_current_posx(ref=DR_BASE)[0]
        move(*now[:2], max(now[2], LV.CARRY if now[0] < TRAVEL_FAR_X else TRAVEL_FAR_Z), DOWN_VEL, DOWN_ACC, ori=now[3:6])
        go_travel(*RACK_VIEW[:2])                               # 평탄화는 182 위에서 시작하는데 받침 쪽(먼 쪽)은 140 까지만 올라감. 처음에도 적재대를 본 자리에서 시작함

    link.on_flat_retry = flat_again

    def finish_carry():
        """불량을 버리러 가거나 꺼내 두러 가다 멈췄으면 마저 하고 새로 집음."""
        if prog["junk"]:
            drop_junk()
        if prog["aside"]:
            drop_aside()

    def refill_until(pick, what):
        """집을 블록이 없으면 작업자가 채울 때까지 물어보고 다시 집음."""
        slot = pick()
        while slot is None:
            log.error(f"집을 수 있는 블록이 없음: {rack_text()}")
            # 12-13: 정지만 있던 알람을 [보충 후 재개] / [정지] 로 물어봄. 재개하면 적재대를 다시 재고 이 칸부터 계속
            go_travel(*get_current_posx(ref=DR_BASE)[0][:2])
            choice = link.ask("NO_STOCK", f"집을 수 있는 블록이 없음 ({rack_text()}): {sum(prog['done'])}개 놓음. "
                                          f"불량을 치우고 블록을 채운 뒤 [보충 후 재개]를 누르면 적재대를 다시 재고 이어서 놓습니다",
                              ["refill", "stop"])
            if choice != "refill":                              # HMI 없음(NullLink) 이면 예전처럼 멈춤
                raise StopJob("적재대 빔")
            link.stage(0, "① 적재대 다시 확인 (보충 후 재개)")
            link.stage_done(0)                                  # 재는 것은 집기 함수가 함
            link.stage(2, "③ 블록 설치")
            link.action(f"{what}: 적재대에서 집기")
            slot = pick()
        return slot

    def unit_job(ks):
        """한 번에 놓을 칸들 (세로 1칸, 세로 3칸, 가로 한 줄 3칸) 의 놓을 자리. 칸마다의 값은 jobs 에 그대로 둠."""
        a = jobs[ks[0]]
        pack, many, row = a.get("pack", 1), len(ks) > 1, a["dir"] == "H"
        d = {1: "W", 2: "D" if row else "C", 3: "U" if row else "T"}[len(ks)]
        x = a["x"] + sum(jobs[k]["fx"] for k in ks) / len(ks) - a["fx"]
        if d in "TC":                                           # 붙은 것들의 앞면을 첫 칸의 앞면에 맞춤
            x = a["x"] - W_HALF["W"] + W_HALF[d]
        mid = sum(jobs[k]["fy"] for k in ks) / len(ks) - pack * (CL.PACK_SHIFT if row else CL.PACK_SHIFT_V)      # 인도 폭 가운데
        side = UNIT_SIDE_LAST if a["last"] else UNIT_SIDE
        # 마지막 줄은 끝 경계석과 1~2 mm 뿐이라 예전 높이(경계석 위)에서 놓음
        drop = RELEASE_DZ if a["last"] else COL_DROP if d in "TC" and a["unit"] > 0 else UNIT_DROP
        return dict(a, dir=d, x=x, y=mid + pack * side, side=-pack * side, drop=drop, direct=False,
                    tag=f"{AREA_KO[a['area']]} {'·'.join(str(k + 1) for k in ks)}번 ({'가로' if row else '세로'} {len(ks)}장)" if many else a["tag"])

    def do_unit(ks, resume=False):
        """3장씩 쌓는 방식: 가로 한 줄 3장, 세로 3장(앞뒤로 물음)이나 세로 한 장을 (맨 위에 2장만 남았으면 2장. 남은 칸은 run_job 이 이어서), 경계석 위에서 75 mm 폭을 물고 놓음. 이어서 할 때는 do_cell 과 같음."""
        n = ks[0]
        row = jobs[n]["dir"] == "H"
        link.lock_area()
        prog["cur"], prog["unit"] = n, list(ks)
        what = f"{', '.join(str(k + 1) for k in ks)}번 칸"
        log.info(f"===== {what}: {('가로' if row else '세로') + (f' {len(ks)}장 한 번에' if len(ks) > 1 else ' 한 장')}" + (" (이어서)" if resume else "") + " =====")
        for k in reversed(ks):
            link.cell(k, CELL_DOING, "집기")
        finish_carry()
        if prog["step"] != "push" and not prog["holding"]:
            prog["step"] = "pick"
            look_front(n)
            level_ground(n)
            link.action(f"{what}: 적재대에서 집기")
            last_row = row and all(prog["done"][k] or k in ks for k in range(len(jobs)))
            slot = refill_until(lambda: pick_pile(jobs[n]["dir"], len(ks), last_row), what)
            got = prog["unit"] or [n]
            for k in got:
                results[k] = (jobs[k]["tag"], slot, None, None, False)
            if len(got) < len(ks):
                for k in ks[len(got):]:
                    link.cell(k, CELL_WAIT, "")
                ks, what = got, f"{', '.join(str(k + 1) for k in got)}번 칸"
                log.info(f"  {what}: {len(ks)}장만 집음 -> 먼저 놓고 남은 칸은 이어서")
            if not prog["unit"]:                                # 가로 한 장
                return do_cell(n)
        job = unit_job(ks)
        if prog["step"] != "push":
            prog["step"] = "place"
            link.phase("이동", f"{what}: 놓는 위치로 이동" + (" (들고 있던 블록)" if resume else ""))
            got = drop_in(job)
            jobs[n]["backs"] = job.get("backs", 0)
            if got is None:                                     # 적재대에 돌려놓음: 앞줄을 밀고 처음부터 다시 집음
                prog["step"] = "pick"
                return do_unit(ks)
            jobs[n]["backs"] = 0
            qx, qy = got
            for i, k in enumerate(sorted(ks, key=lambda k: jobs[k]["fy" if row else "fx"])):
                off = (i - (len(ks) - 1) / 2) * WOOD_W
                jobs[k]["at"] = (qx, qy + off) if row else (qx + off, qy)
                jobs[k]["loose"] = not row                      # 세로는 다음 사진에서 벽과의 빈틈을 봄. 가로 3장은 쥔 채 이미 붙임
            prog["placed"], prog["step"] = (qx, qy), "push"     # 여기서 멈춰도 다시 집지 않게 먼저 적음
            pos = get_current_posx(ref=DR_BASE)[0]
            move(pos[0], pos[1], pos[2] + PLACE_CLEAR_DZ, DOWN_VEL, DOWN_ACC)       # 손을 돌리기 전에 블록 위로 빠짐
            resume = False
        prog["wide"] = False
        link.action(f"{what}: 누르기" + (" (다시)" if resume else ""))
        for k in ks:
            j = jobs[k]
            x, y = j["at"]
            if j["tight"] and j["last"]:                        # 패턴 2 마지막 줄: 끝 벽에 걸쳐 있으므로 뒤에서 밀어 넣고 누름
                close_above(j, x, y, True)
                hit = pull_row4(j, x, y, j["tag"])
                if hit is not None:
                    x = hit - TIP_HALF_X - W_HALF[j["dir"]]
                    j["at"] = (x, y)
            press_in(j, x, y, resume and k == n)
        if job["tight"] and not job["last"]:                    # 패턴 2: 줄마다 뒤에서 밀어 붙임
            for k in ks:
                prog["done"][k] = True
            try:
                look_placed(job["area"])
            finally:
                for k in ks:
                    prog["done"][k] = False
            for k in ks:
                x, y = jobs[k]["at"]
                close_above(jobs[k], x, y, True)
                hit = pack(jobs[k], x, y)
                jobs[k]["at"] = (hit - TIP_HALF_X - W_HALF[jobs[k]["dir"]], y)
        for k in ks:
            prog["done"][k] = True
        finish_area(job["area"])
        prog["cur"], prog["step"], prog["landed"], prog["placed"], prog["unit"] = None, None, None, None, None
        for k in ks:
            link.cell(k, CELL_DONE, "")
        keep()                                                  # 12-29 chan (P-4)
        link.force(0.0)

    def finish_area(area):
        """인도의 마지막 블록까지 놓았으면 한 번 더 보고 바로잡음."""
        if all(prog["done"][k] for k, j in enumerate(jobs) if j["area"] == area):
            look_placed(area)
            if align(area):
                look_placed(area)
            while straighten(area):
                look_placed(area)

    def do_cell(n, resume=False):
        """n번째 블록: 집기 -> 놓기 -> 밀기. 이어서 할 때는 들고 있으면 집기를, 놓았으면 놓기까지 건너뜀."""
        job = jobs[n]
        tag, px, py, row4, row_no, cell, d = job["tag"], job["x"], job["y"], job["last"], job["unit"] + 1, job["cell"], job["dir"]
        half, usual_y = W_HALF[d], job["fy"]                    # usual_y: 다 밀렸을 때 블록 가운데 Y

        def front_hit():
            """바로 앞에 놓은 블록(가로끼리면 같은 칸)의 뒷면을 밀던 손끝이 멈춘 X. 모르면 None."""
            ks = [k for k in range(n) if jobs[k]["area"] == job["area"] and jobs[k]["unit"] == job["unit"] - 1]
            ks = [k for k in ks if jobs[k]["cell"] == cell] or ks[:1]
            return results.get(ks[0], (None, None, None))[2] if ks else None

        link.lock_area()                                        # 놓기 시작하면 설치 구역 못 바꿈
        prog["cur"], prog["unit"] = n, None
        log.info(f"===== {tag}: 놓는 위치 ({px:.2f}, {py:.2f})" + (" (이어서)" if resume else "") + " =====")
        link.cell(n, CELL_DOING, "집기")

        grip_up = 0.0
        if d == "V":
            grip_up = grip_depth - V_DEPTH
        elif not old_way:
            grip_up = grip_depth - H_DEPTH
        elif not row4:
            grip_up = TILT_GRIP_UP                              # 1차 1~3줄에서 잡던 깊이 (평소보다 5 mm 위)
        slot = results.get(n, (None, None))[1]
        finish_carry()
        if prog["step"] != "push" and not prog["holding"]:
            prog["step"] = "pick"
            look_front(n)
            level_ground(n)
            px, py = job["x"], job["y"]
            link.action(f"{n + 1}번 칸 ({tag}): 적재대에서 집기")
            slot = refill_until(lambda: pick_pile("H") if triple else pick_block(d, grip_up), f"{n + 1}번 칸 ({tag})")
            log.info(f"{tag}: {slot if triple else f'적재대 {slot}번 칸'}에서 잡음")
            results[n] = (tag, slot, None, None, False)
        elif prog["holding"] and prog["picked"]:                # 집기 확인 중에 멈췄던 블록: 확인부터 다시
            confirm_pick(d)

        if prog["step"] != "push":
            prog["step"] = "place"
            link.phase("이동", f"{n + 1}번 칸 ({tag}): 놓는 위치로 이동"
                       + (" (들고 있던 블록)" if resume else ""))
            away_y = 1 if cell == 3 else -1           # 벽에 걸리면 옮길 Y 방향: 3번은 -Y 벽 쪽이라 +Y, 1·2번은 -Y
            if not old_way:
                got = drop_in(job)
                if got is None:                                 # 적재대에 돌려놓음: 앞줄·옆 블록을 밀고 처음부터 다시 집음
                    prog["step"] = "pick"
                    results.pop(n, None)
                    return do_cell(n)
                qx, qy = got
                job["backs"] = 0
                job["at"] = (qx, qy)
            elif row4:
                prog["landed"], qx, qy = place_one_row4(job, away_y, usual_y)
            elif d == "H" and prog["grip_up"] > 0 and tilt_test:        # 들고 있는 블록을 얕게 잡았을 때만
                hit = front_hit()                               # 앞 블록이 멈춘 자리의 뒷면. 모르면 벽·계산한 자리
                face_x = hit - TIP_HALF_X if hit is not None and row_no > 1 else job["front_x"]
                prog["landed"], qx, qy = place_one_tilt(px, py, away_y, cell, usual_y, row_no, face_x, job["place_z"])
            else:
                prog["landed"], qx, qy = place_one(job, away_y, usual_y)
            prog["placed"] = (qx, qy)
            prog["step"] = "push"
            resume = False                                      # 놓기까지 이어서 했으면 밀기는 평소대로

        link.action(f"{n + 1}번 칸 ({tag}): {'밀기' if old_way else '누르기'}" + (" (다시)" if resume else ""))
        px, py = prog["placed"] or (px, py)                     # 밀기 시작점은 실제로 놓은 자리 기준
        hit_x = hit_y = None
        push_y = False
        if not old_way:
            if job["tight"] and row4:                           # 패턴 2 마지막 줄: 끝 벽에 걸쳐 있으므로 1차처럼 뒤에서 밀어 넣고 누름
                close_above(job, px, py, resume)
                hit_x = pull_row4(job, px, py, tag)
                if hit_x is not None:
                    px = hit_x - TIP_HALF_X - half
            if press_in(job, px, py, resume, None if job["tight"] else grip_up):       # 다시 집어 들었음: 돌려놓고 옆을 정리한 뒤 새로 잰 자리에
                job["backs"], prog["landed"], prog["placed"] = 1, None, None
                if put_back(d):
                    prog["step"] = "pick"
                    results.pop(n, None)
                    return do_cell(n)
                return do_cell(n, resume=True)                  # 못 돌려놓음: 든 채 다시 놓아 봄
            job["loose"] = True                                 # 벽 쪽 밀기는 다음 사진에서 빈틈이 보일 때만 (align)
            if job["tight"] and not row4:                       # 패턴 2: 바로 뒤에서 -X 로 붙이므로 먼저 확인
                prog["done"][n] = True
                try:
                    look_placed(job["area"])
                    align(job["area"])
                finally:
                    prog["done"][n] = False
            px, py = job["at"]
            if job["tight"] and not row4:
                hit_x = pack(job, px, py)
        elif row4:
            # 아래쪽 인도 마지막 줄 3번: 옆 밀기 시작점이 스크래퍼 받침 모서리와 4 mm 남짓 -> 안 함 (12-16). 세로는 폭이 꽉 차서 안 함
            side_y = d == "H" and not (cell == 3 and job["area"] == "lower")
            hit_x, hit_y = push_one_row4(job, px, py, usual_y, prog["landed"], side_y=side_y, resume=resume)
        else:
            force = ROW_PUSH_FORCE
            if force != PUSH_CONTACT_FORCE:
                log.info(f"{tag}: 이 줄은 밀기 접촉 힘 {force:.1f} N (기본 {PUSH_CONTACT_FORCE} N)")
            hit_x, hit_y = push_one(px, py, None, prog["landed"], resume=resume, contact_force=force,
                                    stiffness=ROW_PUSH_STIFFNESS, half=half, end_x=job["end_x"])
            cx = hit_x - TIP_HALF_X - half if hit_x is not None else job["fx"]
            cy = py                                             # 쥔 채 민 뒤의 Y
            if d == "H" and cy > usual_y + PRESS_HIT_Y_TOL:
                log.warn(f"{tag}: 쥔 채 +Y 밀기가 평소보다 멀리(Y {cy:.2f}) 감 -> 평소 자리 Y {usual_y:.2f} 를 누름 (블록 확인 필요)")
                cy = usual_y
            # 12-18 사용자 "1~3번만 가운데만 누르게": 뒤쪽 누르기는 벽에 걸쳐 놓는 4줄만 (전: [cx + PRESS_BACK_DX, cx])
            press_block([cx], cy, tag, prog["landed"],
                        risky=py > usual_y + PRESS_HIT_Y_TOL or prog["landed"] - job["place_z"] > PLACE_HIGH_DZ)
        push_y = old_way and row4 and side_y
        results[n] = (tag, slot, hit_x, hit_y, push_y)
        if old_way and (hit_x is None or (push_y and hit_y is None)):
            log.error(f"{tag}: 벽/블록에 닿지 않은 밀기가 있음 (위 로그 확인)")
            link.action(f"{n + 1}번 칸 ({tag}): 밀기에서 벽/블록에 안 닿음 (로그 확인)")

        prog["done"][n] = True
        if not old_way:
            finish_area(job["area"])
        prog["cur"], prog["step"], prog["landed"], prog["placed"] = None, None, None, None
        link.cell(n, CELL_DONE, "")
        keep()                                                  # 12-29 chan (P-4)
        link.force(0.0)

    def area_need():
        """남은 칸 전체 개수 (12-14: 적재대 4칸 x 6 = 24개라 양쪽 인도도 한 번에 들어감. HMI 필요 개수와 같음)."""
        return prog["done"].count(False)

    def count_placed(areas):
        """재고가 모자라 보일 때 묻기 전에: 인도를 찍어 이미 놓인 블록을 끝난 칸으로 셈 (12-28 실제: 4장 놓고 노드를 다시 켜니 4개 부족하다고 물음).
        평탄화가 남았으면 땅 높이가 바뀌므로 미리 재지 않음."""
        if prog["flat_done"] or not (use_flat and link.step_on(1)):
            for a in areas:
                look_bed(a)

    def next_area_stock(area):
        """다음 인도로 넘어가기 전: 적재대 남은 개수가 그 인도에 놓을 개수보다 적으면 보충을 물어봄."""
        while True:
            have, need = usable(), area_need()
            if have < need:
                count_placed([area])
                need = area_need()
            if have >= need:
                return
            log.warn(f"{AREA_KO[area]}로 넘어감: 적재대 {have}개 < 필요 {need}개 -> HMI 에 물어봄")
            go_travel(*get_current_posx(ref=DR_BASE)[0][:2])
            choice = link.ask("STOCK_SHORT",
                              f"{AREA_KO[area]} 차례: 블록 {need}개가 필요한데 적재대에 {have}개 있습니다. "
                              "로봇이 멈춘 상태에서 블록을 채운 뒤 [보충 후 재측정]을 누르세요",
                              ["remeasure", "partial", "stop"])
            if choice == "partial":
                log.warn("작업자 선택: 있는 만큼 진행")
                return
            link.stage(0, f"① 적재대 다시 확인 ({AREA_KO[area]} 전 보충)")
            count_stock()
            link.stage_done(0, f"적재대 다시 확인: {usable()}개")
            link.stage(2, f"③ 블록 설치 ({AREA_KO[area]})")

    def flatten():
        """② 바닥 평탄화: v2 노드가 쓸고, 우리가 인도 전체를 두드린 뒤 면을 잼 (12-29 사용자).
        모든 자리를 다졌고 고르지 않은 칸이 없으면 바로 넘어가고, 아니면 그대로 쓸지 HMI 에 물음 (12-30 사용자 "합격이면 바로 넘어가게").
        다지다 정지하면 이어서 할 때 다시 쓸지 않고 다지기부터."""
        go_travel(*get_current_posx(ref=DR_BASE)[0][:2])        # 이동 높이로 올라간 뒤 넘김
        link.stage(1, "② 바닥 평탄화")
        while True:
            if not prog["swept"]:
                try:
                    link.run_flat(later=tamp_on)                # 쓸기만의 합격·불합격은 안 따지고 다진 면만 봄 (12-29 사용자)
                    prog["swept"] = True
                finally:
                    ensure_tcp("평탄화 뒤")      # 평탄화가 TCP 를 바꿨다 못 되돌렸어도 설치 전에 GripperDA_v1
            if not tamp_on:
                break
            text, good = tamp_all()
            if good:
                log.info(f"② 다진 뒤 합격 -> 묻지 않고 넘어감: {text}")
                break
            choice = link.ask("FLAT_CHECK", f"평탄화와 다지기가 끝났습니다. 다진 뒤 {text}. "
                              "화면으로 면을 보고 고르세요: [그대로 사용] 블록 설치로 / [재시도] 다시 쓸고 다지기 / [정지]", ["use", "retry", "stop"])
            if choice != "retry":
                break
            prog["swept"] = False
        prog["swept"], prog["flat_done"] = False, True
        link.stage_done(1, "② 바닥 평탄화" + ("와 다지기" if tamp_on else "") + " 완료")

    def tamp_all():
        """설치할 인도마다 전체를 다짐판으로 두드리고 다시 잼. 반환: (다진 뒤 면을 설명하는 글, 모두 합격인지).
        합격: 인도마다 모든 자리를 다졌고, 다진 뒤 높이를 쟀고, 고르지 않은 칸이 없음. 하나라도 모르면 합격이 아님.
        다짐판은 한 번만 집음: 먼저 모든 인도를 빈손으로 찍고, 든 채로 다음 인도로 바로 감 (12-29 사용자)."""
        method, ecfg = LV.plate_method(log)
        ecfg = ecfg if method == "camera" else None
        prog["no_tamp"], out, note, todo, full, good = False, [], {}, {}, set(), set()     # full: 모든 자리를 다진 인도, good: 그리고 다시 재서 고른 인도
        for a in dict.fromkeys(j["area"] for j in jobs):
            ks = [k for k, j in enumerate(jobs) if j["area"] == a]
            beds.pop(a, None)                                   # 쓸면서 땅이 바뀌었음
            look_bed(a)
            if any(prog["done"][k] for k in ks):
                log.warn(f"{AREA_KO[a]}: 놓인 블록이 있어 다지지 않음")
                note[a] = None
                continue
            z, line = eyes.ground(LV.area_of(beds[a])), eyes.side_line(a)
            if z is None:
                note[a] = "땅 높이를 못 재서 다지지 않음"
                continue
            # 기존 방식은 plate_edge.yaml 의 method 가 camera 가 아닐 때 (12-30 사용자가 둘을 보고 정함)
            spots = LV.edge_spots(beds[a], a, ecfg["target_mm"]["end"]) if ecfg else LV.tamp_spots(beds[a], [jobs[k] for k in ks], beds[a]["x"][0])
            log.info(f"{AREA_KO[a]}: 다짐판을 카메라로 경계석에 붙여 자리마다 두 번 다짐 (ycs)" if ecfg else f"{AREA_KO[a]}: 다짐판을 Y {LV.PLATE_Y[a]:.2f} 에 댐 (부분 보수와 같은 자리)")
            if line and spots:                                  # 사진은 확인만 함. 자리는 안 옮김
                gap = [line(x) + LV.CAM_DY - y for x, y in spots]
                text = (
                    "  사진으로 본 가운데와의 차이 " + ", ".join(f"{q:+.1f}" for q in gap) + " mm")
                if max(map(abs, gap)) > LV.PLATE_Y_WARN:                # rclpy 는 같은 줄에서 등급이 바뀌면 오류를 내 작업이 멈춤 (12-30) → 줄을 나눔
                    log.warn(text)
                else:
                    log.info(text)
            todo[a] = (spots, z, jobs[ks[0]]["gravel"])
        total, n = sum(len(t[0]) for t in todo.values()), 0
        for a, (spots, z, gravel) in todo.items():
            if not (tamp_edges(a, spots, z, LV.area_of(beds[a]), ecfg, (n, total)) if ecfg
                    else tamp_ground(spots, z, LV.area_of(beds[a]), gravel, whole=True, count=(n, total))):
                note[a] = "다짐판을 못 쥐어 다지지 않음"
            else:
                note[a] = f"{len(spots)}자리 중 {prog['tapped']}자리 다짐"
                if spots and prog["tapped"] == len(spots):
                    full.add(a)
            n += len(spots)
        if prog["tool"] == "tamp":
            put_plate()
        for a in dict.fromkeys(j["area"] for j in jobs):
            ks = [k for k, j in enumerate(jobs) if j["area"] == a]
            if note[a] is None:
                out.append(f"{AREA_KO[a]}는 놓인 블록이 있어 다지지 않음")
                continue
            if a in todo and "자리 다짐" in note[a]:
                beds.pop(a)                                     # 다져서 내려간 높이로 놓게 다시 잼. 사람이 볼 수 있게 인도 위에 멈춤
                look_bed(a)
            ar = LV.area_of(beds[a])
            z = eyes.ground(ar) if a in todo and "자리 다짐" in note[a] else todo[a][1] if a in todo else None
            if z is not None:
                got = [LV.check(z, ar, jobs[k]) for k in ks]
                bad = [str(i) for i, c in enumerate(got, 1) if c["bad"]]
                if a in full and not bad:
                    good.add(a)
                link.tamped(a, min(c["off"] for c in got), max(c["off"] for c in got), [int(i) for i in bad])
                note[a] += (f", {'불합격' if bad else '합격'}: 칸 높이 설계보다 {min(c['off'] for c in got):+.1f} ~ {max(c['off'] for c in got):+.1f} mm, "
                            + (f"고르지 않은 칸 {', '.join(bad)}번 (놓기 전에 그 자리만 다시 고름)" if bad else "고르지 않은 칸 없음"))
            log.info(f"② 다진 뒤 {AREA_KO[a]}: {note[a]}")
            out.append(f"{AREA_KO[a]} {note[a]}")
        prog["no_tamp"] = False
        return " / ".join(out), good == set(note)

    def run_job(first):
        """처음 시작 또는 이어서 하기. 끝난 칸은 건너뛴다."""
        if triple and first and not prog["holding"] and not prog["tool"] and any(lo < eyes.width() < hi for lo, hi in (HELD["U"], HELD["D"])):
            # 문 채로 노드를 껐다 켜면 무엇을 들었는지 모름: 그대로 올라가 적재대 위에서 떨어뜨리게 됨
            stop_with("GRIP_FAIL", f"그리퍼가 블록을 문 폭({eyes.width():.0f} mm)입니다. 블록을 받치고 HMI 에서 그리퍼를 연 뒤 [시작]")
        check_setup()
        if not first:
            go_travel(*get_current_posx(ref=DR_BASE)[0][:2])    # 멈춘 자리에서 수직으로 먼저 올라감
        if first and not prog["holding"] and not prog["tool"] and os.path.exists(LV.MARK):
            if LV.PLATE_HELD[0] < eyes.width() < LV.PLATE_HELD[1]:
                log.warn("다짐판을 쥔 채 꺼졌음 -> 거치대에 먼저 돌려놓음")
                prog["tool"] = "tamp"
            else:
                os.remove(LV.MARK)
        elif first and not prog["holding"] and LV.HELD_RANGE[0] <= eyes.width() <= LV.HELD_RANGE[1]:
            log.warn("그리퍼가 스크래퍼를 쥔 폭임 -> 받침에 먼저 돌려놓음")
            prog["tool"] = True
        if prog["tool"]:
            put_tool()
        if tamp_only:                                           # 12-16: 다지기만 보기 (적재대·긁기·설치·검사 안 함)
            go_travel(*get_current_posx(ref=DR_BASE)[0][:2])
            link.stage(1, "② 다지기만")
            link.run_tamp()
            link.stage_done(1, "② 다지기 완료")
            return
        if link.flat_only is True:                              # HMI [② 바닥 평탄화만] (12-29)
            if any(prog["done"]) or prog["cur"] is not None or prog["holding"]:
                raise StopJob("이미 놓은 블록이 있어 인도 전체를 평탄화하지 않음")
            flatten()
            return

        # 1) 멈춘 칸이 블록을 들고 있었거나 밀기 중이었으면 그것부터 끝냄
        if prog["cur"] is not None and (prog["holding"] or prog["step"] == "push"):
            link.stage(2, "③ 블록 설치 (멈춘 칸 이어서)")
            (do_unit(prog["unit"], resume=True) if prog["unit"] else do_cell(prog["cur"], resume=True))

        # 2) 적재대 확인: 처음엔 예상 개수로, 이어서 할 때는 누가 채웠을 수 있으니 다시 잼 (최대 높이에서 시작)
        #    놓을 칸이 남아 있을 때만 (설치를 다 끝내고 검사에서 멈췄으면 건너뜀)
        if not all(prog["done"]):
            link.stage(0, "① 적재대 확인" if first else "① 적재대 다시 확인 (이어서 하기)")
            while True:
                count_stock()
                prog["measured"] = True
                have, need = usable(), area_need()
                if have < need:
                    count_placed(dict.fromkeys(j["area"] for j in jobs))
                    need = area_need()
                if have >= need:
                    break
                # 12-13: 부족하면 경고 로그만 남기고 진행하던 것을 HMI 팝업으로 물어보게 바꿈
                log.warn(f"적재대 블록({have}개)이 남은 개수({need}개)보다 적음 -> HMI 에 물어봄")
                go_travel(*get_current_posx(ref=DR_BASE)[0][:2])
                choice = link.ask("STOCK_SHORT",
                                  f"집을 수 있는 블록이 {have}개로 남은 칸 {need}개보다 {need - have}개 부족합니다. "
                                  "있는 만큼 진행하거나, 블록을 보충한 뒤 재측정하세요",
                                  ["partial", "remeasure", "stop"])
                if choice == "partial":
                    log.warn(f"작업자 선택: 있는 만큼 진행 ({have}개 놓고 멈춤)")
                    break
                link.stage(0, "① 적재대 다시 확인 (보충 후)")
            link.stage_done(0, f"적재대 확인 완료: {have}개 (필요 {need}개)")

        # ② 바닥 평탄화: 평탄화 노드(paving_flatten flatten_serve)가 스크래퍼를 집어 긁고 제자리에 놓음
        if not prog["flat_done"] and not (use_flat and link.step_on(1)):            # launch flat:=false -> 건너뜀
            link.stage(1, "② 바닥 평탄화")
            prog["flat_done"] = True
            link.stage_done(1, "② 바닥 평탄화: flat:=false -> 건너뜀")
        if not prog["flat_done"]:
            flatten()

        # 3) 남은 칸. 양쪽 인도면 위쪽을 끝내고 아래쪽으로 넘어갈 때 적재대 개수를 확인
        link.stage(2, "③ 블록 설치")
        if prog.get("from_file"):                               # 12-29 chan (P-4): 불러온 기록이 있으면 놓기 전에 그 인도를 먼저 찍어 비교
            for a in dict.fromkeys(j["area"] for k, j in enumerate(jobs) if prog["from_file"][k]):
                look_bed(a)
        order = CL.put_order(jobs)
        for q, n in enumerate(order):
            if prog["done"][n]:
                continue
            if q > 0 and jobs[n]["area"] != jobs[order[q - 1]]["area"]:
                next_area_stock(jobs[n]["area"])
            look_bed(jobs[n]["area"])
            if not prog["done"][n]:                             # 카메라로 보니 이미 놓여 있으면 건너뜀
                row = [k for k in order if (jobs[k]["area"], jobs[k]["unit"]) == (jobs[n]["area"], jobs[n]["unit"]) and not prog["done"][k]]
                if jobs[n]["dir"] == "V":                       # 이어지는 세로 3칸이 비어 있으면 한 번에 (12-28 사용자)
                    row = [k for k in order[q:q + 3] if (jobs[k]["area"], jobs[k]["dir"]) == (jobs[n]["area"], "V") and not prog["done"][k]]
                    row = row if row == order[q:q + len(row)] else [n]      # 2칸만 비었으면 2칸
                if triple and (jobs[n]["dir"] == "V" or len(row) == 3):
                    do_unit(row)
                else:
                    do_cell(n)
        link.stage_done(2)

        # ④ 단차 검사: 검사 노드(paving_inspect)가 홈으로 간 뒤 칸마다 눌러서 잼. 작업자 선택은 HMI 에서
        go_travel(*get_current_posx(ref=DR_BASE)[0][:2])        # 이동 높이로 올라간 뒤 넘김
        if not prog["inspected"] and not (use_inspect and link.step_on(3)):         # launch inspect:=false -> 건너뜀
            prog["inspected"] = True
            if depth_inspect and link.step_on(3):               # 완료로 표시하지 않음: HMI 가 이어서 요청하면 depth_step 이 잼 (12-28 "하기도 전에 끝났다고 나옴")
                link.action("④ 단차 검사: 블록 설치 뒤에 이어서 잽니다 (안 시작하면 [④ 단차 검사])")
            else:
                link.stage(3, "④ 단차 검사")
                link.stage_done(3, "④ 단차 검사: 꺼져 있어 건너뜀")
        if not prog["inspected"]:
            link.stage(3, "④ 단차 검사")
            summary = link.run_inspect()
            prog["inspected"] = True
            link.stage_done(3, f"④ 단차 검사 완료: {summary}" if summary else "④ 단차 검사 완료")
            go_travel(*get_current_posx(ref=DR_BASE)[0][:2])

    def resume_point():
        """HMI 안내: '이어서: <단계> n번 칸부터'."""
        if prog["cur"] is not None:
            return {"stage": 2, "cell": prog["cur"] + 1}
        if not prog["measured"]:
            return {"stage": 0, "cell": None}
        if not prog["flat_done"]:
            return {"stage": 1, "cell": None}
        nxt = next((k for k in CL.put_order(jobs) if not prog["done"][k]), None)
        if nxt is not None:
            return {"stage": 2, "cell": nxt + 1}
        return None if prog["inspected"] else {"stage": 3, "cell": None}

    HOME_J = [0.0, 0.0, 90.0, 0.0, 90.0, 0.0]      # 수동 [홈] (검사 노드 home_j 와 같음)

    def both_view(di, code):
        """12-30 chan (사용자 "양쪽 도로 나오는 시야로"): 두 인도 가운데를 BOTH_VIEW_MM 거리에서 보는 TCP posx (공구 자세는 한 인도 촬영과 같음).
        D435 컬러 세로 화각 약 42° → 520 mm 에서 약 400 mm (두 인도 y -158~189 = 347 mm). 작업 범위 밖이거나 못 구하면 None (그 인도 위에 그대로)."""
        try:
            from paving_inspect.depth_step import view_pose
            from paving_inspect.depth_step_node import Workspace, grid_extent, scene
            eu, ev = di.insp["area"].get("size_uv") or grid_extent(di.insp["layout"])
            mid = np.mean([scene(di.insp, a, [], code, di.cfg["layout"])[1].to_base(eu / 2, ev / 2) for a in ("upper", "lower")], 0)
            v = di.cfg["view"]
            p = view_pose([*mid, di.cfg["surface"]["expected_top_z"]], float(v.get("both_distance_mm", BOTH_VIEW_MM)), v["tool_orient"], di.hand_eye)
            why = Workspace(**{k: tuple(q) if isinstance(q, list) else q for k, q in di.insp["workspace"].items()}).check(p)
            if why:
                log.warning(f"[단차] 양쪽 보는 자리가 작업 범위 밖 ({why}) → 이 인도 위에서 끝냄")
                return None
            return p
        except Exception as e:                                  # noqa: BLE001  못 가도 검사 결과는 그대로
            log.warning(f"[단차] 양쪽 보는 자리 계산 실패 ({e!r}) → 이 인도 위에서 끝냄")
            return None

    def depth_step(area, code, tol, off):
        """HMI [④ 단차 검사]: 위로 → 홈 → 인도 위(전체) → 블록 3개씩 4자리 → 판정 → 인도 위에 그대로 (AR 로 결과, 12-29). 블록에 닿지 않고 그리퍼는 안 씀.
        paving_inspect 의 depth_step 을 따로 켜지 않아도 되고, 두 프로그램이 로봇을 같이 움직일 일이 없음 (12-28)."""
        try:
            from paving_inspect.depth_hmi import DepthInspect
            if prog["holding"] or prog["tool"]:
                raise StopJob("블록이나 공구를 들고 있음. [시작]으로 이어서 끝낸 뒤 검사하세요")
            link.stage(3, f"④ 단차 검사 ({AREA_KO[area]})")
            ensure_tcp("단차 검사")
            di = DepthInspect(eyes.g2c)
            pose, vel, acc, settle = di.view(area, code)
            eyes.depth_shots(1, 0.0)                            # 카메라가 안 되면 움직이기 전에 멈춤
            go_travel(*get_current_posx(ref=DR_BASE)[0][:2])
            link.checkpoint()
            movej(HOME_J, vel=60, acc=60)
            move(*pose[:3], vel, acc, ori=pose[3:])
            wait(settle)

            def shots():
                before = list(get_current_posx(ref=DR_BASE)[0])[:6]
                depths, K = eyes.depth_shots(*di.frames)
                after = list(get_current_posx(ref=DR_BASE)[0])[:6]
                link.checkpoint()
                return depths, K, before, after
            depths, K, before, after = shots()
            placed = link.inspect_placed(off) or ()
            if di.per_cell:
                for n, p in di.start(area, code, tol, depths, K, before, after):
                    link.inspect_at(n)
                    move(*p[:3], vel, acc, ori=p[3:])           # 전체 사진과 같은 높이로 옆으로만
                    wait(di.cfg["cells"]["settle_s"])
                    d, _, b, a = shots()
                    di.add(n, d, b, a)
                out = di.finish(placed)
            else:
                out = di.measure(area, code, tol, depths, K, before, after, placed)
            for line in out["lines"]:
                log.info(f"[단차] {line}")
            link.inspect_result(out, off)
            link.checkpoint()
            both = both_view(di, code) if off else None         # 12-30 사용자 "양쪽 도로 나오는 시야로 가게해서 띄워주는게": 양쪽 중 뒤 인도(번호가 이어짐)면
            if both is not None:                                #   두 인도가 다 보이는 자리로 가서 끝냄 (AR 에 양쪽 결과)
                move(*both[:3], vel, acc, ori=both[3:], tol=20.0)      # 보기만 하는 자리. 12-30 13:48, 13:50 실제: 특이 자세 근처라 5 mm 앞에서 끝나 검사가 다 됐는데도 알람이 났음
                wait(settle)
            elif di.per_cell:                                   # 인도 전체가 보이는 자리에서 기다림
                move(*pose[:3], vel, acc, ori=pose[3:])
            # 12-29 사용자 "원점복귀 지우고 거기서 검사 완료 띄우고 AR 에 단차 이격이랑 2D 3D 결과": [확인] 기다림·원점 복귀 없이
            #   인도 전체가 보이는 자리에 그대로 둠 → 바로 완료 (완료 팝업이 원점 복귀 뒤에야 뜨던 것도 같이 해결)
            link.stage_done(3, f"④ 단차 검사 끝: {out['summary']}")
            link.inspect_done()
        except Exception as e:
            link.inspect_done(str(e))
            raise

    def manual(what):
        """HMI 수동 조작 (대기·정지·완료 상태에서 serve_controls 가 부름)."""
        if what[0] == "inspect":
            depth_step(*what[1:])
        elif isinstance(what, tuple) and what[0] == "move_joint":
            # HMI 관절 조작 창 (2026-12-14, chan): 그 자세로 movej. 범위는 두산 한계 - 2.5° 로 한 번 더 자름
            lim = [357.5, 92.5, 132.5, 357.5, 132.5, 357.5]   # protocol.JOG_LIMIT_DEG 와 같음
            movej([max(-l, min(l, float(x))) for x, l in zip(what[1], lim)], vel=20, acc=20)
        elif isinstance(what, tuple) and what[0] == "move_line":
            # 12-29 chan (HMI 직교 이동): 자세는 그대로, 목표는 protocol.JOG_LINE_BOX 안으로 잘라서 movel
            cur = list(get_current_posx(ref=DR_BASE)[0])[:6]
            x, y, z, cut = clip_line_target(cur, what[1])
            if cut:
                log.warn(f"[수동] 직교 이동 목표를 작업 범위로 자름 → X {x:.1f} Y {y:.1f} Z {z:.1f}")
            movel(posx(x, y, z, *cur[3:6]), vel=JOG_LINE_VEL, acc=JOG_LINE_VEL * 2,
                  ref=DR_BASE, mod=DR_MV_MOD_ABS)
        elif what == "home":
            go_travel(*get_current_posx(ref=DR_BASE)[0][:2])    # 수직으로 먼저 올라감
            movej(HOME_J, vel=60, acc=60)
        elif what == "gripper_open":
            release(OPEN["H"])
        elif what == "gripper_close":
            grip()
        elif what == "stock_measure":
            link.stage(0, "① 적재대 측정 (수동)")
            check_setup()
            count_stock()
            link.stage_done(0, f"적재대 측정 끝: {rack_text()}")

    first = True
    try:
        if wait_hmi:
            log.info("HMI [시작]을 기다리는 중 ...")
        while True:
            link.wait_start(manual)
            link.update(resume=None)
            if prog.pop("reset", False):            # 12-15 chan: [계획 적용] 초기화 뒤 = 처음 시작과 같음
                first = True
            # HMI 에서 설치 구역을 바꿨으면 (아직 하나도 안 놓았을 때만) 놓을 칸을 다시 만듦
            area = link.area() or area0
            new, codes = build_jobs(area)
            if (area, codes) != tuple(cur_area) and not any(prog["done"]) and prog["cur"] is None and not prog["holding"]:
                jobs[:] = new
                prog["done"] = [False] * len(jobs)
                cur_area[:] = [area, codes]
                beds.clear()
            log.info(f"설치 구역: {AREA_KO[cur_area[0]]} ({len(jobs)}개)")
            if first:
                restore()                                       # 12-29 chan (P-4)
            try:
                run_job(first)
                if link.flat_only is True:                      # 적재대는 아직 안 쟀으므로 first 는 그대로
                    link.finish(STOPPED, "② 바닥 평탄화 끝. [시작]을 누르면 블록을 놓습니다")
                    continue
                first = False
                if tamp_only:
                    log.info("===== 다지기 끝 =====")
                    link.finish(STOPPED, "다지기 끝. [시작]을 누르면 다시 다집니다")
                    continue
                log.info(f"===== 완료: {sum(prog['done'])} / {len(jobs)}개 =====")
                for n in sorted(results):
                    tag, slot, hx, hy, py_ = results[n]
                    log.info(f"{tag}: {slot if triple else f'{slot}번 칸'}, X접촉={hx}" + (f", Y접촉={hy}" if py_ else ""))
                keep(finished=all(prog["done"]))                # 12-29 chan (P-4): 다 놓았으면 다음에 안 불러옴
                link.finish(DONE, f"완료: {sum(prog['done'])} / {len(jobs)}개 놓음")
                if not (use_hmi and wait_hmi):
                    break
                continue                                        # HMI: [계획 적용]을 다시 누르면 처음부터 할 수 있음
            except (StopJob, Exception) as e:
                if not rclpy.ok():                              # Ctrl+C·launch 종료로 통신이 끊겨서 난 예외 -> 다시 기다리지 않고 끝냄
                    raise KeyboardInterrupt from e
                first = first and not prog["measured"]          # 적재대를 다 쟀으면 다음은 '이어서'
                if link.flat_stuck is True:                     # 평탄화가 쥔 채 멈춤 (12-30): 다음 [시작] 때 자세 그대로 올라가 받침에 돌려놓고 이어서 함
                    link.flat_stuck = False
                    if not prog["holding"] and not prog["tool"] and LV.HELD_RANGE[0] <= eyes.width() <= LV.HELD_RANGE[1]:
                        prog["tool"] = True
                if isinstance(e, EyeError):
                    log.error(f"{e}")
                    link.alarm("TARGET_INVALID", f"{e}. [정지] -> [시작]으로 이어서 하기")
                elif not isinstance(e, StopJob):
                    log.error(f"작업 중 오류: {e}")
                    link.alarm("ROBOT_ERROR", f"작업 중 오류: {e}. 원인 확인 후 [정지] -> [시작]으로 이어서 하기")
                state = ("블록 들고 있음" if prog["holding"] else
                         "놓은 뒤 밀기 전/중" if prog["step"] == "push" else "")
                log.warn(f"작업 멈춤: {e} ({sum(prog['done'])} / {len(jobs)}개 놓음"
                         + (f", {prog['cur'] + 1}번 칸 {state}" if state else "") + ")")
                if prog["cur"] is not None and not state:
                    for k in prog["unit"] or [prog["cur"]]:
                        link.cell(k, CELL_WAIT, "")             # 집기 전에 멈춘 칸은 처음부터 다시
                    prog["cur"], prog["step"], prog["unit"] = None, None, None
                link.finish(STOPPED, f"{e}: {sum(prog['done'])} / {len(jobs)}개 놓고 멈춤"
                            + (f" ({prog['cur'] + 1}번 칸 {state})" if state else "")
                            + ". [시작]을 누르면 이어서 합니다")
                link.update(resume=resume_point())
                keep()                                          # 12-29 chan (P-4)
                if not (use_hmi and wait_hmi):
                    break
                log.info("HMI [시작]을 누르면 이어서 합니다 (끝내려면 Ctrl+C)")

    except KeyboardInterrupt:
        log.info("Program Stopped")
    finally:
        try:
            if use_hmi and wait_hmi and rclpy.ok():     # Ctrl+C 한 번(HMI 창 닫기 포함)이면 바로 끝남
                log.info("끝. HMI 에 결과를 계속 보여 줌 (Ctrl+C 로 종료)")
                while True:                         # 완료 뒤에도 수동 조작(홈·그리퍼·재고 측정)은 받음
                    link.serve_controls(manual)
                    time.sleep(0.2)
        except KeyboardInterrupt:
            pass
        link.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()
