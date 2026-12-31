"""HMI ↔ 작업 노드 사이의 약속 (토픽 이름, 상태 코드, 메시지 형식).

두 노드는 std_msgs/String 에 JSON 을 담아 주고받는다 (커스텀 msg 빌드 없이 바로 사용).
HMI 는 화면만 담당하고, 실제 로봇 노드든 가상 검증 노드(task_sim)든 이 약속만 지키면 된다.

/paving/cmd  (HMI → 작업)
  {"cmd": "plan", "area": "upper"|"lower"|"both", "rows": 3, "cols": 4, "pattern": "grid",
   "passes": 4, "flat_force": 20.0, "tol": 1.0,        시공 계획 (flat_force 는 고정값, 화면에 없음)
   "flat_mode": "fast"|"precise"}                        평탄화 모드 (12-15, 없으면 fast). precise 는 passes 를 안 씀
   12-23 chan (2차, 시공 계획 창 plan_editor.py) 추가 키:
   "pattern": "1"|"3"|"custom"                        첫 인도의 패턴 (1=B, 3=D, jhk patterns.md)
   "patterns": {"upper": {"id", "code"}, "lower": ...}   인도별 패턴. code = V(세로 1장)·HHH(가로 3장) 문자열, 12장
   "blocks": {"upper": [{"x","y","angle","dir","order"}]} 인도 경계 기준 계획 자리 (BASE mm·도). 놓기 직전 깊이로 다시 맞춤
   "steps": [bool x4]                                    ①~④ 공정을 할지 (끈 단계는 건너뜀)
   rows x cols 는 4 x 3 (= 12장) 고정, 기존 칸 그림·검사 번호 호환용
  {"cmd": "run_stage", "stage": 0~3}                    12-23 chan: 공정 하나만 실행 (계획 적용 뒤, 대기·정지·완료 상태)
  {"cmd": "calibrate"}                                   기준 높이 측정 (바닥 Z, 블록 두께)
  {"cmd": "start" | "pause" | "resume" | "stop" | "estop" | "reset"}
  {"cmd": "action", "name": "<ACTIONS 의 키>"}           알람에 대한 선택
  {"cmd": "control", "command": "home"|"gripper_open"|"gripper_close"|"stock_measure"|"set_speed", "value": %}
                                                         수동·속도 (stock_measure: 재고 측정 노드가 없을 때 작업 노드가 직접 잼)
  {"cmd": "heartbeat"}                                   HMI 연결 신호 (1초마다, 끊기면 작업 노드 일시정지 E14)
  {"cmd": "robot_error", "msg": "..."}                    두산 오류 level 3 (E08, /dsr01/error)
  {"cmd": "robot_disconnected"}                          두산 연결 끊김 (E09, /dsr01/robot_disconnection)
  {"cmd": "guard_stop", "msg": "..."}                    UI 안전 감시가 로봇을 멈춤 → 작업 노드는 알람 GUARD_STOP
  {"cmd": "robot_fault", "msg": "..."}                   두산 안전 정지 감지 → 작업 노드는 알람 ROBOT_FAULT

/paving/status (작업 → HMI, 10 Hz)
  {
    "state": STATE, "stage": 0~3 또는 -1, "stage_st": [S_*] x4, "action": "현재 동작 설명",
    "calib": {"floor_z": mm, "block_t": mm} 또는 null,
    "plan": {"rows", "cols", "pattern", "passes", "flat_force", "tol"} 또는 null,
    "stock": {"rows", "cols", "heights": [mm|null], "counts": [int|null], "current": i, "need": n},
    "flat": {"pass_done", "passes", "progress": 0~1, "tool": "보관"|"집는 중"|"집음"|"반납 중",
             "mode": "fast"|"precise", 정밀 모드만: "phase": "measure"|"plan"|"sweep"|"remeasure"|null,
             "step", "steps" (재기 점 번호/수), "before_sd", "predict_sd", "after_sd" (mm)},
    "place": {"cells": [CELL_*], "current": i, "phase": "집기"...},
    "inspect": {"dz": [mm|null], "judge": [J_*], "current": i},
    "force": N, "force_limit": N(정지선), "force_warn": N(경고선), "height": mm(바닥 기준 툴 높이),
    "alarm": {"id", "code", "msg", "actions": ["retry", ...], "cell": 설치번호|null,
              "value", "limit", "unit"} 또는 null,
    "ok", "fail", "skip", "robot_state",
    "speed_pct": 1~100, "gripper_closed": bool, "plan_result": {"accepted", "msg", "need"} 또는 null,
    "resume": {"stage", "cell"} 또는 null (정지 후 이어서 할 곳),
    "config_error": 문구 또는 null (E13: 설정 파일 오류면 계획·보정·시작을 받지 않음)
  stock 에는 "measured": [bool], "failed": [bool], "measuring": bool 도 있다 (측정 실패 슬롯은 0개로 세지 않음)
  }
"""
import math


CMD_TOPIC = "/paving/cmd"
# 기록용 (2026-12-14, DB 성능 지표). HMI → DB 기록 노드. std_msgs/String JSON
MONITOR_TOPIC = "/paving/robot_monitor"   # 10 Hz: {"force_vec": [Fx,Fy,Fz], "force": 크기, "force_rel": 기준값 뺀 크기,
                                          #  "ext_torque": [6], "jts": [6], "tcp": [x,y,z,rx,ry,rz], "robot_state": 번호,
                                          #  12-31 "joints": [6] °, "jvel": [6] °/s}
MONITOR_JOINT_FRESH = 0.5   # 12-31 chan: robot_monitor 에 싣는 관절 값이 이보다 오래되면 안 실음 [s]
MONITOR_TAKEOVER = 3.0      # 12-31 chan: robot_monitor 관절이 이 시간 안 오면 DB·웹이 /dsr01/joint_states 를 직접 구독 [s]


def joint_source(mon_age, subscribed, takeover=MONITOR_TAKEOVER):
    """12-31 chan: HMI robot_monitor 관절 값 나이 mon_age [s], 지금 joint_states 를 구독 중인지
    → "drop"(구독 끔) | "take"(구독 켬) | None (그대로). DB 기록 노드·웹 백엔드가 같이 씀."""
    if mon_age < takeover:
        return "drop" if subscribed else None
    return None if subscribed else "take"


HMI_LOG_TOPIC = "/paving/hmi_log"         # HMI 로그 한 줄마다: {"level", "text", "user"}
STATUS_TOPIC = "/paving/status"
JOINT_TOPIC = "/dsr01/joint_states"
STOCK_REQ_TOPIC = "/paving/stock_request"   # 관제 → 재고 측정 노드(paving_stock): {"need": N}
STOCK_TOPIC = "/paving/stock_count"         # 재고 측정 노드 → 관제: 기둥별 개수·높이·실패 (transient_local, 1초마다)
ETA_TOPIC = "/paving/eta"                   # 12-30 chan: HMI 가 보여 주는 남은 시간 그대로 → 웹 (transient_local, 1초마다). {"text", "top", "remain", "lo", "hi", "mode"}
STOCK_LINK_TIMEOUT = 3.0                    # 이 시간 동안 소식이 없으면 재고 측정 노드 없음
# 단차 검사 노드(paving_inspect) 와 직접 주고받음. 이름은 paving_inspect/topics.py 와 같게
INSPECT_REQ_TOPIC = "/paving/inspect_request"        # 관제 → 검사: {"cells": [설치번호...] 생략시 전체, "tol": mm}
INSPECT_TOPIC = "/paving/inspect_result"             # 검사 → 관제: 상태 전체 (transient_local, 1초마다)
INSPECT_DECISION_TOPIC = "/paving/inspect_decision"  # 관제 → 검사: {"id": ask id, "cell": 설치번호, "choice": ...}
# 12-28 chan (사용자 "추가 보수 … 팝업창에 추가 보수 버튼 … 2D 3D ar에", "b둘다"): 07 부분 보수 (paving_inspect repair_serve·repair)
REPAIR_REQ_TOPIC = "/paving/repair_request"          # 관제 → 보수: {"cmd": "start", "area", "cell": 인도 안 설치번호, "pattern", "seq"} | {"cmd": "stop"}
REPAIR_TOPIC = "/paving/repair_state"                # 보수 → 관제: {"state", "area", "cell", "gone", "stage", "step", "pushes", "judge", "msg", "ok", "holding", "seq"}
REPAIR_STAGE = {"lift": "블록 빼기", "push": "밀기", "tamp": "다지기", "back": "다시 깔기"}
# 12-28 chan: ④ 깊이 단차 그림 (HMI → 웹, transient_local). HMI 가 작업 노드의 결과 파일(같은 PC)을 읽어 다시 보냄 → 웹 서버는 다른 PC 여도 됨
#   {"seq", "areas": [{"name", "area", "real", "bbox", "boxes": [[번호, [[x, y]×4], 높이|null]], "joints": [{"p0", "p1", "mid", "status", "text"}],
#    "grid": {"w", "h", "step", "x0", "y1", "b64"} (int8 = 높이 mm × 20, -128 = 없음)} | null], "per"}  번호 = HMI 칸 번호, BASE mm
DEPTH_VIEW_TOPIC = "/paving/depth_view"
# 평탄화 v2 높이 지도 (2026-12-14): paving_flatten surface_probe → 관제. 점 하나 잴 때마다 지금까지 잰 점 전체 (transient_local)
#   {"run": 로그 폴더, "tag": "before"|"after"|"", "y": 측정 줄 y, "floor_z", "xs": [잴 x], "pts": [{"x", "z"|null}],
#    "state": "measuring"|"ok"|"user_stop"|"error: ..."}   x·y·z 는 로봇 베이스 mm
FLAT_SURF_TOPIC = "/paving/flat_surface"
# 평탄화 v2 쓸기 계획 (2026-12-14): scraper_pick → 관제 (transient_local)
#   {"run", "state": planned|rejected|sweeping|swept|sweep_failed|done, "T": 기준 높이, "xs",
#    "sweeps": [{"x0": 꽂는 x, "x1": 드는 x, "dir": "-X"|"+X", "z": 날 높이, "label": plan..|finish..}],
#    "predict_z": [점마다 예상 z], "predict_sd", "before"/"after": {"mean","sd","min","max","n"}}
FLAT_PLAN_TOPIC = "/paving/flat_plan"
FLAT_X_NEAR, FLAT_X_FAR = 354.6, 659.4      # 인도 양 끝 벽 x (paving_flatten params: 실측 벽 354.6 · 659.4)
FLAT_TCP_MM = 275.3     # 12-29: 플랜지 → 스크래퍼 날끝 [mm] = v2 와 같음 (paving_flatten.gripper LENGTH 228 + BLADE 47.3). 그 전 281:
                        #   플랜지 → 평탄화 좌표 기준점 [mm] = TCP GripperDA_v1. 12-15 실측: 같은 자세에서 컨트롤러 TCP z 8.19,
                        #   HMI 순기구학 플랜지 z 289.17 (툴 방향 거의 수직 아래) → 약 281 mm.
                        # 12-15: 평탄화를 GripperDA_v1 하나로 통합 (강사님: TCP 왕복은 오류 원인). 평탄화 노드 z(바닥 1.79,
                        #   빠른 모드 8.19 …)는 이 TCP 기준이라 HMI 도 같은 점을 그려야 바닥·모래와 맞는다.
                        #   한때 200(UI 팀 주석 '플랜지 + 200')으로 넣었더니 RG2 손가락 끝(플랜지 + 217)보다 짧아
                        #   스크래퍼 막대가 플랜지 쪽으로 뒤집혀 그려졌음 (사용자 "그리퍼가 뒤집힌 상태로 잡음").
                        #   (그 전 265 = 예전 스크래퍼 날끝, 453.5 = 파트1 FLAT PLATE)
                        # HMI 는 /dsr01/joint_states 관절값 → 순기구학(플랜지) → 툴 z 방향으로 이만큼 = 그리는 점 (12-15)
# 다짐판 다지기 (12-16 chan, 사용자 "슥삭하고 그다음에 탕탕"): ② 평탄화 안, 긁기 뒤. paving_inspect tamp_flat wait_request:=true (신유찬)
#   상태 = paving_inspect/tamp_serve.py 머리말 (state, tool, holding, gripper_closed, phase, area, spot, spots, xs, y, x, press_k/n, done …)
TAMP_STATUS_TOPIC = "/paving/tamp_status"
TAMP_PLATE_OFFSET = 31.2       # 판을 쥔 TCP z − 판 바닥 z (tamp_flat.yaml tamper.plate_offset_mm, 12-15 실측)
TAMP_RACK = (288.17, -214.71, -10.73)   # 거치대에서 쥐는 TCP (tamp_flat.yaml tamper.rack_pose). 상태에 rack_pose 가 오면 그것
TAMP_PLATE = (70.0, 76.0)      # 판 X x Y [mm] (06_tamper.stl)
# 12-16 ④ 롤러 (준혁 jhkzzinzzinmak, paving_inspect config/roller_test.yaml): 받침에 꽂힌 바퀴 바닥, TCP → 바퀴 바닥 (공구 축)
ROLLER_PICK = (508.2, -201.0, 8.0)
ROLLER_WHEEL_FROM_TCP = 35.3
# 12-24 chan: 블록 불량 기록. 불량 판정·버리기 담당 노드 → DB·HMI. 판정할 때마다 한 줄 (doc/block_defect.md)
#   {"slot": 적재대 칸 1~4, "layer": 그 칸 남은 개수(맨 위 층), "judge": "defect"|"ok"|"unknown",
#    "method": "yolo"|"rgb"|..., "score": 0~1 또는 null, "action": "discard"|"skip"|"use"|"", "image": 사진 경로, "msg": 메모}
DEFECT_TOPIC = "/paving/block_defect"
DEFECT_JUDGE = {"defect": "불량", "ok": "정상", "unknown": "재확인"}
DEFECT_ACTION = {"discard": "버림", "skip": "건너뜀", "use": "사용", "": ""}
# 12-28 chan (사용자 "웹페이지 CCTV, LOGI 카메라로 사람이 로봇 근처를 지나가면 HMI 에 전송하고 일시정지, TTS 로 '접근 제한 구역입니다',
#   HMI 에는 알람창으로 '민간인이 작업구역 근처로 들어왔습니다'"): 관제 웹(backend, paving_hmi/cctv.py CctvWorker, YOLOv8n COCO 사람) → HMI(일시정지·알람창·TTS)·DB
CCTV_TOPIC = "/paving/cctv"             # 웹이 처리한 프레임마다 (최대 5 Hz): {"t", "ok": 카메라 됨, "intrude": 구역 안 사람 있음(떨림 걸러짐),
#   "n_zone", "n_all", "persons": [{"box": [x1,y1,x2,y2] 0~1, "conf", "in"}], "zone": [[x,y] 0~1], "fps", "msg"}
# (화면은 토픽이 아니라 관제 웹이 /cctv.mjpg 로 직접 보여 줌)
CCTV_LINK_TIMEOUT = 2.0
CCTV_TTS = "접근 제한 구역입니다."
CCTV_ALARM = "민간인이 작업구역 근처로 들어왔습니다"
INSTALL_TOPIC = "/paving/install_result"             # 설치 → 검사: {"cell_id": 설치번호, "status": PLACED|FAILED|SKIPPED}
INSPECT_LINK_TIMEOUT = 30.0                 # 이 시간 동안 소식이 없으면 검사 노드 없음
#   12-13: 3 s → 30 s. 접촉 측정 이동 중에는 검사 노드가 10 s 가까이 상태를 못 보내 '연결 끊김'이 잘못 떴다

# 힘 경고선 = 정지선 x 이 비율 (넘으면 경고만, 멈추지 않음). 실물에서 조정
FORCE_WARN_RATIO = 0.7
# 힘 모니터 표시선 (2026-12-14, chan): 작업 힘을 6~7 N 으로 조정해서, 모든 단계에서 같은 선으로 보여 준다.
#   HMI 힘 그래프·힘 글자·웹 로봇 칸이 이 값을 쓴다 (작업 노드가 보내는 force_limit·force_warn 은 표시에 안 씀).
#   표시만 바꿈: 로봇을 멈추는 값(작업 노드 접촉 판단 힘, HMI 안전 감시 guard.py 40 N, 두산 한계)은 그대로.
FORCE_WARN_N = 8.0       # 경고 (주황)
FORCE_DANGER_N = 9.0     # 위험 (빨강)

# 작업 상태
IDLE, READY, CALIB, RUNNING, PAUSED, ALARM, STOPPED, DONE, ESTOP = (
    "IDLE", "READY", "CALIB", "RUNNING", "PAUSED", "ALARM", "STOPPED", "DONE", "ESTOP")

STATE_TEXT = {
    IDLE: "대기 (계획·보정 필요)", READY: "준비 완료", CALIB: "기준 측정 중", RUNNING: "자동 시공 중",
    PAUSED: "일시정지", ALARM: "알람", STOPPED: "정지됨", DONE: "시공 완료", ESTOP: "비상정지",
}

# 공정 단계
STAGES = ["적재대 확인", "바닥 평탄화", "블록 설치", "단차 검사"]
S_WAIT, S_DOING, S_DONE, S_ALARM = 0, 1, 2, 3

# 설치 칸 상태
CELL_WAIT, CELL_DOING, CELL_DONE, CELL_FAIL, CELL_SKIP = 0, 1, 2, 3, 4

# 단차 판정
J_NONE, J_PASS, J_FAIL, J_ACCEPT = 0, 1, 2, 3

PLACE_PHASES = ["집기", "이동", "내려놓기", "누르기"]

# 12-23 chan: 2차 패턴 1·3 (jhk B·D) + 사용자 정의. 코드·자리 계산은 pattern.py
PATTERNS = {"1": "패턴 1 (B)", "2": "패턴 2 (1차)", "3": "패턴 3 (D)", "custom": "사용자 정의"}     # 12-24: 2 = 1차 방식 가로 12
PLAN_ROWS, PLAN_COLS = 4, 3                    # 인도 한 곳 12장 (칸 그림 호환)

# 평탄화 모드 (12-15, jhk 3aacb78 scraper_node fast/precise). HMI 계획 칸에서 고름
#   fast    = 고속: 기존 우리 쓸기 (정해진 높이로 passes 회)
#   precise = 정밀: 파트1 평탄화 알고리즘 (높이 재기 → 쓸기 계획 → 쓸기 → 다시 재기). passes 안 씀
FLAT_MAX_PASSES = 50        # 12-29 chan: 평탄화 횟수 = v2 인도 하나 쓸기 한도 1~50 (paving_flatten repair.MAX_LAST). 모드는 없앰
FLAT_DEF_PASSES = 10        # 기본 (v2 repair.LAST)
FLAT_MODES = {"fast": "고속 (기존 쓸기)", "precise": "정밀 (높이 재고 계획)"}
FLAT_PHASES = [("measure", "높이 재기"), ("plan", "쓸기 계획"), ("sweep", "쓸기"), ("remeasure", "다시 재기")]

# 설치 구역 (인도 두 곳). 팀 문서 ApplyPlan.area: UPPER=1, LOWER=2, BOTH=3
AREAS = {"upper": "위쪽 인도", "lower": "아래쪽 인도", "both": "양쪽 인도"}
MAX_ROWS, MAX_COLS, MAX_CELLS = 4, 7, 28       # 인도 한 곳 최대 4줄 x 7칸, 전체 최대 28칸

# 단차 판정 추가 상태 (팀 문서 Cell.inspect_state)
J_MEAS_FAIL, J_NOT_INST = 4, 5                 # 측정 실패 / 미설치 (실패·건너뜀으로 빈 칸)
JUDGE_TEXT = {J_NONE: "-", J_PASS: "합격", J_FAIL: "불합격", J_ACCEPT: "통과(작업자)",
              J_MEAS_FAIL: "측정 실패", J_NOT_INST: "미설치"}

# 알람 선택지 (키 → 버튼 글자)
ACTIONS = {
    "retry": "재시도", "skip": "건너뛰기", "stop": "정지",
    "remeasure": "보충 후 재측정", "repress": "두드려 넣기",
    "replace": "재설치", "accept": "그대로 통과",
    "redo": "재측정", "use": "그대로 사용",
    "home": "확인 (원점으로)",            # 12-29: 단차 검사 결과를 AR 로 본 뒤
    "partial": "있는 만큼 진행",          # 12-13: 적재대 부족 (STOCK_SHORT)
    "refill": "보충 후 재개",             # 12-13: 설치 중 적재대 빔 (NO_STOCK)
}

# 알람 코드 → 팀 예외 목록 번호 (01. 예외·오류 상황 리스트). 확인된 것만 적음
ALARM_E = {                              # 노션 「01. 예외·오류 상황 리스트」 E01–E15
    "PROBE_TIMEOUT": "E01", "NO_STOCK": "E02", "STOCK_SHORT": "E02", "GRIP_FAIL": "E03", "FORCE_OVER": "E04",
    "INSERT_FAIL": "E05", "STEP_FAIL": "E06", "E-STOP": "E07",
    "ROBOT_FAULT": "E08", "ROBOT_ERROR": "E08", "ROBOT_LINK": "E09",
    "TARGET_INVALID": "E10", "PLAN_INVALID": "E11", "CALIB_INVALID": "E12", "CONFIG_INVALID": "E13",
    "HMI_LINK": "E14",
}

# 운전 상태별 안내 문구 (01. HMI 화면 구성 · SR-U07)
STATE_HINT = {
    IDLE: "시공 계획을 입력하고 [계획 적용]을 누르세요",
    READY: "[시작]을 누르면 적재대 확인부터 시작합니다",
    RUNNING: "",
    PAUSED: "[재개]로 이어서 하거나 [정지]하세요",
    ALARM: "알람 패널에서 처리 방법을 고르세요",
    STOPPED: "[시작]을 누르면 끝난 단계·칸을 건너뛰고 이어서 합니다",
    ESTOP: "주변을 확인하고 TP 비상정지를 푼 뒤 [비상정지 해제]를 누르세요",
    DONE: "결과를 확인하세요. 새 작업은 [계획 적용]부터 시작합니다",
    CALIB: "기준 높이를 재는 중입니다",
}

# 수동 조작 (Control: HOME, GRIPPER_OPEN, GRIPPER_CLOSE, SET_SPEED)
MANUAL_STATES = (IDLE, READY, STOPPED, DONE)
HAND_TOPIC = "/onrobot_joint_states"       # RG2 손가락 관절 (paving_flatten stroke_node 의 gripper 파라미터 + _joint_states)
SCRAPER_HELD_MM = 19.6                     # 스크래퍼 손잡이 홈 사이 폭 (paving_flatten stroke_node.HELD)
HAND_EMPTY_MM = 88.0             # 12-31 chan: 그리퍼 폭이 이보다 넓으면 빈 손 (활짝 열림 약 98 mm, 블록·도구를 쥐면 80 mm 아래)
# 관절 조작 창 (2026-12-14): 슬라이더 범위 = 두산 관절 한계 - 2.5° (HMI 안전 감시 정지선 guard.MARGIN_DEG 와 같음) [°]
JOG_LIMIT_DEG = [357.5, 92.5, 132.5, 357.5, 132.5, 357.5]
JOG_VEL = 20.0        # 관절 이동 속도·가속도 [°/s, °/s²] (작업 노드 movej, 다시 HMI 속도 %가 곱해짐)
HEARTBEAT_SEC = 1.0          # HMI → 작업 노드 연결 신호 주기
HEARTBEAT_TIMEOUT = 3.0      # 이 시간 동안 신호가 없으면 작업 노드가 일시정지 (E14)


AREA_KEY = {"위쪽 인도": "upper", "아래쪽 인도": "lower", "위쪽": "upper", "아래쪽": "lower"}   # 노드가 한글로 보낼 때


def plan_areas(plan):
    """계획의 인도 목록. 설치는 로봇에서 먼 위쪽 인도부터."""
    a = (plan or {}).get("area", "upper")
    return ["upper", "lower"] if a == "both" else [a]


def plan_cells(plan):
    return plan["rows"] * plan["cols"] * len(plan_areas(plan)) if plan else 0


def check_plan(plan):
    """계획이 맞는지 확인 (SR-F01). 문제가 없으면 None, 있으면 이유 문구 (E11 PLAN_INVALID)."""
    try:
        r, c = int(plan["rows"]), int(plan["cols"])
        f, t, n = float(plan["flat_force"]), float(plan["tol"]), int(plan["passes"])
    except (KeyError, TypeError, ValueError):
        return "계획 값이 비었거나 숫자가 아닙니다"
    if plan.get("area") not in AREAS:
        return "설치 구역이 올바르지 않습니다"
    if plan.get("pattern") not in PATTERNS:
        return "문양이 올바르지 않습니다"
    if not (1 <= r <= MAX_ROWS and 1 <= c <= MAX_COLS):
        return f"줄·칸이 맵 밖입니다 (인도 한 곳 최대 {MAX_ROWS}줄 x {MAX_COLS}칸)"
    if plan_cells(plan) > MAX_CELLS:
        return f"전체 칸 수가 {MAX_CELLS}칸을 넘습니다"
    if not (1 <= n <= FLAT_MAX_PASSES) or not (0 < f <= 60) or not (0 < t <= 5) or f != f or t != t:
        return "평탄화 횟수·힘 또는 단차 허용값이 범위를 벗어났습니다"
    if plan.get("flat_mode", "fast") not in FLAT_MODES:
        return "평탄화 모드가 올바르지 않습니다 (고속 또는 정밀)"
    # 12-23 chan: 시공 계획 창 추가 키 (없으면 예전 계획으로 봄)
    st = plan.get("steps")
    if st is not None and (not isinstance(st, list) or len(st) != len(STAGES) or not any(st)):
        return "공정 단계는 4개 중 하나 이상 켜야 합니다"
    if plan.get("patterns") is not None:
        from paving_hmi import pattern as PT
        for a in plan_areas(plan):
            p = (plan["patterns"] or {}).get(a) or {}
            code = PT.code_of(p.get("id"), p.get("code", ""))
            if p.get("id") not in PATTERNS:
                return f"{AREAS[a]} 패턴이 올바르지 않습니다"
            why = PT.check(code, a)[1]
            if why:
                return f"{AREAS[a]} 패턴: {why}"
    return None


def install_order(rows, cols, n_areas=1):
    """설치 순서: 위쪽 인도부터. 인도마다 줄 r=0 부터, 줄마다 오른쪽 → 왼쪽.
    12-14 정정: r=0 은 로봇에서 가장 **가까운** 줄 (jhk block_place_stock 1줄 X 415 mm → 2줄 495 → 3줄 575 → 4줄 628).
    화면 번호 (3줄 x 3칸, 아래가 로봇 쪽):  7 8 9 / 4 5 6 / 1 2 3  (가까운 줄 왼쪽이 1, 가운데 2, 오른쪽 3)
    c 가 큰 칸이 화면 왼쪽 (jhk 1번 칸 Y 175 = 로봇 왼쪽). 블록은 로봇 기준 세로 (긴 쪽이 로봇 앞뒤)
    예전 설명("먼 줄부터, 위가 먼 줄")은 실제 로봇과 반대였음. 순서·인덱스 계산은 바뀌지 않았고 그림만 뒤집음.
    칸 번호(인덱스)는 인도 a, 줄 r, 칸 c → a*rows*cols + r*cols + c (c=0 이 화면 왼쪽).
    rokey/hmi_link.py, paving_inspect (hmi_state.install_order, layout.cell_number), 웹 app.js 도 같은 규칙."""
    order = []
    for a in range(n_areas):
        base = a * rows * cols
        for r in range(rows):
            order += [base + r * cols + c for c in range(cols - 1, -1, -1)]
    return order


def plan_order(plan):
    return install_order(plan["rows"], plan["cols"], len(plan_areas(plan))) if plan else []


def plan_blocks(plan):
    """HMI 칸 번호 순서의 블록 자리 [{"x","y","angle","dir","area","no"}] (BASE mm). 패턴이 없거나 틀리면 None.
    12-23 chan (사용자 "패턴마다 HMI에도 반영해야 하는 거 아냐? 배치도처럼, 2D 3D 전부"): 칸 격자 대신 패턴 배치도로 그리려고.
    paving_task 와 같은 규칙: 인도마다 pattern.layout(코드) 를 놓는 순서대로 이어 붙이고, k번째로 놓는 블록 = HMI 칸 plan_order[k].
    no = 놓는 순서 번호 (1부터, 인도 둘이면 이어서)."""
    if not plan:
        return None
    from paving_hmi import pattern as PT
    lay = PT.layout     # 12-23 chan: 화면용은 기울기 없는 HMI 배치 (작업 노드 좌표는 YAW 1.2° 라 줄이 삐뚤어 보임, 사용자 "정렬은 이쁘게")
    pats = plan.get("patterns") or {}
    seq = []
    try:
        for a in plan_areas(plan):
            p = pats.get(a) or {"id": str(plan.get("pattern"))}
            code = PT.code_of(str(p.get("id")), p.get("code", ""))
            if not code:
                return None
            bs = [dict(b, area=a, dir=d) for b, d in zip(lay(code, a), code)]
            # 12-23 chan (사용자 "한쪽으로 치우쳐져 있다 좌우대칭 맞춰"): 같은 줄(같은 X)의 블록 묶음을 인도 가운데(Y)에 맞춤
            half = lambda b: (24.0 if b["dir"] == "H" else 75.0) / 2
            mid = (min(b["y"] - half(b) for b in bs) + max(b["y"] + half(b) for b in bs)) / 2
            rows = {}
            for b in bs:
                rows.setdefault(round(b["x"]), []).append(b)
            for r in rows.values():
                c = (min(b["y"] - half(b) for b in r) + max(b["y"] + half(b) for b in r)) / 2
                for b in r:
                    b["y"] = round(b["y"] + mid - c, 1)
            seq += bs
    except (ValueError, KeyError):
        return None
    order = plan_order(plan)
    if len(seq) != len(order):
        return None
    out = [None] * len(order)
    for k, (i, b) in enumerate(zip(order, seq)):
        out[i] = dict(b, no=k + 1)
    return out


def stage_progress(s, insp=None):
    """공정별 진행도 [%] x4 (① 적재대 ② 평탄화 ③ 설치 ④ 검사). HMI 단계 칸과 웹 단계 칸이 같이 쓴다.
    추가 (2026-12-14, chan): 단계 칸에 퍼센트를 붙이려고. 작업 노드·검사 노드가 이미 보내는 값만 쓴다 (새 토픽 없음).
      ① 잰 기둥 수 / 기둥 수 (stock.measured)
      ② 고속: (끝난 긁기 + 지금 긁기 진행 비율) / 긁기 횟수 (flat.pass_done, flat.progress, flat.passes)
         정밀 (12-15): 단계별 몫 재기 0~30 % (step/steps) · 계획 30~35 · 쓸기 35~85 (계획 쓸기 수 기준) · 다시 재기 85~100
      ③ (완료 + 건너뜀 + 지금 칸의 동작 단계 비율) / 계획 칸 수 (ok, skip, place.phase)
      ④ 검사 노드(/paving/inspect_result)가 있으면: 측정 중 = 지금 재는 칸 번호 기준, 그 뒤 = 결론 난 칸 수
         (검사 노드는 12칸을 다 잰 뒤 판정하므로 측정 중에는 dz 가 비어 있다). 없으면 dz 가 채워진 칸 수.
    끝난 단계(S_DONE)는 100, 시작 안 한 단계는 0. 값은 0~100 정수."""
    st_list = s.get("stage_st") or [S_WAIT] * 4
    out = []
    for i, st in enumerate(st_list[:4]):
        if st == S_DONE:
            out.append(100)
            continue
        p = 0.0
        if st in (S_DOING, S_ALARM) or s.get("stage") == i:
            try:
                p = _stage_ratio(i, s, insp)
            except (KeyError, TypeError, ValueError, ZeroDivisionError):
                p = 0.0
        out.append(int(max(0.0, min(0.99, p)) * 100))      # 끝나기 전에는 100 을 안 보여 줌
    return out


PRECISE_SPAN = {"measure": (0.0, 0.30), "plan": (0.30, 0.35), "sweep": (0.35, 0.85), "remeasure": (0.85, 1.0)}


def precise_ratio(f):
    """정밀 모드 진행 비율 0~1 (12-15). 단계(phase) 안에서는 재기 점 / 쓸기 수로 나눔. 양쪽 인도면 인도 하나 기준."""
    ph = f.get("phase")
    if ph not in PRECISE_SPAN:
        return 1.0 if f.get("after_sd") is not None else 0.0      # 다시 재기까지 끝남 (반납 중) / 아직 시작 전
    a, b = PRECISE_SPAN[ph]
    if ph in ("measure", "remeasure") and f.get("steps"):
        k = (f.get("step") or 0) / f["steps"]
    elif ph == "sweep" and f.get("passes"):
        k = (f.get("pass_done", 0) + (f.get("progress") or 0.0)) / f["passes"]
    else:
        k = 0.0
    return a + (b - a) * max(0.0, min(1.0, k))


def _stage_ratio(i, s, insp):
    if i == 0:
        m = s["stock"].get("measured") or []
        return sum(1 for v in m if v) / len(m)
    if i == 1:
        f = s["flat"]
        # 12-23 chan (사용자 "양쪽 인도면 한쪽 다하면 100% 됐다가 반대쪽 가면 줄어드는 것"): 정밀 모드는 인도마다
        #   재기→계획→쓸기→다시 재기를 0 부터 다시 함 → 지금 인도 순번(k)으로 전체에 맞춤: (k + 이번 인도 비율) / 인도 수.
        #   고속(scraper_node passes = 인도 전체 합, pass_done 누적)과 다지기(tamp_serve progress = 자리 x 인도 전체)는 이미 전체 기준
        areas = plan_areas(s.get("plan"))
        n = len(areas)

        def whole(area, r):
            a = AREA_KEY.get(area, area)
            return (areas.index(a) + min(max(r, 0.0), 1.0)) / n if n > 1 and a in areas else r
        if f.get("mode") == "precise":
            r = whole(f.get("area"), precise_ratio(f))
        else:
            r = (f["pass_done"] + (f.get("progress") or 0.0)) / max(f["passes"], 1)
        t = f.get("tamp") or {}
        # 12-16 chan: 다지기 무조건 (고속·정밀 모두) → 긁기 0~80 %, 다지기 80~100 % (자리 수 기준)
        if t.get("state") in ("running", "done"):
            return 0.8 + 0.2 * float(t.get("progress") or 0.0)
        return 0.8 * min(r, 1.0)
    n = plan_cells(s.get("plan"))
    if i == 2:
        cur = 0.0
        ph = s["place"].get("phase")
        if CELL_DOING in s["place"]["cells"] and ph in PLACE_PHASES:
            cur = PLACE_PHASES.index(ph) / len(PLACE_PHASES)
        return (s["ok"] + s["skip"] + cur) / n
    if insp and insp.get("seq", 0) > 0:
        m = len(insp.get("status") or []) or n
        off = insp.get("no_offset", 0)            # 12-16: 양쪽 인도면 24칸 기준 (아래쪽은 12칸 끝난 데서 이어짐)
        m = max(n, m)
        if insp.get("state") == "measuring":
            order = install_order(insp["rows"], insp["cols"])
            cur = insp.get("current", -1)
            return (off + (order.index(cur) if cur in order else 0)) / m
        return (off + sum(1 for v in insp.get("status") or [] if v)) / m
    return sum(1 for v in s["inspect"]["dz"] if v is not None) / n


# ---- 12-23 chan (리뷰 18): 받은 메시지 모양 확인. JSON 문법만 보면 null·필드 누락·길이 틀림으로 화면 갱신이 죽었음
def _num_or_none(v):
    return v is None or (isinstance(v, (int, float)) and not isinstance(v, bool) and v == v and abs(v) != float("inf"))


def check_status(d):
    """작업 노드 상태. 문제가 없으면 None, 있으면 이유 (그 메시지는 버리고 이전 값을 오래된 값으로 둠)."""
    if not isinstance(d, dict):
        return "dict 아님"
    if not isinstance(d.get("state"), str) or d["state"] not in STATE_TEXT:
        return f"state 모름: {d.get('state')!r}"
    if not isinstance(d.get("action", ""), str):
        return "action 이 글자 아님"
    for k in ("plan", "alarm", "plan_result", "resume"):
        if d.get(k) is not None and not isinstance(d[k], dict):
            return f"{k} 가 dict 아님"
    st = d.get("stage_st")
    if st is not None and not (isinstance(st, list) and len(st) == 4):
        return "stage_st 길이 4 아님"
    plan = d.get("plan")
    if plan:
        try:
            n = plan_cells(plan)
        except (KeyError, TypeError):
            return "plan 에 rows·cols 없음"
        for sec, keys in (("place", ("cells",)), ("inspect", ("dz", "judge"))):
            v = d.get(sec)
            if v is None:
                continue
            if not isinstance(v, dict):
                return f"{sec} 가 dict 아님"
            for k in keys:
                if k in v and not (isinstance(v[k], list) and len(v[k]) == n):
                    return f"{sec}.{k} 길이가 {n} 아님"
        ins = d.get("inspect") or {}
        if any(not _num_or_none(x) for x in ins.get("dz") or []):
            return "inspect.dz 에 숫자 아닌 값"
    r = d.get("resume")
    if r and not (isinstance(r.get("stage"), int) and 0 <= r["stage"] < 4):
        return "resume.stage 범위 밖"
    a = d.get("alarm")
    if a and not (isinstance(a.get("code"), str) and isinstance(a.get("actions", []), list) and "id" in a):
        return "alarm 모양 틀림"
    return None


def check_inspect(d):
    """단차 검사 노드 결과."""
    if not isinstance(d, dict) or not isinstance(d.get("state"), str):
        return "dict·state 없음"
    dz, jd = d.get("dz"), d.get("judge")
    if dz is not None or jd is not None:
        if not (isinstance(dz, list) and isinstance(jd, list) and len(dz) == len(jd)):
            return "dz·judge 길이 다름"
        if any(not _num_or_none(x) for x in dz):
            return "dz 에 숫자 아닌 값"
        rows, cols = d.get("rows"), d.get("cols")
        if not (isinstance(rows, int) and isinstance(cols, int) and rows * cols == len(dz)):
            return "rows·cols 와 dz 길이 다름"
    a = d.get("ask")
    if a is not None and not (isinstance(a, dict) and "id" in a and isinstance(a.get("code"), str)):
        return "ask 모양 틀림"
    return None


def check_cctv(d):
    """12-28 chan: 관제 웹 CCTV 결과. 틀리면 이유 문자열."""
    if not isinstance(d, dict) or not isinstance(d.get("intrude", False), bool):
        return "dict 아님 또는 intrude 가 bool 아님"
    return None


def check_defect(d):
    """블록 불량 기록 한 줄. 틀리면 이유 문자열, 맞으면 None."""
    if not isinstance(d, dict):
        return "dict 아님"
    if d.get("judge") not in DEFECT_JUDGE:
        return f"judge 가 {list(DEFECT_JUDGE)} 중 하나가 아님"
    s = d.get("slot")
    if s is not None and (not isinstance(s, int) or isinstance(s, bool) or not 1 <= s <= 4):
        return "slot 은 1~4"
    sc = d.get("score")
    if sc is not None and (not isinstance(sc, (int, float)) or isinstance(sc, bool) or not math.isfinite(sc)):
        return "score 는 숫자"
    if d.get("action", "") not in DEFECT_ACTION:
        return f"action 이 {list(DEFECT_ACTION)} 중 하나가 아님"
    return None


def defect_text(d):
    """HMI 로그 한 줄."""
    where = f"적재대 {d['slot']}번 칸" if d.get("slot") else "블록"
    layer = f" ({d['layer']}층)" if d.get("layer") is not None else ""
    how = f" · {d['method']}" + (f" {d['score']:.2f}" if isinstance(d.get("score"), (int, float)) else "") if d.get("method") else ""
    act = f" → {DEFECT_ACTION[d.get('action', '')]}" if d.get("action") else ""
    return f"블록 {DEFECT_JUDGE[d['judge']]}: {where}{layer}{how}{act}" + (f" ({d['msg']})" if d.get("msg") else "")


def check_stock(d):
    """재고 측정 노드 결과."""
    if not isinstance(d, dict) or not isinstance(d.get("state", ""), str):
        return "dict 아님"
    return None

# 12-29 chan (사용자 "평탄화 빼고 전부 반영"): 수동 직교(X·Y·Z) 이동. 한 번에 축마다 JOG_LINE_STEP_MAX mm 까지, 자세(RX·RY·RZ)는 그대로.
#   작업 노드가 목표를 JOG_LINE_BOX (BASE mm) 안으로 자름: Z 60 = 놓인 블록 윗면(약 42) 위, X 640 = 4줄 끝(628) 바깥 조금
JOG_LINE_STEP_MAX = 50.0
JOG_LINE_BOX = {"x": (150.0, 640.0), "y": (-450.0, 450.0), "z": (60.0, 450.0)}
JOG_LINE_VEL = 20.0       # [mm/s] (x HMI 속도 % 는 작업 노드 속도 설정을 따름)


def clip_line_target(cur, delta, box=None, step=None):
    """현재 TCP (x, y, z) + delta → (목표 x, y, z, 잘렸는지). delta 는 축마다 ±step 로, 목표는 box 안으로."""
    box, step = box or JOG_LINE_BOX, JOG_LINE_STEP_MAX if step is None else step
    out, cut = [], False
    for c, d, k in zip(cur[:3], delta[:3], "xyz"):
        dd = max(-step, min(step, float(d)))
        lo, hi = box[k]
        t = max(lo, min(hi, float(c) + dd))
        cut = cut or dd != float(d) or abs(t - (float(c) + dd)) > 1e-9
        out.append(t)
    return out[0], out[1], out[2], cut


# 12-23 chan (리뷰 7): 작업 노드(paving_task)가 아직 못 하는 것 → HMI 버튼을 임시로 끔. 구현되면 True 로
CAPS = {
    "move_line": True,        # 12-29 chan: 수동 직교 이동 (control move_line {"delta": [dx, dy, dz] mm}, block_place_stock manual() movel)
    "move_joint": True,       # 수동 관절 조작 (control move_joint). 12-24 chan (사용자 "관절 조작 살려라"): block_place_stock manual() 에 movej 있음
    "run_flat": True,         # ② 평탄화만 (run_stage 1). 12-29 jhk: block_place_stock 이 v2 노드(paving_flatten flatten_serve)에 요청
    "flat_in_start": True,    # [시작] 전체 공정에 평탄화 포함. 12-29 jhk (사용자 "전체 공정 봐야하니까"): paving.launch.py 가 flat:=true 로 켬
    "inspect_in_start": True,   # [시작] 전체 공정에 단차 검사 포함. 12-28 chan: 작업 노드는 ④ 를 건너뛰고 HMI 가 ③ 끝에 이어서 요청 (P-1)
                                # → 계획에 ④ 를 켜도 [시작] 됨 (사용자 "평탄화 빼고 체크했는데 왜 시작 버튼 활성화 안 되냐")
}


# ---------------------------------------------------------------- 3장씩 쌓는 적재대 (12-28 chan, jhk a571eec stack:=triple)
# 작업 노드 stock.piles = [{x, y, angle, layers, lines: [줄별 층수], total, where: rack|road, blocks: [{x, y, angle, defect}]}]
# 사용자 "직관적이게 적재대 하나로 3개 쌓아서 층으로 표시", "3D에는 딴 좌표대로 블록 세워두고"
def main_pile(piles):
    """가장 높은 더미 (2층 이상, 적재대 위). 없으면 None."""
    ps = [p for p in piles or [] if (p.get("layers") or 0) > 1 and p.get("where", "rack") == "rack"]
    return max(ps, key=lambda p: p.get("layers") or 0, default=None)


def pile_lines(p):
    """더미의 줄별 층수 [a, b, c] (모르면 층수로 채움)."""
    ln = list(p.get("lines") or [])
    return ln if ln and all(isinstance(x, int) for x in ln) else [int(p.get("layers") or 0)] * 3


def pile_tops(p):
    """맨 위 블록의 줄 (0, 1, 2) → 불량 여부. 줄 = 더미 가운데에서 폭 방향 (-1, 0, +1) x 블록 폭 (paving_stock.triple._lines)."""
    import math
    t = math.radians(float(p.get("angle") or 0.0))
    vx, vy = -math.sin(t), math.cos(t)
    out = {}
    for b in p.get("blocks") or []:
        v = (b["x"] - p["x"]) * vx + (b["y"] - p["y"]) * vy
        out[max(0, min(2, int(round(v / 24.5)) + 1))] = b.get("defect") is True
    return out


def piles_summary(piles):
    """(층수, 줄별 [..], 더미 장수, 꺼내 둔 판 장수, 꺼내 둔 도로 장수, 불량 수, 모두)."""
    m = main_pile(piles)
    lines = pile_lines(m) if m else []
    stack = int(m.get("total") or sum(lines)) if m else 0
    aside = [p for p in piles or [] if p is not m]
    rack = sum(int(p.get("total") or 0) for p in aside if p.get("where", "rack") == "rack")
    road = sum(int(p.get("total") or 0) for p in aside if p.get("where") == "road")
    bad = sum(1 for p in piles or [] for b in p.get("blocks") or [] if b.get("defect") is True)
    return (max(lines) if lines else 0), lines, stack, rack, road, bad, stack + rack + road


def piles_text(piles):
    layers, lines, stack, rack, road, bad, total = piles_summary(piles)
    parts = [f"적재대 {layers}층 (줄별 {', '.join(map(str, lines))}장)" if lines else "적재대 더미 없음"]
    if rack or road:
        parts.append("꺼내 둔 블록 " + " · ".join(t for t in (f"판 {rack}장" if rack else "", f"도로 {road}장" if road else "") if t))
    if bad:
        parts.append(f"맨 위 불량 {bad}장")
    return ", ".join(parts) + f", 모두 {total}장"


class ToolTrack:
    """12-28 chan (사용자 "블록 포설할때 스크래퍼 집고 정리하고 다시 놓는 예외처리 … 3D 에 반영"):
    작업 노드(block_place_stock)는 쥔 도구를 상태에 안 보냄 → 동작 글자 + 그리퍼 다묾으로 따라감.
      "스크래퍼 집기"/"다짐판 집기" 뒤 그리퍼가 다물면 그 도구를 쥠, "… 돌려놓기" 뒤 그리퍼가 벌어지면 내려놓음.
    update(action, closed) → "scraper" | "tamp" | None."""

    PICK = (("스크래퍼 집기", "scraper"), ("다짐판 집기", "tamp"))
    PUT = ("스크래퍼 돌려놓기", "다짐판 돌려놓기")

    def __init__(self):
        self.held, self.pending, self.returning, self.last, self.opened = None, None, False, None, False

    def update(self, action, closed):
        a = str(action or "")
        if a != self.last:
            self.last = a
            for key, tool in self.PICK:
                if key in a:
                    self.pending, self.opened = tool, False
            if any(k in a for k in self.PUT) and self.held:
                self.returning = True
        if self.pending and not closed:
            self.opened = True
        # 12-30 사용자 "스크래퍼 탬퍼 왜 잡은상태로 시작하냐": 집기 글자가 뜰 때 그리퍼가 이미 다물려 있으면(앞 동작에서 오므린 채)
        #   바로 쥔 것으로 봤음 → 집기 뒤 한 번 벌렸다가 다물어야 쥔 것
        if self.pending and closed and self.opened:
            self.held, self.pending, self.returning = self.pending, None, False
        elif self.returning and not closed:
            self.held, self.returning = None, False
        return self.held


def repair_tool(r):
    """12-28 chan: 07 부분 보수 중에 쥔 도구 (repair_state 단계로): push 밀기 n번째 → 스크래퍼, tamp → 다짐판. 아니면 None."""
    if not r or r.get("state") != "running":
        return None
    st = r.get("stage")
    if st == "push" and (r.get("pushes") or 0) >= 1:
        return "scraper"
    if st == "tamp":
        return "tamp"
    return None
