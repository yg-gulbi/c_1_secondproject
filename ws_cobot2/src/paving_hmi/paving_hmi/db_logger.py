"""보도블럭 시공 DB 기록 노드 (SQLite).

HMI·작업 노드와 독립적으로 토픽만 듣고 기록한다 → 실물/가상 어느 쪽이든 그대로 동작.
  구독: /paving/status (작업 상태), /paving/cmd (작업자 명령), /dsr01/joint_states (관절)
        12-31 (CPU): 관절은 HMI 가 /paving/robot_monitor 에 10 Hz 로 실어 주는 값 (HMI 가 없을 때만 joint_states 직접),
        손목 카메라는 사진을 찍을 때만 구독 (첫 영상에 저장, 5 초 뒤 끔)
        2026-12-14 추가 (성능 지표용으로 진행 로그 전부):
        /paving/robot_monitor (HMI 가 10 Hz 로 읽는 툴 힘·관절 외력·관절 토크 센서·TCP), /paving/hmi_log (HMI 로그),
        /rosout (모든 노드 로그: 작업·평탄화·검사·재고), /paving/flat_status, /paving/inspect_result (검사 결과 전체)

테이블
  runs          시공 1회 (시작·종료 시각, 계획, 보정값, 결과 수)
  events        운행 로그 (상태 변경, 단계, 동작, 알람, 작업자 명령, 통신)
  alarms        알람 이력 (발생·해제 시각, 코드, 내용, 작업자 선택)
  robot_samples 로봇 데이터 주기 저장 (시공 중): 관절 각도 j1~6 [°], 관절 속도 jv1~6 [°/s], 작업 노드 접촉 힘 force_n,
                툴 높이, 상태, 단계 / 2026-12-14 추가: 툴 힘 fx fy fz·크기 tool_force·기준값 뺀 force_rel [N],
                관절 외력 tq1~6 [Nm], 관절 토크 센서 jts1~6 [Nm], TCP x y z [mm] rx ry rz [°], 공정별 진행도 p1~p4 [%],
                두산 로봇 상태 robot_state  (HMI 가 꺼져 있으면 2026-12-14 추가 칸은 비어 있음)
  block_results 칸별 결과 (설치 상태, 단차, 판정)
  block_defects 블록 불량 기록 (2026-12-24): /paving/block_defect 한 줄마다 (적재대 칸·층·판정·방법·점수·조치·사진)
  cycle_times   걸린 시간 (2026-12-14): kind=stage 단계별, kind=cell 칸별 설치 (시작·끝·초) → 사이클 타임 지표
  12-28 chan (사용자 "db에 안 되는 것 추가 / hmi db 열람에도"):
  stock_counts  적재대 재고 측정 1회마다 칸별 개수·높이·측정 성공/실패 (/paving/status 의 stock, 측정이 끝난 순간)
  flat_maps     평탄화 높이 지도 (/paving/flat_surface 가 끝난 상태일 때): 잰 점 전체 JSON·전후 표시·바닥 z
  announcements TTS 음성 안내 (/paving/hmi_log 의 kind=tts): 문장·재생 여부·실패 이유
  flat_runs     ② 평탄화(v2) 인도별 결과 (/paving/flat_result 를 직접 받음, 12-29): 합격·쓴 횟수/한도·처음→마지막 최대 차이·추이·걸린 시간
  flat_measures ② 평탄화 찍을 때마다 (12-29): 인도·쓴 횟수·최대 차이·목표 z·8 mm 지도(목표와 차이 JSON)·인도 자리
  flat_strokes  ② 평탄화 쓸기 한 번마다 (12-29): 몇 번째·BASE 시작→끝·쓸기 전 최대 차이·예상 최대 차이
  inspect_joints ④ 단차 줄눈마다 (12-29): 검사 끝에 깊이 결과 파일(csv=…/depth_*.json)의 joints. 두 칸·판정·단차·최대 차이·원인(높이/기울기)
  task_actions  작업 노드 동작 한 줄마다 (/paving/status 의 action, 12-29): 단계·종류(집기·놓기·재시도 등)·칸·걸린 시간
                ① 3장 묶음 집기 = kind pick 이고 n_cells 3, ①③ 재시도 = retry 1 (걸림 → 옮겨서 다시, 경계석 걸침 → 다시 내림, 다시 집기)
  user_sessions 로그인 세션 (12-29): 누가·역할·로그인→로그아웃·얼마나·끝난 이유 (manual / auto = 자동 로그아웃 / hmi_exit)
  tamp_spots    ② 다지기 자리마다 (/paving/tamp_status 의 done, 12-29): 누르기 전·후 높이·내려앉은 mm·누른 깊이·최대 힘
  eta_results   설치 남은 시간 결과 (/paving/hmi_log 의 kind=eta): 처음 예측·실제·평균 오차·배운 단계 수
  resume_points 정지 후 이어서 할 곳 (/paving/status 의 resume 이 바뀔 때)
  cctv_events   CCTV 접근 (12-28): HMI 가 받은 침입 시작(in)·끝(out), 사람 수, 그때 작업 상태 (/paving/hmi_log kind=cctv)
  repairs       07 부분 보수 1회마다 (12-28 chan, 사용자 "부분 보수 DB 저장도 추가해", /paving/repair_state):
                시작·끝 시각, 인도, 요청 칸, 뺀 칸, 단계 기록(JSON), 밀기 횟수, 마지막 판정, 결과, 다시 깐 칸 합격, 쥔 채 멈춤
                run_id = 그 보수 직전의 시공 (보수는 시공이 끝난 뒤에 하므로)
  stock_photos  재고 측정 사진 (12-29 chan, 사용자 "평탄화 빼고 전부 반영"): 측정이 끝난 순간 손목 카메라 압축 영상 한 장을
                ~/c1_logs/stock_photos/ 에 jpg 로 저장하고 경로·찍힌 시각을 남김 (영상이 3초 넘게 없으면 이유만)
  stage_photos  공정별 사진 (12-30 chan, 사용자 "공정별로 찍어 시작 하는중인 사진 그리고 완료 사진"): ①~④ 마다 시작·하는 중
                (진행도 50% 또는 시작 60초 뒤 먼저 오는 때)·완료 때 손목 카메라 한 장을 ~/c1_logs/stage_photos/ 에 jpg 로
                (영상이 3초 넘게 없으면 이유만). ④ 양쪽이면 인도마다 시작·하는 중·완료
  inspect_rounds 단차 검사 회차별 칸 결과 (검사 끝날 때마다, 재검사 전후 비교용. block_results 는 최종값만)
  events 의 kind (2026-12-14 추가): hmi (HMI 로그), node (모든 노드 로그, message 앞에 [노드 이름]),
                flat (평탄화 상태), inspect (검사 끝 결과 JSON)

파라미터
  db_path     : DB 파일 (기본 ~/ws_cobot_pjt/paving_logs/paving.db)
  sample_hz   : robot_samples 저장 주기 (기본 10 Hz, 2026-12-14: 5 → 10)
예전 DB 파일은 켜질 때 빠진 칸·표를 더한다 (기존 기록은 그대로).
"""
import json
import math
import os
import re
import sqlite3
import time
from datetime import datetime

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import Log
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from paving_hmi import protocol as P

SCHEMA = """
CREATE TABLE IF NOT EXISTS runs (
  id INTEGER PRIMARY KEY AUTOINCREMENT,
  started_at TEXT, ended_at TEXT, result TEXT,
  plan TEXT, calib TEXT, ok INTEGER, fail INTEGER, skip INTEGER, duration_s REAL
);
CREATE TABLE IF NOT EXISTS events (
  id INTEGER PRIMARY KEY AUTOINCREMENT,
  ts TEXT, run_id INTEGER, level TEXT, kind TEXT, message TEXT
);
CREATE TABLE IF NOT EXISTS alarms (
  id INTEGER PRIMARY KEY AUTOINCREMENT,
  run_id INTEGER, raised_at TEXT, cleared_at TEXT, code TEXT, message TEXT, action TEXT, stage TEXT
);
CREATE TABLE IF NOT EXISTS robot_samples (
  id INTEGER PRIMARY KEY AUTOINCREMENT,
  ts TEXT, run_id INTEGER, state TEXT, stage TEXT,
  j1 REAL, j2 REAL, j3 REAL, j4 REAL, j5 REAL, j6 REAL,
  force_n REAL, height_mm REAL
);
CREATE TABLE IF NOT EXISTS block_results (
  run_id INTEGER, cell INTEGER, install_no INTEGER, state TEXT, dz_mm REAL, judge TEXT, updated_at TEXT,
  PRIMARY KEY (run_id, cell)
);
CREATE TABLE IF NOT EXISTS cycle_times (
  id INTEGER PRIMARY KEY AUTOINCREMENT,
  run_id INTEGER, kind TEXT, name TEXT, started_at TEXT, ended_at TEXT, duration_s REAL
);
CREATE TABLE IF NOT EXISTS block_defects (
  id INTEGER PRIMARY KEY AUTOINCREMENT,
  ts TEXT, run_id INTEGER, slot INTEGER, layer INTEGER, judge TEXT, method TEXT, score REAL, action TEXT,
  image TEXT, msg TEXT, raw TEXT
);
CREATE TABLE IF NOT EXISTS stock_photos (
  id INTEGER PRIMARY KEY AUTOINCREMENT,
  ts TEXT, run_id INTEGER, meas INTEGER, path TEXT, img_age_s REAL, msg TEXT
);
CREATE TABLE IF NOT EXISTS stage_photos (
  id INTEGER PRIMARY KEY AUTOINCREMENT,
  ts TEXT, run_id INTEGER, stage INTEGER, moment TEXT, progress INTEGER, path TEXT, img_age_s REAL, action TEXT, msg TEXT
);
CREATE TABLE IF NOT EXISTS stock_counts (
  id INTEGER PRIMARY KEY AUTOINCREMENT,
  ts TEXT, run_id INTEGER, meas INTEGER, slot INTEGER, count INTEGER, height_mm REAL, measured INTEGER, failed INTEGER
);
CREATE TABLE IF NOT EXISTS flat_maps (
  id INTEGER PRIMARY KEY AUTOINCREMENT,
  ts TEXT, run_id INTEGER, tag TEXT, state TEXT, y_mm REAL, floor_z REAL, n_pts INTEGER, n_ok INTEGER,
  z_min REAL, z_max REAL, z_sd REAL, pts TEXT, log_dir TEXT
);
CREATE TABLE IF NOT EXISTS announcements (
  id INTEGER PRIMARY KEY AUTOINCREMENT,
  ts TEXT, run_id INTEGER, text TEXT, played INTEGER, why TEXT
);
CREATE TABLE IF NOT EXISTS eta_results (
  id INTEGER PRIMARY KEY AUTOINCREMENT,
  ts TEXT, run_id INTEGER, first_s REAL, took_s REAL, mae_s REAL, learned INTEGER, saved INTEGER, msg TEXT
);
CREATE TABLE IF NOT EXISTS flat_runs (
  id INTEGER PRIMARY KEY AUTOINCREMENT,
  ts TEXT, run_id INTEGER, req_id TEXT, area TEXT, passed INTEGER, strokes INTEGER, limit_n INTEGER,
  first_mm REAL, worst_mm REAL, measures INTEGER, trend TEXT, target_z REAL, took_s REAL, holding INTEGER,
  reason TEXT
);
CREATE TABLE IF NOT EXISTS flat_measures (
  id INTEGER PRIMARY KEY AUTOINCREMENT,
  ts TEXT, run_id INTEGER, req_id TEXT, area TEXT, strokes INTEGER, worst_mm REAL, target_z REAL, limit_n INTEGER,
  cell_mm REAL, map TEXT, geom TEXT
);
CREATE TABLE IF NOT EXISTS flat_strokes (
  id INTEGER PRIMARY KEY AUTOINCREMENT,
  ts TEXT, run_id INTEGER, req_id TEXT, area TEXT, no INTEGER, x0 REAL, y0 REAL, x1 REAL, y1 REAL,
  worst_mm REAL, expect_mm REAL
);
CREATE TABLE IF NOT EXISTS tamp_spots (
  id INTEGER PRIMARY KEY AUTOINCREMENT,
  ts TEXT, run_id INTEGER, tamp_id TEXT, method TEXT, area TEXT, spot INTEGER, x REAL, z_before REAL, z_after REAL,
  settle_mm REAL, push_mm REAL, peak_force_n REAL, reason TEXT
);
CREATE TABLE IF NOT EXISTS inspect_joints (
  id INTEGER PRIMARY KEY AUTOINCREMENT,
  ts TEXT, run_id INTEGER, seq INTEGER, round INTEGER, area TEXT, cell_a INTEGER, cell_b INTEGER, status TEXT,
  step_mm REAL, worst_mm REAL, height_mm REAL, err_mm REAL, cause TEXT, reason TEXT, file TEXT
);
CREATE TABLE IF NOT EXISTS task_actions (
  id INTEGER PRIMARY KEY AUTOINCREMENT,
  run_id INTEGER, started_at TEXT, ended_at TEXT, duration_s REAL, stage INTEGER, kind TEXT, cells TEXT,
  n_cells INTEGER, retry INTEGER, text TEXT
);
CREATE TABLE IF NOT EXISTS user_sessions (
  id INTEGER PRIMARY KEY AUTOINCREMENT,
  user TEXT, role TEXT, login_at TEXT, logout_at TEXT, duration_s REAL, ended_by TEXT
);
CREATE TABLE IF NOT EXISTS resume_points (
  id INTEGER PRIMARY KEY AUTOINCREMENT,
  ts TEXT, run_id INTEGER, state TEXT, stage TEXT, cell INTEGER, raw TEXT
);
CREATE TABLE IF NOT EXISTS inspect_rounds (
  id INTEGER PRIMARY KEY AUTOINCREMENT,
  ts TEXT, run_id INTEGER, seq INTEGER, round INTEGER, cell INTEGER, install_no INTEGER, dz_mm REAL, judge TEXT,
  status TEXT, reason TEXT
);
CREATE TABLE IF NOT EXISTS cctv_events (
  id INTEGER PRIMARY KEY AUTOINCREMENT,
  ts TEXT, run_id INTEGER, event TEXT, n INTEGER, state TEXT
);
CREATE TABLE IF NOT EXISTS repairs (
  id INTEGER PRIMARY KEY AUTOINCREMENT,
  run_id INTEGER, seq INTEGER, started_at TEXT, ended_at TEXT, area TEXT, cell INTEGER, gone TEXT, stages TEXT,
  last_stage TEXT, pushes INTEGER, judge TEXT, result TEXT, ok INTEGER, holding INTEGER, took_s REAL, msg TEXT
);
CREATE INDEX IF NOT EXISTS idx_events_run ON events(run_id);
CREATE INDEX IF NOT EXISTS idx_samples_run ON robot_samples(run_id);
"""

CELL_TEXT = {P.CELL_WAIT: "대기", P.CELL_DOING: "작업 중", P.CELL_DONE: "완료", P.CELL_FAIL: "실패", P.CELL_SKIP: "건너뜀"}
JUDGE_TEXT = {**P.JUDGE_TEXT, P.J_NONE: ""}
# robot_samples 에 2026-12-14 더한 칸 (예전 DB 에는 ALTER TABLE 로 더함)
NEW_SAMPLE_COLS = (["robot_state INTEGER"] + [f"jv{i} REAL" for i in range(1, 7)]
                   + ["fx REAL", "fy REAL", "fz REAL", "tool_force REAL", "force_rel REAL"]
                   + [f"tq{i} REAL" for i in range(1, 7)] + [f"jts{i} REAL" for i in range(1, 7)]
                   + ["x REAL", "y REAL", "z REAL", "rx REAL", "ry REAL", "rz REAL"]
                   + [f"p{i} INTEGER" for i in range(1, 5)])
SAMPLE_COLS = (["ts", "run_id", "state", "stage", "j1", "j2", "j3", "j4", "j5", "j6", "force_n", "height_mm"]
               + [c.split()[0] for c in NEW_SAMPLE_COLS])
MONITOR_STALE = 1.0      # HMI 로봇 값이 이 시간보다 오래되면 비워 둠 [s]
LINK_TIMEOUT = 1.0
CAM_TOPICS = ("/camera/camera/color/image_raw/compressed", "/camera/color/image_raw/compressed")   # ar_view.TOPICS 와 같음
PHOTO_MAX_AGE = 3.0      # 재고 사진: 이보다 오래된 영상은 안 남김 [s]
PHOTO_WAIT = 3.0         # 12-31 chan: 카메라를 켠 뒤 첫 영상을 이만큼 기다림. 안 오면 '카메라 영상 없음' [s]
CAM_HOLD = 5.0           # 12-31 chan: 마지막 사진 요청 뒤 이만큼 지나면 카메라 구독을 끔 [s]
STAGE_MID_PCT, STAGE_MID_S = 50, 60.0      # 공정 사진 '하는 중': 진행도 이 % 이상 또는 시작 뒤 이 초 (먼저 오는 쪽)
MOMENT_KO = {"start": "시작", "mid": "하는 중", "done": "완료"}


def now():
    return datetime.now().isoformat(timespec="milliseconds")


joint_source = P.joint_source      # 12-31 chan: 웹 백엔드와 같은 규칙 (protocol.py)


class DbLogger(Node):
    def __init__(self):
        super().__init__("paving_db_logger")
        default = os.path.expanduser("~/ws_cobot_pjt/paving_logs/paving.db")
        self.db_path = os.path.expanduser(self.declare_parameter("db_path", default).value)
        self.sample_period = 1.0 / float(self.declare_parameter("sample_hz", 10.0).value)
        os.makedirs(os.path.dirname(self.db_path), exist_ok=True)
        self.db = sqlite3.connect(self.db_path)
        self.db.executescript(SCHEMA)
        have = {r[1] for r in self.db.execute("PRAGMA table_info(robot_samples)")}
        for col in NEW_SAMPLE_COLS:                       # 예전 DB: 빠진 칸 더하기
            if col.split()[0] not in have:
                self.db.execute(f"ALTER TABLE robot_samples ADD COLUMN {col}")
        self.db.commit()

        self.status = None
        self.prev = None
        self.status_time = 0.0
        self.link_ok = False
        self.joints = None
        self.run_id = None
        self.run_t0 = 0.0
        self.alarm_row = None
        self.last_action_cmd = None
        self.blocks = {}
        self.jvel = None
        self.mon, self.mon_time = None, 0.0           # HMI 로봇 값 (2026-12-14)
        self.insp, self.flat_state = None, None
        self.cyc = {}                                 # 진행 중인 걸린 시간 줄: kind → (row id, 시작 monotonic)
        self.stock_meas, self.flat_key, self.resume_key, self.insp_round = 0, None, None, 0   # 12-28 chan
        self.last_run, self.last_end = None, 0.0     # 12-28 chan: 끝난 직후 늦게 온 기록(안내·ETA)도 그 실행에 붙임
        self.fv2 = {"rid": None, "cur": None, "areas": {}, "seen": set()}   # 12-29 chan: v2 평탄화 요청 하나 모음
        self.tamp_seen = set()                        # 12-29 chan: 저장한 다지기 자리 (id, area, spot)
        self.act_row = None                           # 12-29 chan: 진행 중인 task_actions 줄 (id, 시작 monotonic)
        self.sess = None                              # 12-29 chan: 열린 user_sessions 줄 (id, 시작 monotonic)

        self.create_subscription(String, P.STATUS_TOPIC, self.on_status, 10)
        self.create_subscription(String, P.MONITOR_TOPIC, self.on_monitor, 10)
        self.create_subscription(String, P.HMI_LOG_TOPIC, self.on_hmi_log, 100)
        self.create_subscription(Log, "/rosout", self.on_rosout, 200)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, P.INSPECT_TOPIC, self.on_inspect, latched)
        self.create_subscription(String, "/paving/flat_status", self.on_flat, latched)
        self.create_subscription(String, P.FLAT_SURF_TOPIC, self.on_flat_surface, latched)   # 12-28 chan
        self.create_subscription(String, P.CMD_TOPIC, self.on_cmd, 10)
        self.create_subscription(String, P.DEFECT_TOPIC, self.on_defect, 50)     # 12-24 chan
        # 12-31 chan (CPU): 관절은 HMI 가 robot_monitor 에 10 Hz 로 실어 줌 → 그동안 100 Hz joint_states 구독은 끔.
        #   HMI 가 꺼지거나 관절이 MONITOR_TAKEOVER 동안 안 오면 다시 직접 구독 (watch_joints, 1 초마다)
        self.joint_sub, self.mon_joint_t = None, 0.0
        self.watch_joints()
        self.create_subscription(String, P.REPAIR_TOPIC, self.on_repair, latched)  # 12-28 chan: 07 부분 보수
        self.create_subscription(String, "/paving/flat_result", self.on_flat_v2, latched)    # 12-29 chan: ② v2
        self.create_subscription(String, P.TAMP_STATUS_TOPIC, self.on_tamp, latched)        # 12-29 chan: ② 다지기
        # 12-29 chan: 재고 측정 사진. 손목 D435 압축 영상 (HMI AR 과 같은 토픽, best effort)
        self.photo_dir = os.path.expanduser(self.declare_parameter("photo_dir", "~/c1_logs/stock_photos").value)
        self.cam_jpeg, self.cam_t = None, 0.0
        self.stage_photo_dir = os.path.expanduser(self.declare_parameter("stage_photo_dir", "~/c1_logs/stage_photos").value)
        self.stage_shot = {}                          # 12-30 chan: 공정 i → {"t0", "mid"} (진행 중인 공정의 사진 상태)
        from sensor_msgs.msg import CompressedImage
        from rclpy.qos import qos_profile_sensor_data
        # 12-31 chan (CPU): 카메라는 사진을 찍을 때만 구독 (예전: 30 fps 압축 영상을 늘 받음). shoot → 첫 영상에 저장 → CAM_HOLD 뒤 끔
        self._cam_args = (CompressedImage, qos_profile_sensor_data)
        self.cam_subs, self.cam_wait, self.cam_req_t = [], [], 0.0
        self.create_timer(0.5, self.cam_tick)
        self.rep = None                               # 진행 중인 보수 줄 {"id", "seq", "t0", "stages", ...}
        self.create_timer(self.sample_period, self.sample)
        self.create_timer(1.0, self.check_link)
        self.create_timer(1.0, self.watch_joints)
        self.create_timer(2.0, self.db.commit)
        self.get_logger().info(f"DB 기록 시작: {self.db_path} (로봇 데이터 {1 / self.sample_period:.0f} Hz)")
        self.event("INFO", "system", "DB 기록 노드 시작")

    # ------------------------------------------------------------------ 기록 도우미
    def event(self, level, kind, msg):
        self.db.execute("INSERT INTO events (ts, run_id, level, kind, message) VALUES (?,?,?,?,?)",
                        (now(), self.run_id, level, kind, msg))

    LATE_S = 120.0

    def run_or_last(self):
        """12-28 chan: 안내는 다 말한 뒤에 기록이 와서 실행이 이미 끝났을 수 있음 → 끝난 지 LATE_S 안이면 그 실행."""
        if self.run_id is not None:
            return self.run_id
        return self.last_run if time.time() - self.last_end < self.LATE_S else None

    def start_run(self, s):
        self.db.execute("INSERT INTO runs (started_at, plan, calib) VALUES (?,?,?)",
                        (now(), json.dumps(s.get("plan"), ensure_ascii=False),
                         json.dumps(s.get("calib"), ensure_ascii=False)))
        self.run_id = self.db.execute("SELECT last_insert_rowid()").fetchone()[0]
        self.run_t0 = time.time()
        self.blocks = {}
        self.event("INFO", "run", f"시공 #{self.run_id} 시작")
        self.db.commit()

    def end_run(self, result, s):
        if self.run_id is None:
            return
        self.cycle("cell", None)
        self.cycle("stage", None)
        self.db.execute("UPDATE runs SET ended_at=?, result=?, ok=?, fail=?, skip=?, duration_s=? WHERE id=?",
                        (now(), result, s.get("ok"), s.get("fail"), s.get("skip"),
                         round(time.time() - self.run_t0, 1), self.run_id))
        self.event("INFO", "run", f"시공 #{self.run_id} 종료: {result} (완료 {s.get('ok')}, 건너뜀 {s.get('skip')})")
        self.db.commit()
        self.last_run, self.last_end = self.run_id, time.time()
        self.run_id = None

    # ------------------------------------------------------------------ 구독
    def watch_joints(self):
        """12-31 chan: robot_monitor 에 관절이 오면 joint_states 구독을 끄고, 끊기면 다시 켬."""
        act = joint_source(time.time() - self.mon_joint_t, self.joint_sub is not None)
        if act == "drop":
            self.destroy_subscription(self.joint_sub)
            self.joint_sub = None
            self.get_logger().info("관절: HMI robot_monitor 10 Hz 사용 (joint_states 구독 끔)")
        elif act == "take":
            self.joint_sub = self.create_subscription(JointState, P.JOINT_TOPIC, self.on_joint, 10)
            if self.mon_joint_t:
                self.get_logger().info("관절: HMI 값이 끊겨 joint_states 직접 구독")

    def on_joint(self, msg):
        if time.time() - self.mon_joint_t < P.MONITOR_TAKEOVER:
            return                                      # HMI 값을 쓰는 중 (끄기 직전에 온 것)
        if len(msg.position) >= 6:
            self.joints = [round(math.degrees(p), 3) for p in msg.position[:6]]
        if len(msg.velocity) >= 6:
            self.jvel = [round(math.degrees(v), 3) for v in msg.velocity[:6]]

    # 2026-12-14: 성능 지표용 기록 ------------------------------------------------
    def on_monitor(self, msg):
        try:
            self.mon, self.mon_time = json.loads(msg.data), time.time()
        except json.JSONDecodeError:
            return
        j, v = self.mon.get("joints"), self.mon.get("jvel")      # 12-31 chan: HMI 가 실어 준 관절 (°, °/s)
        if isinstance(j, list) and len(j) >= 6:
            self.joints = [round(float(x), 3) for x in j[:6]]
            self.jvel = [round(float(x), 3) for x in v[:6]] if isinstance(v, list) and len(v) >= 6 else None
            self.mon_joint_t = self.mon_time

    def on_hmi_log(self, msg):
        try:
            m = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        kind = m.get("kind")
        if kind == "tts":                            # 12-28 chan: HMI 음성 안내
            self.db.execute("INSERT INTO announcements (ts, run_id, text, played, why) VALUES (?,?,?,?,?)",
                            (now(), self.run_or_last(), m.get("text", ""), int(bool(m.get("played"))), m.get("why", "")))
            return
        if kind == "cctv":                           # 12-28 chan: CCTV 접근 (HMI 가 일시정지·알람창·안내)
            self.db.execute("INSERT INTO cctv_events (ts, run_id, event, n, state) VALUES (?,?,?,?,?)",
                            (now(), self.run_or_last(), m.get("event"), m.get("n"), m.get("state")))
            self.event(m.get("level", "WARN"), "cctv", f"[CCTV] {m.get('text', '')} ({m.get('n', 0)}명, {m.get('state')})")
            return
        if kind == "eta":                            # 12-28 chan: 설치 남은 시간 결과 (설치 끝)
            self.db.execute("INSERT INTO eta_results (ts, run_id, first_s, took_s, mae_s, learned, saved, msg) "
                            "VALUES (?,?,?,?,?,?,?,?)",
                            (now(), self.run_or_last(), m.get("first"), m.get("took"), m.get("mae"), m.get("learned"),
                             int(bool(m.get("saved"))), m.get("text", "")))
            return
        who = f"[{m['user']}] " if m.get("user") else ""
        self.event(m.get("level", "INFO"), "hmi", who + m.get("text", ""))

    LOG_LEVEL = {10: "DEBUG", 20: "INFO", 30: "WARN", 40: "ERROR", 50: "FATAL"}

    def on_rosout(self, m):
        if m.name.endswith("paving_db_logger") or m.level < 20:      # 자기 로그·DEBUG 는 뺌
            return
        self.event(self.LOG_LEVEL.get(m.level, str(m.level)), "node", f"[{m.name}] {m.msg}")

    def on_flat(self, msg):
        try:
            m = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        key = (m.get("state"), m.get("pass_done"), m.get("tool"))
        if key != self.flat_state:
            self.flat_state = key
            self.event("INFO", "flat", f"평탄화 {m.get('state')} · {m.get('pass_done')}/{m.get('passes')}회 · "
                                       f"스크래퍼 {m.get('tool')} · {m.get('msg', '')}")

    # ---- 12-29 chan (사용자 "평탄화 작업에 대한 db 추가"): v2 답을 직접 받아 찍기·쓸기·인도 결과를 남김 (HMI 가 꺼져 있어도)
    def on_flat_v2(self, msg):
        try:
            m = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if not isinstance(m, dict) or not m.get("req_id"):
            return
        if str(m["req_id"]).startswith("patch-"):    # ③ 놓다가 메꾸기: 평탄화 결과로 세지 않고 있었던 일만 남김
            if m.get("state") in ("done", "failed", "rejected") and m.get("seq") != getattr(self, "patch_seq", None):
                self.patch_seq = m.get("seq")
                self.event("INFO" if m["state"] == "done" else "WARN", "place",
                           f"③ 메꾸기 {m.get('strokes') or 0}번: {m.get('reason')} (최대 차이 {m.get('worst_mm')} mm)")
            return
        f = self.fv2
        if m["req_id"] != f["rid"]:
            f.update(rid=m["req_id"], cur=None, areas={}, seen=set())
        key = m.get("seq") or json.dumps(m, sort_keys=True)[:400]
        if key in f["seen"]:                         # transient_local 로 다시 온 답
            return
        f["seen"].add(key)
        st, rid, run = m.get("state"), m["req_id"], self.run_or_last()
        if st == "accepted":
            self.event("INFO", "flat", f"② 평탄화 요청 {rid} 받음")
            return
        if isinstance(m.get("areas"), dict):         # both 끝: 인도마다 결과
            for name, d in m["areas"].items():
                self.flat_end(name, d, run)
            return
        name = m.get("area") or f["cur"] or "lower"
        a = f["areas"].setdefault(name, {"t0": time.time(), "first": None, "trend": [], "limit": None, "target": None,
                                         "done": False})
        if st == "running":
            if f["cur"] and f["cur"] != name and f["cur"] in f["areas"]:     # both: 앞 인도 끝난 시각
                f["areas"][f["cur"]].setdefault("t1", time.time())
            f["cur"] = name
            a["limit"] = m.get("limit") or a["limit"]
            a["target"] = m.get("target_z") or a["target"]
            if m.get("measured") and m.get("worst_mm") is not None:
                a["trend"].append([m.get("strokes"), m.get("worst_mm")])
                if a["first"] is None:
                    a["first"] = m["worst_mm"]
                mp = m.get("map") or {}
                self.db.execute("INSERT INTO flat_measures (ts, run_id, req_id, area, strokes, worst_mm, target_z, limit_n, "
                                "cell_mm, map, geom) VALUES (?,?,?,?,?,?,?,?,?,?,?)",
                                (now(), run, rid, name, m.get("strokes"), m.get("worst_mm"), a["target"], a["limit"],
                                 mp.get("cell"), json.dumps(mp.get("d")) if mp.get("d") else None,
                                 json.dumps(mp.get("geom")) if mp.get("geom") else None))
            if m.get("phase") == "sweep" and m.get("next"):
                x0, y0, x1, y1 = (list(m["next"]) + [None] * 4)[:4]
                self.db.execute("INSERT INTO flat_strokes (ts, run_id, req_id, area, no, x0, y0, x1, y1, worst_mm, expect_mm) "
                                "VALUES (?,?,?,?,?,?,?,?,?,?,?)",
                                (now(), run, rid, name, int(m.get("strokes") or 0) + 1, x0, y0, x1, y1,
                                 m.get("worst_mm"), m.get("expect_mm")))
            return
        if st in ("done", "failed", "rejected"):
            self.flat_end(name, m, run)

    def flat_end(self, name, d, run):
        f = self.fv2
        a = f["areas"].setdefault(name, {"t0": None, "first": None, "trend": [], "limit": None, "target": None, "done": False})
        if a["done"]:
            return
        a["done"] = True
        ok = bool(d.get("pass"))
        took = round(a.get("t1", time.time()) - a["t0"], 1) if a.get("t0") else None
        self.db.execute("INSERT INTO flat_runs (ts, run_id, req_id, area, passed, strokes, limit_n, first_mm, worst_mm, "
                        "measures, trend, target_z, took_s, holding, reason) VALUES (?,?,?,?,?,?,?,?,?,?,?,?,?,?,?)",
                        (now(), run, f["rid"], name, int(ok), d.get("strokes"), a["limit"], a["first"],
                         d.get("worst_mm"), len(a["trend"]), json.dumps(a["trend"]), d.get("target_z") or a["target"], took,
                         int(bool(d.get("holding"))), d.get("reason", "")))
        area = {"lower": "아래쪽", "upper": "위쪽"}.get(name, name)
        swept = "judged_mm2" in d and not d.get("holding")      # 끝까지 쓸고 잼: 판단은 다진 뒤에 (12-29 사용자)
        self.event("INFO" if ok or swept else "WARN", "flat", f"② {area} {'합격' if ok else '쓸기 끝, 다진 뒤 판단' if swept else '불합격'} · 쓸기 {d.get('strokes')}/"
                   f"{a['limit']} · 최대 차이 {a['first']} → {d.get('worst_mm')} mm" + (f" · {d.get('reason')}" if d.get("reason") else ""))

    def on_tamp(self, msg):
        """12-29 chan: 다지기 자리가 끝날 때마다 한 줄 (done 목록에 새로 생긴 자리)."""
        try:
            m = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        for d in m.get("done") or []:
            key = (m.get("id"), d.get("area"), d.get("spot"))
            if key in self.tamp_seen:
                continue
            self.tamp_seen.add(key)
            self.db.execute("INSERT INTO tamp_spots (ts, run_id, tamp_id, method, area, spot, x, z_before, z_after, settle_mm, "
                            "push_mm, peak_force_n, reason) VALUES (?,?,?,?,?,?,?,?,?,?,?,?,?)",
                            (now(), self.run_or_last(), str(m.get("id")), m.get("method"), d.get("area"), d.get("spot"),
                             d.get("x"), d.get("z_before"), d.get("z_after"), d.get("settle_mm"), d.get("push_mm"),
                             d.get("peak_force_n"), d.get("reason")))

    def on_flat_surface(self, msg):
        """12-28 chan: 평탄화 높이 지도. 점마다 오는 중간값은 빼고 끝난 상태(ok·user_stop·error)만 한 줄."""
        try:
            m = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        st = str(m.get("state") or "")
        if st == "measuring" or not st:
            return
        pts = m.get("pts") or []
        key = (m.get("run"), m.get("tag"), m.get("y"), st, len(pts))
        if key == self.flat_key:
            return
        self.flat_key = key
        zs = [p["z"] for p in pts if isinstance(p, dict) and p.get("z") is not None]
        mean = sum(zs) / len(zs) if zs else None
        sd = (sum((z - mean) ** 2 for z in zs) / len(zs)) ** 0.5 if zs else None
        self.db.execute("INSERT INTO flat_maps (ts, run_id, tag, state, y_mm, floor_z, n_pts, n_ok, z_min, z_max, z_sd, "
                        "pts, log_dir) VALUES (?,?,?,?,?,?,?,?,?,?,?,?,?)",
                        (now(), self.run_id, m.get("tag") or "", st, m.get("y"), m.get("floor_z"), len(pts), len(zs),
                         min(zs) if zs else None, max(zs) if zs else None, None if sd is None else round(sd, 3),
                         json.dumps(pts, ensure_ascii=False), m.get("run")))

    def inspect_rounds(self, m):
        """12-28 chan: 검사 한 번 끝날 때마다 칸별 단차·판정 (재검사 전후를 비교할 수 있게)."""
        dz, judge = m.get("dz") or [], m.get("judge") or []
        status, reasons = m.get("status") or [], m.get("reasons") or []
        plan = (self.status or {}).get("plan")
        order = {idx: n + 1 for n, idx in enumerate(P.plan_order(plan))} if plan else {}
        # 12-29 chan (버그 24): 검사 노드 칸 번호는 인도마다 0부터 → 아래쪽 인도면 위쪽 칸 수만큼 더해 전체 번호로
        areas = P.plan_areas(plan) if plan else []
        rc = plan["rows"] * plan["cols"] if plan and plan.get("rows") and plan.get("cols") else 0
        off = areas.index(m.get("area") or "upper") * rc if (m.get("area") or "upper") in areas else 0
        self.insp_round += 1
        pick = lambda v, i: v[i] if isinstance(v, list) and i < len(v) else None      # noqa: E731
        for i in range(max(len(dz), len(judge))):
            d, j = pick(dz, i), pick(judge, i)
            if d is None and j in (None, P.J_NONE):
                continue
            r = pick(reasons, i)
            self.db.execute("INSERT INTO inspect_rounds (ts, run_id, seq, round, cell, install_no, dz_mm, judge, status, "
                            "reason) VALUES (?,?,?,?,?,?,?,?,?,?)",
                            (now(), self.insp_rid(m), m.get("seq"), self.insp_round, i + off, order.get(i + off), d,
                             JUDGE_TEXT.get(j, "" if j is None else str(j)), None if pick(status, i) is None
                             else str(pick(status, i)), None if r is None else (r if isinstance(r, str)
                                                                                 else json.dumps(r, ensure_ascii=False))))

    def on_inspect(self, msg):
        try:
            m = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        key = (m.get("seq"), m.get("state"))
        if key == self.insp or not m.get("seq"):
            return
        self.insp = key
        # 12-30 chan (2차 점검 25): 검사가 시작될 때의 시공 번호를 기억 (끝나기 전에 다음 시공이 시작돼도 그 시공에 붙음)
        if not hasattr(self, "insp_run"):
            self.insp_run = {}
        if m.get("seq") not in self.insp_run:
            self.insp_run[m.get("seq")] = self.run_for_result()
            for k in list(self.insp_run)[:-20]:           # 오래된 것 정리
                self.insp_run.pop(k, None)
        if m.get("refused"):                          # 12-30 chan (2차 점검 16): 거절 = 새로 잰 것 없음 (단차는 이전 값) → 사건만
            self.event("WARN", "inspect", m.get("msg") or "단차 검사 거절")
        elif m.get("state") == "done":                # 검사 끝: 칸별 단차·판정·사유·기울기·메모 전체
            keep = {k: m.get(k) for k in ("dz", "judge", "status", "reasons", "tilt", "notes", "actions",
                                           "ref_z", "tol", "summary", "csv", "rows", "cols")}
            self.event("INFO", "inspect", json.dumps(keep, ensure_ascii=False))
            self.inspect_rounds(m)
            self.inspect_joints(m)
        else:
            self.event("INFO", "inspect", f"검사 {m.get('state')}: {m.get('msg', '')}")

    def inspect_joints(self, m):
        """12-29 chan: 깊이 결과 파일의 줄눈별 단차 (같은 PC 일 때만. 파일이 없으면 이벤트 하나)."""
        path = m.get("csv")
        if not path or not str(path).endswith(".json"):
            return
        try:
            with open(os.path.expanduser(str(path)), encoding="utf-8") as f:
                d = json.load(f)
        except (OSError, ValueError) as e:
            self.event("WARN", "inspect", f"줄눈 단차를 못 남김 (파일 {path}: {e})")
            return
        js = d.get("joints") or (d.get("result") or {}).get("joints") or []
        rows = [(now(), self.insp_rid(m, self.run_or_last()), m.get("seq"), self.insp_round, m.get("area") or d.get("area"), j.get("cell_a"),
                 j.get("cell_b"), j.get("status"), j.get("step_mm"), j.get("worst_mm"), j.get("height_mm"), j.get("err_mm"),
                 j.get("cause"), j.get("reason"), str(path)) for j in js if isinstance(j, dict)]
        self.db.executemany("INSERT INTO inspect_joints (ts, run_id, seq, round, area, cell_a, cell_b, status, step_mm, worst_mm, "
                            "height_mm, err_mm, cause, reason, file) VALUES (?,?,?,?,?,?,?,?,?,?,?,?,?,?,?)", rows)

    # 12-29 chan: 작업 노드 동작 글 → 종류. 작업 노드는 안 고치고 이미 보내는 action 글만 읽음
    ACT_KINDS = ((r"걸림 -> .*다시|옮겨서 다시 내림|덜 들어간 블록 다시 집기", "retry"),   # "(다시)" = 멈춘 뒤 이어서 (재시도 아님)
                 (r"적재대에서 집기", "pick"), (r"누르기|밀기|내려놓기|밀착", "place"), (r"한 장만 집었는지", "single_check"),
                 (r"불량 블록 버리기", "discard"), (r"꺼내 두기|돌려놓기: 적재대|에 돌려놓기", "aside"),
                 (r"스크래퍼|다짐판", "tool"), (r"다지기", "tamp"), (r"평탄화", "flat"),
                 (r"재기|측정|비교|사진|보정", "measure"), (r"바로잡기|붙이기|밀어 넣기", "fix"), (r"이동", "move"))

    @classmethod
    def act_kind(cls, text):
        for pat, k in cls.ACT_KINDS:
            if re.search(pat, text):
                return k
        return "other"

    @staticmethod
    def act_cells(text):
        mm = re.search(r"((?:\d+(?:, |·))*\d+)번 칸", text)          # "10, 11, 12번 칸" (작업 노드) · "10·11·12번 칸"
        return [int(x) for x in re.split(r", |·", mm.group(1))] if mm else []

    def log_action(self, s):
        prev = self.act_row
        if prev:
            self.db.execute("UPDATE task_actions SET ended_at=?, duration_s=? WHERE id=?",
                            (now(), round(time.monotonic() - prev[1], 2), prev[0]))
            self.act_row = None
        text = s.get("action") or ""
        if not text:
            return
        kind = self.act_kind(text)
        cells = self.act_cells(text)
        retry = int(kind == "retry")
        if retry:                                    # 무엇을 다시 했는지
            kind = "pick" if "걸림" in text else "place"          # 걸림 = 적재대에서 집기, 나머지 = 놓기·다시 집어 놓기
        cur = self.db.execute("INSERT INTO task_actions (run_id, started_at, stage, kind, cells, n_cells, retry, text) "
                              "VALUES (?,?,?,?,?,?,?,?)",
                              (self.run_or_last(), now(), s.get("stage"), kind, ",".join(map(str, cells)), len(cells), retry, text))
        self.act_row = (cur.lastrowid, time.monotonic())

    def session(self, c):
        """12-29 chan: login → 줄을 열고, logout·hmi_exit·다른 사람 login → 닫음."""
        cmd = c.get("cmd")
        if self.sess:
            sid, t0 = self.sess
            why = "hmi_exit" if cmd == "hmi_exit" else "relogin" if cmd == "login" else (c.get("why") or "manual")
            self.db.execute("UPDATE user_sessions SET logout_at=?, duration_s=?, ended_by=? WHERE id=?",
                            (now(), round(time.monotonic() - t0, 1), why, sid))
            self.sess = None
        if cmd == "login":
            cur = self.db.execute("INSERT INTO user_sessions (user, role, login_at) VALUES (?,?,?)",
                                  (c.get("user"), c.get("role"), now()))
            self.sess = (cur.lastrowid, time.monotonic())

    def cycle(self, kind, name):
        """걸린 시간: kind 의 앞 줄을 닫고 (name 이 있으면) 새 줄을 연다."""
        prev = self.cyc.pop(kind, None)
        if prev:
            self.db.execute("UPDATE cycle_times SET ended_at=?, duration_s=? WHERE id=?",
                            (now(), round(time.monotonic() - prev[1], 2), prev[0]))
        if name is not None and self.run_id is not None:
            cur = self.db.execute("INSERT INTO cycle_times (run_id, kind, name, started_at) VALUES (?,?,?,?)",
                                  (self.run_id, kind, name, now()))
            self.cyc[kind] = (cur.lastrowid, time.monotonic())

    def on_repair(self, msg):
        """12-28 chan: 부분 보수 상태 → repairs 한 줄 (시작에 만들고 단계마다 고치고 끝에 결과)."""
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        st = d.get("state")
        r = self.rep
        if st in ("starting", "running") and (r is None or r["seq"] != d.get("seq")):
            if r is not None:                         # 끝 소식 없이 새 보수가 시작됨
                self.repair_end(r, "fail", {"msg": "끝 소식 없이 다음 보수가 시작됨"})
            rid = self.run_id if self.run_id is not None else self.last_run
            if rid is None:
                row = self.db.execute("SELECT MAX(id) FROM runs").fetchone()
                rid = row[0] if row else None
            self.db.execute("INSERT INTO repairs (run_id, seq, started_at, area, cell, gone, stages, pushes, result, msg) "
                            "VALUES (?,?,?,?,?,?,?,?,?,?)",
                            (rid, d.get("seq"), now(), d.get("area"), d.get("cell"), json.dumps(d.get("gone") or []),
                             "[]", 0, "진행 중", d.get("msg") or ""))
            r = self.rep = {"id": self.db.execute("SELECT last_insert_rowid()").fetchone()[0], "seq": d.get("seq"),
                            "t0": time.time(), "stages": [], "stage": None}
            self.event("INFO", "repair", f"부분 보수 시작: {d.get('area')} {d.get('cell')}번")
        if r is None or d.get("seq") != r["seq"]:
            return
        if st == "running":
            key = (d.get("stage"), d.get("pushes"))
            if d.get("stage") and key != r["stage"]:
                r["stage"] = key
                r["stages"].append([now()[11:19], d["stage"], d.get("pushes") or 0])
            self.db.execute("UPDATE repairs SET gone=?, stages=?, last_stage=?, pushes=?, judge=?, msg=? WHERE id=?",
                            (json.dumps(d.get("gone") or []), json.dumps(r["stages"]), d.get("stage"), d.get("pushes") or 0,
                             d.get("judge") or None, d.get("msg") or "", r["id"]))
        elif st in ("done", "stopped", "fail"):
            self.repair_end(r, st, d)
        elif st == "exited":                          # 보수 노드가 끝 소식 없이 끝남
            self.repair_end(r, "fail", d)

    def repair_end(self, r, st, d):
        res = {"done": "끝", "stopped": "멈춤", "fail": "실패"}[st]
        ok = d.get("ok")
        self.db.execute("UPDATE repairs SET ended_at=?, result=?, ok=?, holding=?, took_s=?, msg=?, stages=?, "
                        "judge=COALESCE(?, judge), last_stage=COALESCE(?, last_stage) WHERE id=?",
                        (now(), res, None if ok is None else int(bool(ok)), int(bool(d.get("holding"))),
                         round(time.time() - r["t0"], 1), d.get("msg") or "", json.dumps(r["stages"]),
                         d.get("judge") or None, d.get("stage"), r["id"]))
        self.db.commit()
        self.event("WARN" if st != "done" or not ok else "INFO", "repair", f"부분 보수 {res}: {d.get('msg') or ''}")
        self.rep = None

    def on_defect(self, msg):
        """12-24 chan: 블록 불량 기록 (불량 판정·버리기 담당 노드가 보냄). 틀린 메시지는 events 에 경고만."""
        try:
            d = json.loads(msg.data)
        except json.JSONDecodeError:
            d = None
        why = P.check_defect(d) if d is not None else "JSON 아님"
        if why:
            self.event("WARN", "defect", f"잘못된 불량 기록 버림: {why}")
            return
        self.db.execute("INSERT INTO block_defects (ts, run_id, slot, layer, judge, method, score, action, image, msg, raw) "
                        "VALUES (?,?,?,?,?,?,?,?,?,?,?)",
                        (now(), self.run_id, d.get("slot"), d.get("layer"), P.DEFECT_JUDGE[d["judge"]], d.get("method"),
                         d.get("score"), P.DEFECT_ACTION[d.get("action", "")], d.get("image"), d.get("msg"),
                         json.dumps(d, ensure_ascii=False)))
        self.event("WARN" if d["judge"] == "defect" else "INFO", "defect", P.defect_text(d))

    def on_cmd(self, msg):
        try:
            c = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        cmd = c.get("cmd")
        if cmd == "heartbeat":      # HMI 연결 신호 (1초마다) 는 명령이 아님 → 기록 안 함 (2026-12-14: 이벤트의 대부분을 차지했음)
            return
        if cmd == "action":
            self.last_action_cmd = c.get("name")
            text = f"알람 처리: {P.ACTIONS.get(c.get('name'), c.get('name'))}"
        elif cmd == "plan":
            text = "계획 적용: " + json.dumps({k: v for k, v in c.items() if k != "cmd"}, ensure_ascii=False)
        elif cmd == "hmi_exit":
            text = "HMI 종료"
        elif cmd in ("login", "logout"):    # HMI 로그인 기록 (2026-12-14)
            role = {"admin": "관리자", "operator": "작업자"}.get(c.get("role"), c.get("role"))
            text = f"{'로그인' if cmd == 'login' else '로그아웃'}" + (f" ({role})" if role else "")
        else:
            text = cmd
        if cmd in ("login", "logout", "hmi_exit"):
            self.session(c)                  # 12-29 chan: user_sessions
        who = f"[작업자 {c['user']}]" if c.get("user") else "[작업자]"     # 로그인한 사용자 (2026-12-14)
        self.event("WARN" if cmd in ("estop", "stop") else "INFO", "command", f"{who} {text}")

    def on_status(self, msg):
        try:
            s = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        self.status, self.status_time = s, time.time()
        p = self.prev or {}
        st, pst = s["state"], p.get("state")

        # 시공 1회의 시작과 끝
        if st == P.RUNNING and (pst == P.READY or self.run_id is None):
            self.start_run(s)                           # 기록 노드가 중간에 켜진 경우도 새 시공으로 기록
        if st == P.DONE and pst != P.DONE:
            self.update_blocks(s)                       # 12-29 chan (버그 23): 마지막 칸 상태를 먼저 적고 닫음
            self.end_run("완료", s)
        # 12-29 chan (버그 27): 운전·일시정지에서 바로 대기로 와도 (모의 노드 등) 시공을 닫음
        if st in (P.IDLE, P.READY) and pst not in (None, P.IDLE, P.READY) and self.run_id is not None:
            # 12-30 chan (2차 점검 37): ① 재고 측정만 하고 대기로 돌아온 것도 '중단 (새 계획)' 이었음 → 끝난 까닭을 나눔
            sst = s.get("stage_st") or p.get("stage_st") or []
            only_stock = p.get("stage") in (0, -1, None) and sst[:1] == [P.S_DONE] and not any(x in (P.S_DOING, P.S_DONE) for x in sst[1:])
            why = ("① 재고 측정 끝" if only_stock else
                   "중단 (새 계획)" if s.get("plan") != p.get("plan") else "중단 (대기로 돌아옴)")
            self.end_run(why, p)

        if st != pst:
            self.event("ERROR" if st == P.ESTOP else "INFO", "state", f"상태: {P.STATE_TEXT.get(st, st)}")
        if s["stage"] != p.get("stage") and s["stage"] >= 0:
            self.event("INFO", "stage", f"단계 시작: {P.STAGES[s['stage']]}")
            self.cycle("stage", P.STAGES[s["stage"]])
            self.cycle("cell", None)
        cur = (s.get("place") or {}).get("current", -1)        # ③ 칸별 설치 시간
        if s["stage"] == 2 and cur != (p.get("place") or {}).get("current", -1):
            order = {idx: n + 1 for n, idx in enumerate(P.plan_order(s["plan"]))} if s.get("plan") else {}
            self.cycle("cell", f"{order.get(cur, cur)}번 칸" if cur is not None and cur >= 0 else None)
        if s["action"] and s["action"] != p.get("action"):
            self.event("INFO", "action", s["action"])
        if s.get("action") != p.get("action"):
            self.log_action(s)                        # 12-29 chan: task_actions
        self.log_stock(s, p)                                   # 12-28 chan
        self.log_stage_photos(s, p)                            # 12-30 chan: 공정별 시작·하는 중·완료 사진
        self.log_resume(s)

        # 알람 발생 / 해제
        alarm, palarm = s.get("alarm"), p.get("alarm")
        if alarm and alarm != palarm:
            if self.alarm_row:
                self.clear_alarm()
            stage = P.STAGES[s["stage"]] if 0 <= s["stage"] < 4 else ""
            cur = self.db.execute(
                "INSERT INTO alarms (run_id, raised_at, code, message, stage) VALUES (?,?,?,?,?)",
                (self.run_id, now(), alarm["code"], alarm["msg"], stage))
            self.alarm_row = cur.lastrowid
            self.last_action_cmd = None
            self.event("ERROR", "alarm", f"[{alarm['code']}] {alarm['msg']}")
            self.db.commit()
        elif not alarm and palarm and self.alarm_row:
            self.clear_alarm()

        self.update_blocks(s)
        self.prev = s

    def clear_alarm(self):
        action = self.last_action_cmd or ("reset" if self.prev and self.prev.get("state") == P.ESTOP else "")
        self.db.execute("UPDATE alarms SET cleared_at=?, action=? WHERE id=?",
                        (now(), {"reset": "비상정지 해제"}.get(action, P.ACTIONS.get(action, action)), self.alarm_row))
        self.alarm_row = None

    def on_cam(self, msg):
        self.cam_jpeg, self.cam_t = bytes(msg.data), time.time()
        wait, self.cam_wait = self.cam_wait, []
        for _, folder, name, done in wait:                     # 기다리던 사진을 이 영상으로
            done(*self.write_photo(folder, name))

    def shoot(self, folder, name, done):
        """12-31 chan: 사진 한 장 → done(경로, 영상 나이, 이유). 최근 영상이 있으면 바로, 없으면 카메라를 켜고 첫 영상에 (PHOTO_WAIT 까지)."""
        if getattr(self, "cam_wait", None) is None or (self.cam_jpeg and time.time() - self.cam_t <= PHOTO_MAX_AGE):
            if getattr(self, "cam_wait", None) is not None:
                self.cam_req_t = time.time()
            done(*self.write_photo(folder, name))
            return
        self.cam_req_t = time.time()
        self.cam_wait.append((self.cam_req_t, folder, name, done))
        if not self.cam_subs:
            self.cam_subs = [self.create_subscription(self._cam_args[0], t, self.on_cam, self._cam_args[1]) for t in CAM_TOPICS]

    def cam_tick(self):
        t = time.time()
        late = [w for w in self.cam_wait if t - w[0] >= PHOTO_WAIT]
        if late:
            self.cam_wait = [w for w in self.cam_wait if t - w[0] < PHOTO_WAIT]
            for _, folder, name, done in late:                 # 영상이 안 옴 → 이유만 남김
                done(*self.write_photo(folder, name))
        if self.cam_subs and not self.cam_wait and t - self.cam_req_t >= CAM_HOLD:
            for sub in self.cam_subs:
                self.destroy_subscription(sub)
            self.cam_subs = []

    def write_photo(self, folder, name):
        """마지막 손목 카메라 영상을 folder/name.jpg 로. 반환 (경로 또는 None, 영상 나이 s 또는 None, 안 남긴 이유)."""
        age = time.time() - self.cam_t if self.cam_jpeg else None
        path, msg = None, ""
        if age is None or age > PHOTO_MAX_AGE:
            msg = "카메라 영상 없음" if age is None else f"영상이 {age:.0f}초 전 것이라 안 남김"
        else:
            try:
                os.makedirs(folder, exist_ok=True)
                path = os.path.join(folder, name + ".jpg")
                with open(path, "wb") as f:
                    f.write(self.cam_jpeg)
            except OSError as e:
                path, msg = None, f"저장 실패: {e}"
        return path, age, msg

    def save_stage_photo(self, i, moment, s):
        """12-30 chan: 공정 i (0~3) 의 시작·하는 중·완료 사진 한 장 → stage_photos."""
        pct = None
        try:
            pct = int(P.stage_progress(s, None)[i])
        except Exception:                                      # noqa: BLE001  진행도를 못 구해도 사진은 남김
            pass
        name = f"stage{i + 1}_{moment}_{time.strftime('%Y%m%d_%H%M%S')}_r{self.run_id or 0}"
        ts, rid, act = now(), self.run_id, s.get("action") or ""

        def done(path, age, msg):
            self.db.execute("INSERT INTO stage_photos (ts, run_id, stage, moment, progress, path, img_age_s, action, msg) "
                            "VALUES (?,?,?,?,?,?,?,?,?)",
                            (ts, rid, i + 1, moment, pct, path, None if age is None else round(age, 2), act, msg))
        self.shoot(self.stage_photo_dir, name, done)

    def log_stage_photos(self, s, p):
        """12-30 chan: 공정 칸이 진행 중이 된 순간 '시작', 진행도 50% 또는 60초 뒤 '하는 중', 완료가 된 순간 '완료'.
        건너뛴 공정(대기 → 완료)은 안 찍음. 알람 뒤 다시 진행이면 새 시작으로 보지 않음."""
        cur = s.get("stage_st") or []
        old = p.get("stage_st") or [P.S_WAIT] * len(cur)
        for i in range(min(4, len(cur))):
            was = old[i] if i < len(old) else P.S_WAIT
            if cur[i] == P.S_DOING and was != P.S_DOING:
                if was != P.S_ALARM or i not in self.stage_shot:
                    self.stage_shot[i] = {"t0": time.time(), "mid": False}
                    self.save_stage_photo(i, "start", s)
            elif cur[i] == P.S_DOING and i in self.stage_shot and not self.stage_shot[i]["mid"]:
                try:
                    pct = P.stage_progress(s, None)[i]
                except Exception:                              # noqa: BLE001
                    pct = 0
                if pct >= STAGE_MID_PCT or time.time() - self.stage_shot[i]["t0"] >= STAGE_MID_S:
                    self.stage_shot[i]["mid"] = True
                    self.save_stage_photo(i, "mid", s)
            elif cur[i] == P.S_DONE and was in (P.S_DOING, P.S_ALARM):
                self.stage_shot.pop(i, None)
                self.save_stage_photo(i, "done", s)

    def save_stock_photo(self, t):
        """12-29 chan: 재고 측정이 끝난 순간 마지막 카메라 영상을 jpg 로. 경로를 stock_photos 에."""
        rid, meas = self.run_id, self.stock_meas

        def done(path, age, msg):
            self.db.execute("INSERT INTO stock_photos (ts, run_id, meas, path, img_age_s, msg) VALUES (?,?,?,?,?,?)",
                            (t, rid, meas, path, None if age is None else round(age, 2), msg))
        self.shoot(self.photo_dir, f"stock_{time.strftime('%Y%m%d_%H%M%S')}_{meas}", done)

    def log_stock(self, s, p):
        """12-28 chan: 재고 측정이 끝난 순간(measuring True → False) 칸별 개수·높이 한 벌."""
        st, pst = s.get("stock") or {}, p.get("stock") or {}
        if st.get("measuring") and not pst.get("measuring"):
            self.stock_state0 = s.get("state")          # 12-29 chan (버그 26): 측정을 시작할 때 상태
        if not (pst.get("measuring") and not st.get("measuring")):
            return
        counts, heights = st.get("counts") or [], st.get("heights") or []
        measured, failed = st.get("measured") or [], st.get("failed") or []
        pick = lambda v, i: v[i] if i < len(v) else None      # noqa: E731
        cut = s.get("state") == P.ESTOP or (s.get("state") == P.STOPPED and getattr(self, "stock_state0", None) != P.STOPPED)
        if cut:
            # 12-29 chan (버그 26): 측정 중 정지·비상정지·알람 → 끝난 측정이 아님. 개수·사진을 남기지 않고 사건만
            self.event("WARN", "stock", f"재고 측정 중단 ({P.STATE_TEXT.get(s.get('state'), s.get('state'))}) → 측정값 저장 안 함")
            return
        if measured and not any(measured) and not any(failed):      # measured 를 안 보내는 옛 노드는 그대로
            # 12-30 chan (2차 점검 26): 한 칸도 안 재고 실패 표시도 없음 = 측정한 것이 없음 → 성공 100%·0장으로 세지 않게 사건만
            self.event("WARN", "stock", "재고 측정이 끝났지만 잰 칸이 없음 → 측정값 저장 안 함")
            return
        self.stock_meas += 1
        t = now()
        self.save_stock_photo(t)                               # 12-29 chan
        for i in range(max(len(counts), len(heights))):
            self.db.execute("INSERT INTO stock_counts (ts, run_id, meas, slot, count, height_mm, measured, failed) "
                            "VALUES (?,?,?,?,?,?,?,?)",
                            (t, self.run_id, self.stock_meas, i + 1, pick(counts, i), pick(heights, i),
                             None if pick(measured, i) is None else int(bool(pick(measured, i))),
                             None if pick(failed, i) is None else int(bool(pick(failed, i)))))

    def log_resume(self, s):
        """12-28 chan: 정지 후 이어서 할 곳이 생기거나 바뀔 때 (작업 노드를 끄면 메모리에서 사라지므로 DB 에 남김)."""
        r = s.get("resume")
        key = json.dumps(r, sort_keys=True) if r else None
        if key == self.resume_key:
            return
        self.resume_key = key
        if not r:
            return
        stg = r.get("stage")
        self.db.execute("INSERT INTO resume_points (ts, run_id, state, stage, cell, raw) VALUES (?,?,?,?,?,?)",
                        (now(), self.run_id, s.get("state"),
                         P.STAGES[stg] if isinstance(stg, int) and 0 <= stg < 4 else str(stg), r.get("cell"), key))

    def insp_rid(self, m, default=None):
        """검사 결과가 붙을 시공 번호: 그 검사가 시작될 때의 시공 (모르면 지금 기준)."""
        rid = getattr(self, "insp_run", {}).get(m.get("seq"))
        return rid if rid is not None else (default if default is not None else self.run_for_result())

    def run_for_result(self):
        """12-29 chan (버그 25): 완료 뒤 자동 ④ 처럼 새 시공이 시작되기 전 결과는 끝난 그 시공에 붙임."""
        return self.run_id if self.run_id is not None else self.last_run

    def update_blocks(self, s):
        rid = self.run_id if self.run_id is not None else (self.last_run if s.get("state") == P.DONE else None)
        if rid is None or not s.get("plan"):
            return
        order = {idx: n + 1 for n, idx in enumerate(P.plan_order(s["plan"]))}
        cells, dz, judge = s["place"]["cells"], s["inspect"]["dz"], s["inspect"]["judge"]
        for i, c in enumerate(cells):
            key = (c, dz[i], judge[i])
            if c == P.CELL_WAIT and dz[i] is None or self.blocks.get(i) == key:
                continue
            self.blocks[i] = key
            self.db.execute(
                "INSERT INTO block_results (run_id, cell, install_no, state, dz_mm, judge, updated_at) "
                "VALUES (?,?,?,?,?,?,?) ON CONFLICT(run_id, cell) DO UPDATE SET "
                "state=excluded.state, dz_mm=excluded.dz_mm, judge=excluded.judge, updated_at=excluded.updated_at",
                (rid, i, order.get(i), CELL_TEXT.get(c, str(c)), dz[i], JUDGE_TEXT.get(judge[i], ""), now()))

    # ------------------------------------------------------------------ 주기 작업
    def sample(self):
        s = self.status if time.time() - self.status_time < LINK_TIMEOUT else None
        if not s and not self.joints:
            return
        if s and s["state"] in (P.IDLE, P.READY, P.DONE) and self.run_id is None:
            return                                      # 작업이 없을 때는 저장하지 않음
        j = self.joints or [None] * 6
        stage = P.STAGES[s["stage"]] if s and 0 <= s["stage"] < 4 else ""
        m = self.mon if time.time() - self.mon_time < MONITOR_STALE else {}
        six = lambda v: list(v[:6]) if v and len(v) >= 6 else [None] * 6          # noqa: E731
        fv = m.get("force_vec") if m.get("force_vec") and len(m["force_vec"]) >= 3 else [None] * 3
        row = ([now(), self.run_id, s["state"] if s else "", stage, *j,
                s["force"] if s else None, s["height"] if s else None, m.get("robot_state"), *six(self.jvel),
                *fv[:3], m.get("force"), m.get("force_rel"), *six(m.get("ext_torque")), *six(m.get("jts")),
                *six(m.get("tcp")), *(P.stage_progress(s, None) if s else [None] * 4)])
        self.db.execute(f"INSERT INTO robot_samples ({', '.join(SAMPLE_COLS)}) VALUES ({','.join('?' * len(SAMPLE_COLS))})",
                        row)

    def check_link(self):
        ok = time.time() - self.status_time < LINK_TIMEOUT
        if ok != self.link_ok:
            self.event("INFO" if ok else "ERROR", "link", "작업 노드 연결됨" if ok else "작업 노드 연결 끊김")
            self.link_ok = ok

    def close(self):
        self.event("INFO", "system", "DB 기록 노드 종료")
        self.db.commit()
        self.db.close()


def main(args=None):
    rclpy.init(args=args)
    node = DbLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
