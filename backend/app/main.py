"""C-1 관제 웹 백엔드 (읽기 전용, 노션 N5 /paving_web).

2차 (12-28 chan, 사용자 "웹 UI도 단순히 볼 수 있게, 기능 추가된 것들만 모니터링할 수 있게"):
  1차 웹(c-1 저장소, 같은 작성자)을 그대로 가져와 2차 paving_hmi.protocol 로 돌림 + 2차에서 더한 기능 모니터링:
  snapshot.extra = 남은 시간(ETA, HMI 와 같은 eta.py·eta_sim 계산) · 음성 안내(TTS) · 음성 명령(STT) · 블록 불량 ·
  중단 지점 · 로그인 사용자. 받는 곳: /paving/hmi_log (kind=tts·eta, [음성] 로그), /paving/block_defect, /paving/cmd.
  /api/runs/<번호> 에 2차 DB 표(재고 측정·평탄화 높이 지도·검사 회차·음성 안내·남은 시간 결과·중단 지점·블록 불량) 추가.
  실행: ws_cobot2 를 빌드·source 한 뒤 python3 backend/app/main.py (명령 경로는 여전히 없음).
  CCTV (12-28 chan, 사용자 "CCTV 는 UI 에, 거기서 사람이 발견되면 HMI 에 알려 줌"): Logi 카메라 + YOLOv8n(COCO 사람)을
  웹이 직접 돌려 화면은 GET /cctv.mjpg (·/cctv.jpg), 결과는 /paving/cctv 로 보냄 → HMI 가 일시정지·알람창·TTS.
  ultralytics 가 있는 ~/.venvs/yolo/bin/python 으로 켜야 감지됨 (없으면 화면만). -p cctv:=false 로 끔, -p cctv_device:=0,
  -p cctv_zone:="[x1,y1,x2,y2,...]" (0~1, 접근 제한 구역). 웹이 HMI 에 보내는 건 이 알림 하나뿐 (로봇 명령은 여전히 없음).

ROS 2 노드로 /paving/status, /paving/cmd, /dsr01/joint_states 를 받아 브라우저에 전달한다.
화면 파일은 frontend/src 에 있고, 이 서버가 그대로 내려 준다. 명령을 보내는 경로는 없다.

  GET /, /app.js, /style.css  화면 (frontend/src)
  GET /api/snapshot          지금 상태 JSON (W1)
  GET /events                실시간 갱신 SSE (W2 대체: websockets 미설치). 끊기면 브라우저가 다시 연결
  GET /api/results           마지막으로 끝난 작업의 칸별 단차·판정 CSV (?format=json 이면 JSON) (W3)
  GET /api/alarms            알람·사용자 선택 이력 JSON
  GET /history               작업 이력 화면 (frontend/src/history.html)
  GET /api/runs              지난 시공 목록 JSON (DB 기록 노드 paving_db_logger 의 SQLite 를 읽기 전용으로 엶)
  GET /api/runs/<번호>        시공 1회 상세: 칸별 결과, 알람과 작업자 선택, 주요 이벤트, 로봇 데이터 요약
  GET /api/runs/<번호>/blocks.csv   칸별 결과 CSV
  GET /api/runs/<번호>/samples.csv  로봇 데이터(관절 6축, 힘, 툴 높이) CSV

실행 (1차: ws_cobot1, 2차: ws_cobot2 를 빌드하고 source 한 뒤, paving_hmi.protocol 을 쓴다):
  python3 backend/app/main.py                       # http://<노트북 IP>:8000
  python3 backend/app/main.py --ros-args -p port:=8077 -p host:=127.0.0.1
웹이 끊겨도 작업은 계속된다 (E15).
변경 (2026-12-15, chan): 2D 작업장 (사용자 "웹 UI 에도 움직이는 거, 전부 2D 로"). snapshot.cell2d =
  작업장 실측 배치(벽·인도·도로·적재대·받침·설치 칸, HMI real3d 와 같은 값) + 로봇 팔 관절 위치(관절값 순기구학) + 날 끝(TCP 281)
  + 그리퍼·스크래퍼·블록 쥔 상태 + 평탄화 잰 점(HMI 와 같은 ProbeRecorder). 화면은 위에서 본 그림·평탄화 단면 (frontend/src/app.js)
변경 (2026-12-14, chan): 작업 이력 화면 /history 와 /api/runs 추가. DB 경로는 -p db_path:= (기본은 DB 기록 노드와 같은
  ~/ws_cobot_pjt/paving_logs/paving.db). 웹은 DB 를 읽기만 한다 (mode=ro). 공정별 진행도 snapshot.stage_pct 추가.
변경 (2026-12-13, chan): 단차 검사 노드 /paving/inspect_result·/paving/inspect_decision 도 받아
  snapshot 의 insp_meas·insp_ok 와 이벤트 이력에 넣는다 (화면은 칸 맵·알람에 표시).
"""
import csv
import io
import json
import math
import os
import re
import sqlite3
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from paving_hmi import protocol as P

LINK_TIMEOUT = 1.0
DEFAULT_STATIC = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "frontend", "src"))
STATIC = {"/": ("index.html", "text/html; charset=utf-8"),
          "/index.html": ("index.html", "text/html; charset=utf-8"),
          "/app.js": ("app.js", "text/javascript; charset=utf-8"),
          "/style.css": ("style.css", "text/css; charset=utf-8"),
          "/history": ("history.html", "text/html; charset=utf-8"),
          "/history.html": ("history.html", "text/html; charset=utf-8"),
          "/history.js": ("history.js", "text/javascript; charset=utf-8")}
DEFAULT_DB = "~/ws_cobot_pjt/paving_logs/paving.db"   # paving_db_logger 기본 db_path 와 같게
RUN_PATH = re.compile(r"^/api/runs/(\d+)(/blocks\.csv|/samples\.csv)?$")
# 이력 화면에 보일 이벤트 종류 (action·link 는 너무 많아서 뺌)
HIST_KINDS = ("run", "state", "stage", "alarm", "command")


class History:
    """DB 기록 노드가 쓰는 SQLite 를 읽기 전용으로 열어 작업 이력을 돌려준다 (쓰는 쪽과 동시에 열어도 됨)."""

    def __init__(self, path):
        self.path = os.path.expanduser(path)

    def query(self, sql, args=()):
        if not os.path.isfile(self.path):
            raise FileNotFoundError(f"DB 없음: {self.path} (DB 기록 노드 paving_db_logger 가 켜져 있어야 쌓임)")
        con = sqlite3.connect(f"file:{self.path}?mode=ro", uri=True, timeout=2.0)
        try:
            con.row_factory = sqlite3.Row
            return [dict(r) for r in con.execute(sql, args)]
        finally:
            con.close()

    def runs(self):
        rows = self.query(
            "SELECT r.id, r.started_at, r.ended_at, r.result, r.plan, r.ok, r.fail, r.skip, r.duration_s, "
            "(SELECT COUNT(*) FROM alarms a WHERE a.run_id = r.id) AS alarms, "
            "(SELECT COUNT(*) FROM block_results b WHERE b.run_id = r.id AND b.judge IN ('합격', '통과(작업자)')) AS pass_n, "
            "(SELECT COUNT(*) FROM block_results b WHERE b.run_id = r.id AND b.judge = '불합격') AS fail_n "
            "FROM runs r ORDER BY r.id DESC LIMIT 200")
        for r in rows:
            r["plan"] = json.loads(r["plan"]) if r["plan"] else None
        return rows

    def run(self, rid):
        run = self.query("SELECT * FROM runs WHERE id = ?", (rid,))
        if not run:
            return None
        run = run[0]
        for k in ("plan", "calib"):
            run[k] = json.loads(run[k]) if run[k] else None
        q = ",".join("?" * len(HIST_KINDS))
        alarms = self.query("SELECT raised_at, cleared_at, code, message, action, stage FROM alarms "
                            "WHERE run_id = ? ORDER BY id", (rid,))
        for a in alarms:                       # 예전 기록에 키(refill 등)로 남은 선택을 버튼 글자로
            a["action"] = P.ACTIONS.get(a["action"], a["action"])
        return {
            "run": run,
            "blocks": self.query("SELECT install_no, state, dz_mm, judge, updated_at FROM block_results "
                                 "WHERE run_id = ? ORDER BY install_no", (rid,)),
            "alarms": alarms,
            "events": self.query(f"SELECT ts, level, kind, message FROM events WHERE run_id = ? "
                                 f"AND (kind IN ({q}) OR level != 'INFO') AND message != '[작업자] heartbeat' "   # 예전 DB 에 남은 연결 신호 제외
                                 f"ORDER BY id LIMIT 2000", (rid, *HIST_KINDS)),
            "samples": self.query(
                "SELECT COUNT(*) AS n, MIN(j3) AS j3_min, MAX(j3) AS j3_max, MAX(ABS(j6)) AS j6_abs_max, "
                "MAX(force_n) AS force_max" + self._opt_cols(
                    ", MAX(force_rel) AS force_rel_max, "
                    "MAX(MAX(ABS(tq1)), MAX(ABS(tq2)), MAX(ABS(tq3)), MAX(ABS(tq4)), MAX(ABS(tq5)), MAX(ABS(tq6))) AS tq_max")
                + " FROM robot_samples WHERE run_id = ?", (rid,))[0],
            # 걸린 시간 (2026-12-14): 단계별·칸별. 예전 DB 에는 표가 없을 수 있음
            "cycles": self._cycles(rid),
            "extras": self._extras(rid),       # 12-28 chan: 2차 DB 표
        }

    def _has(self, sql):
        try:
            self.query(sql)
            return True
        except sqlite3.Error:
            return False

    def _opt_cols(self, extra):
        """robot_samples 에 2026-12-14 칸이 있으면 extra 를 붙임 (예전 DB 호환)."""
        return extra if self._has("SELECT force_rel, tq1 FROM robot_samples LIMIT 0") else ""

    def _cycles(self, rid):
        if not self._has("SELECT 1 FROM cycle_times LIMIT 0"):
            return []
        return self.query("SELECT kind, name, started_at, ended_at, duration_s FROM cycle_times "
                          "WHERE run_id = ? ORDER BY id", (rid,))

    EXTRA_SQL = {   # 12-28 chan: 2차 DB 표 (db_logger.py). 표가 없는 예전 DB 는 빈 목록
        "stock": "SELECT meas, slot, count, height_mm, measured, failed FROM stock_counts WHERE run_id = ? ORDER BY id",
        "flat": "SELECT ts, tag, state, n_pts, n_ok, z_min, z_max, z_sd FROM flat_maps WHERE run_id = ? ORDER BY id",
        "rounds": "SELECT round, install_no, cell, dz_mm, judge, reason FROM inspect_rounds WHERE run_id = ? ORDER BY id",
        "tts": "SELECT ts, text, played, why FROM announcements WHERE run_id = ? ORDER BY id",
        "eta": "SELECT ts, first_s, took_s, mae_s, learned, saved FROM eta_results WHERE run_id = ? ORDER BY id",
        "resume": "SELECT ts, state, stage, cell FROM resume_points WHERE run_id = ? ORDER BY id",
        "defects": "SELECT ts, slot, layer, judge, method, score, action FROM block_defects WHERE run_id = ? ORDER BY id",
        "cctv": "SELECT ts, event, n, state FROM cctv_events WHERE run_id = ? ORDER BY id",
    }

    def _extras(self, rid):
        out = {}
        for k, sql in self.EXTRA_SQL.items():
            try:
                out[k] = self.query(sql, (rid,))
            except sqlite3.Error:
                out[k] = []
        return out

    def csv(self, rid, kind):
        buf = io.StringIO()
        w = csv.writer(buf)
        if kind == "blocks":
            cols = ["install_no", "state", "dz_mm", "judge", "updated_at"]
            rows = self.query("SELECT * FROM block_results WHERE run_id = ? ORDER BY install_no", (rid,))
        else:       # 로봇 데이터: 있는 칸 전부 (관절·속도·힘·외력·토크 센서·TCP·진행도, 2026-12-14)
            rows = self.query("SELECT * FROM robot_samples WHERE run_id = ? ORDER BY id", (rid,))
            cols = [c for c in (rows[0].keys() if rows else ["ts"]) if c not in ("id", "run_id")]
        w.writerow(cols)
        for r in rows:
            w.writerow(["" if r[c] is None else r[c] for c in cols])
        return "\ufeff" + buf.getvalue()


class DashNode(Node):
    def __init__(self):
        super().__init__("paving_web")
        self.host = str(self.declare_parameter("host", "0.0.0.0").value)
        self.port = int(self.declare_parameter("port", 8000).value)
        self.static_dir = str(self.declare_parameter("static_dir", DEFAULT_STATIC).value)
        self.history = History(str(self.declare_parameter("db_path", DEFAULT_DB).value))
        self.create_subscription(String, P.STATUS_TOPIC, self.on_status, 10)
        self.create_subscription(String, P.CMD_TOPIC, self.on_cmd, 10)
        self.create_subscription(JointState, P.JOINT_TOPIC, self.on_joint, 10)
        self.create_subscription(String, "/paving/flat_status", self.on_flat_status,      # 평탄화 노드 상태 (2D 작업장, 12-15)
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.q_deg, self.flat_st, self.layout2d, self.probe = None, {}, None, None
        # 12-29 chan: ② 평탄화 v2 답 (인도별 쓴 횟수·최대 차이·합격). HMI flat_v2 와 같은 토픽
        self.create_subscription(String, "/paving/flat_result", self.on_flat_v2,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.flat_v2 = {"rid": None, "areas": {}, "cur": None}
        # 12-16 chan: 다짐판 노드 상태 (② 다지기) → 단면에 다짐판·자리
        self.create_subscription(String, "/paving/tamp_status", self.on_tamp_status,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.tamp_st = {}
        try:                                    # 평탄화 노드 로그의 잰 점 값 (HMI 와 같게, ProbeRecorder.on_log)
            from rcl_interfaces.msg import Log
            self.create_subscription(Log, "/rosout", self.on_rosout, 100)
        except ImportError:
            pass
        self.create_subscription(String, P.STOCK_TOPIC, self.on_stock,       # 재고 측정 결과
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.stock_meas, self.stock_time, self.stock_seen = None, 0.0, None
        self.create_subscription(String, P.INSPECT_TOPIC, self.on_inspect,   # 단차 검사 노드 결과
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, P.INSPECT_DECISION_TOPIC, self.on_insp_decision, 10)
        # 12-28 chan: ④ 깊이 단차 그림 (HMI 가 결과 파일을 읽어 보냄). 크기가 커서 snapshot 에는 seq 만, 값은 /api/depth
        self.depth_json, self.depth_seq = None, 0
        if hasattr(P, "DEPTH_VIEW_TOPIC"):
            self.create_subscription(String, P.DEPTH_VIEW_TOPIC, self.on_depth,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.insp_meas, self.insp_time, self.insp_seen, self.insp_ask = None, 0.0, None, None
        self.insp_notes = set()
        # 12-28 chan: 2차 추가 기능 모니터링
        self.create_subscription(String, P.HMI_LOG_TOPIC, self.on_hmi_log, 100)
        self.create_subscription(String, P.DEFECT_TOPIC, self.on_defect, 50)
        self.tts, self.voice, self.defects = deque(maxlen=20), deque(maxlen=20), deque(maxlen=30)
        self.defect_n = {"defect": 0, "ok": 0, "unknown": 0}
        self.user, self.eta, self.eta_key, self.eta_r, self.eta_last = None, None, None, None, None
        self.feta, self.ieta, self.insp_t0, self.insp_did = None, None, None, None      # 12-30 chan: ②·④ 남은 시간 (HMI 와 같게)
        self.eta_hmi, self.eta_hmi_time = None, 0.0     # 12-30 chan: HMI 가 보낸 남은 시간 (있으면 이것을 그대로 씀)
        self.create_subscription(String, P.ETA_TOPIC, self.on_eta_hmi, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        # 12-28 chan: CCTV (카메라·사람 감지는 별도 스레드, 결과는 /paving/cctv)
        self.cctv_pub = self.create_publisher(String, P.CCTV_TOPIC, 10)
        self.cctv_d, self.cctv_jpg, self.cctv_seq, self.cctv_hist = None, None, 0, deque(maxlen=20)
        self.cctv_cond = threading.Condition()
        if bool(self.declare_parameter("cctv", True).value):
            zone = list(self.declare_parameter("cctv_zone", [0.05, 0.05, 0.95, 0.05, 0.95, 0.95, 0.05, 0.95]).value)
            from rcl_interfaces.msg import ParameterDescriptor
            dev = self.declare_parameter("cctv_device", 0, ParameterDescriptor(dynamic_typing=True)).value   # 번호 또는 영상 경로
            threading.Thread(target=self.cctv_loop, args=(dev, zone,
                                                          float(self.declare_parameter("cctv_hz", 5.0).value)),
                             daemon=True).start()
        self.lock = threading.Lock()
        self.status, self.status_time, self.joint_time = None, 0.0, 0.0
        self.hmi_time = 0.0                  # 12-30 chan (사용자 "HMI 연결 표시등"): HMI 가 보낸 마지막 연결 신호(heartbeat) 시각
        self.events = deque(maxlen=300)      # 알람·상태·사용자 선택 이력
        self.last_alarm_id = None
        self.last_state = None
        self.last_result = None              # 마지막으로 끝난(DONE) 작업 결과
        self.result_time = None

    # ------------------------------------------------------------------ ROS
    def add_event(self, level, text, by_user=False):
        self.events.append({"t": time.strftime("%H:%M:%S"), "level": level, "text": text, "by_user": by_user})

    def on_stock(self, msg):
        try:
            m = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        with self.lock:
            self.stock_meas, self.stock_time = m, time.time()
            key = (m.get("seq"), m.get("state"))
            if key != self.stock_seen and m.get("seq", 0) > 0:
                self.stock_seen = key
                if m.get("state") == "measuring":
                    self.add_event("INFO", "재고 측정 시작")
                elif m.get("state") == "done":
                    txt = " · ".join(f"{i + 1}번 {'실패' if f else f'{c}개'}"
                                     for i, (c, f) in enumerate(zip(m["counts"], m["failed"])))
                    self.add_event("WARN" if any(m["failed"]) else "INFO",
                                   f"재고 측정 결과: {txt} · 합계 {m['total']}개")

    def on_depth(self, msg):
        with self.lock:
            self.depth_json, self.depth_seq = msg.data, self.depth_seq + 1

    def on_inspect(self, msg):
        try:
            m = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        with self.lock:
            self.insp_meas, self.insp_time = m, time.time()
            key = (m.get("seq"), m.get("state"))
            if key != self.insp_seen and m.get("seq", 0) > 0:
                self.insp_seen = key
                if m.get("state") == "measuring":
                    self.add_event("INFO", "단차 검사 시작")
                elif m.get("state") == "done":
                    self.add_event("INFO", "단차 검사 끝")
            for i, note in enumerate(m.get("notes") or []):          # 두드려 넣기 불가·실패 메모
                st = (m.get("status") or [None] * (i + 1))[i]
                key = (m.get("seq"), i, note)
                if note and key not in self.insp_notes:
                    self.insp_notes.add(key)
                    no = {idx: k + 1 + m.get("no_offset", 0) for k, idx in enumerate(P.install_order(m["rows"], m["cols"]))}
                    self.add_event("INFO" if st == "PASS" else "WARN", f"단차 검사 {no.get(i, '?')}번 칸: {note}")
            a = m.get("ask")
            if a and a.get("id") != self.insp_ask:
                self.insp_ask = a.get("id")
                self.add_event("WARN", f"단차 검사 질문: {a.get('msg')}")

    # ------------------------------------------------------------------ 2차 추가 기능 (12-28 chan)
    def on_hmi_log(self, msg):
        try:
            m = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        t = time.strftime("%H:%M:%S")
        with self.lock:
            if m.get("user"):
                self.user = m["user"]
            kind, text = m.get("kind"), str(m.get("text", ""))
            if kind == "tts":
                self.tts.append({"t": t, "text": text, "played": bool(m.get("played")), "why": m.get("why", "")})
            elif kind == "eta":
                self.eta_last = {"t": t, "text": text, "first": m.get("first"), "took": m.get("took"), "mae": m.get("mae")}
            elif text.startswith("[음성"):                  # HMI 음성 명령·음성 계획 로그
                self.voice.append({"t": t, "text": text, "level": m.get("level", "INFO")})

    def on_defect(self, msg):
        try:
            d = json.loads(msg.data)
            text = P.defect_text(d)
        except (json.JSONDecodeError, KeyError, TypeError, ValueError):
            return
        with self.lock:
            j = d.get("judge")
            if j in self.defect_n:
                self.defect_n[j] += 1
            self.defects.append({"t": time.strftime("%H:%M:%S"), "judge": j, "text": text})
            self.add_event("WARN" if j == "defect" else "INFO", text)

    def cctv_loop(self, device, zone, hz):
        """12-28 chan: CCTV 스레드. 프레임마다 결과를 /paving/cctv 로 보내고(HMI 가 받음) 화면은 /cctv.mjpg 로."""
        try:
            from paving_hmi.cctv import CctvWorker
            w = CctvWorker(device=device, zone=zone)
        except Exception as e:                       # noqa: BLE001  cv2 없음 등 → CCTV 만 없이 웹은 뜸
            self.cctv_d = {"ok": False, "intrude": False, "msg": f"CCTV 못 켬: {type(e).__name__}: {e}"[:200]}
            self.get_logger().error(self.cctv_d["msg"])
            return
        if w.msg:
            self.get_logger().warn(f"CCTV: {w.msg}")
        self.get_logger().info(f"CCTV 켜짐: 카메라 {w.dev}, 모델 {w.model_path}, 구역 {w.zone}")
        period, prev = 1.0 / max(hz, 0.5), False
        while rclpy.ok():
            t0 = time.monotonic()
            try:
                d, jpg = w.step()
            except Exception as e:                   # noqa: BLE001
                d, jpg = {"t": time.time(), "ok": False, "intrude": False, "msg": f"CCTV 오류: {e!r}"[:200]}, None
            self.cctv_pub.publish(String(data=json.dumps(d, ensure_ascii=False)))
            with self.lock:
                self.cctv_d = d
                if d["intrude"] != prev:
                    prev = d["intrude"]
                    txt = f"[CCTV] {P.CCTV_ALARM} ({d.get('n_zone', 0)}명) → HMI 에 알림" if prev else "[CCTV] 작업구역 근처에 사람 없음"
                    self.add_event("WARN" if prev else "INFO", txt)
                    self.cctv_hist.append({"t": time.strftime("%H:%M:%S"), "in": prev, "n": d.get("n_zone", 0)})
            if jpg is not None:
                with self.cctv_cond:
                    self.cctv_jpg, self.cctv_seq = jpg, self.cctv_seq + 1
                    self.cctv_cond.notify_all()
            time.sleep(max(0.0, period - (time.monotonic() - t0)))
        w.close()

    def eta_update(self, s):
        """HMI update_eta 와 같은 계산 (eta.py + paving_task.eta_sim). 못 하면 이유 문구."""
        try:
            from paving_hmi import eta as ETA
            from paving_task import eta_sim as ETA_SIM
        except Exception as e:                       # noqa: BLE001
            return {"text": f"남은 시간 계산 못 함 ({type(e).__name__})", "top": ""}
        if self.eta is None:
            self.eta = ETA.Eta.load()
        plan = s.get("plan") if s else None
        if not plan:
            return {"text": "계획 없음", "top": ""}
        key = (json.dumps(plan, sort_keys=True), s.get("speed_pct"))
        if key != self.eta_key:
            self.eta_key = key
            self.insp_did = None                       # 새 계획 → ④ 다시 더함
            try:
                self.eta.set_sim(ETA_SIM.simulate(plan, (s.get("stock") or {}).get("counts"),
                                                  float(s.get("speed_pct") or 100.0)))
            except Exception as e:                   # noqa: BLE001  ETA 가 웹을 멈추면 안 됨
                self.eta.sim = None
                self.get_logger().warn(f"남은 시간 계산 실패: {e!r}")
        r = self.eta.update(s, time.monotonic())
        try:                                         # 12-30 chan (사용자 "hmi 랑 UI 랑 예상 시간이 달라"): HMI 처럼 ②·④ 를 더함
            r = self.eta_insp(self.eta_flat(r, s, plan, ETA), s, plan, ETA)
        except Exception as e:                       # noqa: BLE001  ETA 가 웹을 멈추면 안 됨
            self.get_logger().warn(f"②·④ 남은 시간 계산 실패: {e!r}")
        return {"text": ETA.text(r), "top": ETA.top_text(r), "mode": (r or {}).get("mode"),
                "remain": (r or {}).get("remain"), "lo": (r or {}).get("lo"), "hi": (r or {}).get("hi")}

    # HMI hmi_main.flat_eta_apply 와 같음: ② 가 켜져 있고 설치가 아직이면 FlatEta 로 ② 남은 시간 (끝난 인도 0, 하는 중이면 쓴 만큼 빼고)
    def eta_flat(self, r, s, plan, ETA):
        steps = plan.get("steps") or [True] * 4
        if not r or len(steps) < 2 or not steps[1] or (s.get("ok", 0) + s.get("skip", 0)) > 0:
            return r
        if self.feta is None:
            self.feta = ETA.FlatEta.load()
        names, areas = P.plan_areas(plan), self.flat_v2["areas"]
        if names and all((areas.get(a) or {}).get("state") in ("pass", "fail") for a in names):
            return r
        sec = 0.0
        for a in names:
            x = areas.get(a) or {}
            if x.get("state") in ("pass", "fail", "ended"):
                continue
            sec += self.feta.area(x.get("limit") or plan.get("passes"), x.get("strokes") or 0 if x.get("state") == "run" else 0)
        return ETA.with_flat(r, sec)

    # HMI hmi_main.insp_eta_apply 와 같음: ④ 재는 중이면 남은 만큼, 아직이면 인도 수 × 한 번 (InspEta). 이번 실행에서 ④ 를 이미 했으면 안 더함
    def eta_insp(self, r, s, plan, ETA):
        if not r:
            return r
        if self.ieta is None:
            self.ieta = ETA.InspEta.load()
        m = self.insp_meas or {}
        alive = time.time() - self.insp_time < P.INSPECT_LINK_TIMEOUT
        if alive and m.get("state") in ("measuring", "deciding"):
            self.insp_t0 = self.insp_t0 or time.monotonic()
            return ETA.with_inspect(r, self.ieta.remain(1, time.monotonic() - self.insp_t0), True)
        if self.insp_t0 is not None:
            self.insp_t0, self.insp_did = None, s.get("run_id") or True     # ④ 끝남 → 이번 실행은 더하지 않음
        steps = plan.get("steps") or [True] * 4
        done_in_run = any(v is not None for v in ((s.get("inspect") or {}).get("dz") or []))
        if steps[3] and not done_in_run and not self.insp_did and s.get("state") != P.DONE:
            return ETA.with_inspect(r, self.ieta.remain(len(P.plan_areas(plan))))
        return r

    def on_eta_hmi(self, msg):
        try:
            m = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if isinstance(m, dict) and m.get("text") is not None:
            with self.lock:
                self.eta_hmi, self.eta_hmi_time = m, time.time()

    ETA_HMI_FRESH_S = 5.0                                   # HMI 값이 이보다 오래되면 (HMI 꺼짐) 웹이 직접 계산한 값

    def eta_shown(self):
        """12-30 chan (사용자 "hmi 에서 시간 발행하고 UI 는 받아서"): HMI 값이 살아 있으면 그대로, 아니면 웹 계산 (글자에 표시)."""
        if self.eta_hmi and time.time() - self.eta_hmi_time < self.ETA_HMI_FRESH_S:
            return dict(self.eta_hmi, src="hmi")
        if self.eta_r:
            return dict(self.eta_r, src="web", text=(self.eta_r.get("text") or "") + " (HMI 연결 없음 · 웹 계산)")
        return None

    def extra(self):
        s = self.status or {}
        n = self.defect_n
        judged = n["defect"] + n["ok"]
        return {"eta": self.eta_shown(), "eta_last": self.eta_last, "tts": list(self.tts)[-8:][::-1],
                "voice": list(self.voice)[-6:][::-1], "user": self.user,
                "defects": {"n": dict(n), "rate": round(100.0 * n["defect"] / judged, 1) if judged else None,
                            "last": list(self.defects)[-6:][::-1]},
                "resume": s.get("resume"), "stock": s.get("stock"),
                "cctv": ({k: self.cctv_d.get(k) for k in ("ok", "intrude", "n_zone", "n_all", "fps", "msg")}
                         | {"hist": list(self.cctv_hist)[-5:][::-1]}) if self.cctv_d else None}

    def on_insp_decision(self, msg):
        try:
            d = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        with self.lock:
            ch = d.get("choice")
            self.add_event("WARN", f"단차 검사 {d.get('cell')}번 칸: {P.ACTIONS.get(ch, ch)}", by_user=True)

    def on_joint(self, msg):
        self.joint_time = time.time()
        d = dict(zip(msg.name, msg.position))
        try:
            self.q_deg = [math.degrees(d[f"joint_{i}"]) for i in range(1, 7)]
        except KeyError:
            pass

    def on_rosout(self, msg):
        if msg.name.endswith("paving_flat") and "닿은 z" in msg.msg:
            with self.lock:
                if self.probe:
                    self.probe.on_log(msg.msg)

    def on_tamp_status(self, msg):
        try:
            self.tamp_st = json.loads(msg.data)
        except json.JSONDecodeError:
            pass

    def on_flat_v2(self, msg):
        try:
            m = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if not isinstance(m, dict) or not m.get("req_id"):
            return
        f = self.flat_v2
        if m["req_id"] != f["rid"]:
            f.update(rid=m["req_id"], areas={}, cur=None)
        parts = m.get("areas") if isinstance(m.get("areas"), dict) else {(m.get("area") or f["cur"] or "lower"): m}
        for name, d in parts.items():
            if m.get("state") == "accepted":
                continue
            st = d.get("state", m.get("state"))
            r = f["areas"].setdefault(name, {})
            if st == "running":
                prev = f["areas"].get(f["cur"]) if f["cur"] and f["cur"] != name else None
                if prev and prev.get("state") == "run":          # both: 앞 인도 끝 (합격 여부는 양쪽 끝난 답에)
                    prev.update(state="ended", phase=None)
                f["cur"] = name
            r["state"] = "run" if st == "running" else ("pass" if d.get("pass") else "fail") if st in ("done", "failed", "rejected") else r.get("state")
            for k in ("strokes", "worst_mm", "limit", "phase", "reason", "target_z"):
                if d.get(k) is not None:
                    r[k] = d[k]
            # 12-30 chan (사용자 "웹에 높이 지도 넣고"): HMI flat_v2.V2State 와 같게 찍은 지도·예상 지도·다음 쓸기·추이
            if st == "running":
                r["next"] = d.get("next") if d.get("phase") == "sweep" else None
                if d.get("phase") == "sweep" and d.get("expect"):
                    r["expect"] = d["expect"]
            elif st in ("done", "failed", "rejected"):
                r["next"] = None
            if d.get("map"):
                r["map"], r["expect"] = d["map"], None
                r.setdefault("first", d["map"])
            if d.get("measured") and d.get("worst_mm") is not None:
                tr = r.setdefault("trend", [])
                n = int(d.get("strokes") or 0)
                if not tr or tr[-1][0] != n:
                    tr.append([n, round(float(d["worst_mm"]), 2)])

    def on_flat_status(self, msg):
        try:
            self.flat_st = json.loads(msg.data)
        except json.JSONDecodeError:
            pass

    def on_cmd(self, msg):
        try:
            c = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        cmd = c.get("cmd")
        with self.lock:
            self.hmi_time = time.time()      # HMI 가 보내는 명령·연결 신호 모두 = HMI 가 살아 있음
        if cmd == "heartbeat":
            return
        text = {"action": f"알람 처리: {P.ACTIONS.get(c.get('name'), c.get('name'))}",
                "control": f"수동/속도: {c.get('command')} {c.get('value') or ''}".strip(),
                "plan": f"계획 적용 요청: {P.AREAS.get(c.get('area'), c.get('area'))} {c.get('rows')}x{c.get('cols')}",
                "login": "HMI 로그인", "logout": "HMI 로그아웃",
                }.get(cmd, cmd)
        if c.get("user"):                    # HMI 로그인 사용자 (2026-12-14)
            text += f" ({c['user']})"
        if cmd in ("login", "logout"):       # 12-28 chan: 지금 로그인한 사람
            with self.lock:
                self.user = c.get("user") if cmd == "login" else None
        with self.lock:
            auto = ("guard_stop", "robot_fault", "robot_error", "robot_disconnected")
            if cmd in auto:
                text = {"guard_stop": "UI 사전 정지", "robot_fault": "두산 안전 정지", "robot_error": "[E08] 두산 오류",
                        "robot_disconnected": "[E09] 로봇 연결 끊김"}[cmd] + (f": {c['msg']}" if c.get("msg") else "")
            self.add_event("ERROR" if cmd in auto[1:] else "WARN" if cmd in ("estop", "action", "guard_stop") else "INFO",
                           text, by_user=cmd not in auto)

    def on_status(self, msg):
        try:
            s = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        with self.lock:
            self.probe_update(s)
            self.status, self.status_time = s, time.time()
            self.eta_r = self.eta_update(s)                  # 12-28 chan
            a = s.get("alarm")
            if a and a.get("id", a.get("code")) != self.last_alarm_id:
                self.last_alarm_id = a.get("id", a.get("code"))
                e = P.ALARM_E.get(a["code"])
                cell = f" {a['cell']}번 칸" if a.get("cell") and f"{a['cell']}번 칸" not in a["msg"] else ""
                self.add_event("ERROR", f"[{e + ' ' if e else ''}{a['code']}]{cell} {a['msg']}")
            if s["state"] != self.last_state:
                self.last_state = s["state"]
                self.add_event("ERROR" if s["state"] == P.ESTOP else "INFO",
                               f"상태: {P.STATE_TEXT.get(s['state'], s['state'])}")
                if s["state"] == P.DONE:
                    self.last_result = self.results_from(s)
                    self.result_time = time.strftime("%Y-%m-%d %H:%M:%S")

    # ------------------------------------------------------------------ 2D 작업장 (12-15)
    def layout(self):
        """작업장 고정 배치 [mm, 로봇 베이스]. HMI 3D(real3d)와 같은 실측값을 그대로 가져옴. 못 읽으면 None."""
        if self.layout2d is None:
            try:
                from paving_hmi import real3d as R
                dx = R.MAP_X_SHIFT
                self.layout2d = {
                    "board": [R.BOARD[0] + dx, R.BOARD[1] + dx, R.BOARD[2], R.BOARD[3]],
                    "road": [R.ROAD[0] + dx, R.ROAD[1] + dx, R.ROAD[2], R.ROAD[3]],
                    "walls": [[w[0] + dx, w[1] + dx, w[2], w[3]] for w in R.WALLS],
                    "upper": [R.UPPER_IN[0] + dx, R.UPPER_IN[1] + dx, R.UPPER_IN[2], R.UPPER_IN[3]],
                    "lower": [R.LOWER_IN[0] + dx, R.LOWER_IN[1] + dx, R.LOWER_IN[2], R.LOWER_IN[3]],
                    "rack": [R.RACK[0] + dx, R.RACK[1] + dx, R.RACK[2], R.RACK[3]],
                    "slots": [list(v) for v in R.SLOTS], "dock": list(R.SCRAPER_DOCK),
                    "block": [R.INSP["L"], R.INSP["W"]], "floor_z": R.Z_STUD, "sand_top": R.SAND_TOP,
                    "flat_x": [P.FLAT_X_NEAR, P.FLAT_X_FAR]}
                self._cell_xy = R.cell_xy
            except Exception as e:                          # HMI 패키지 없이도 웹은 뜸 (2D 작업장만 빔)
                self.get_logger().warn(f"2D 작업장 배치를 못 읽음: {e}")
                self.layout2d = {}
        return self.layout2d or None

    def probe_update(self, s):
        """평탄화 잰 점: 노드가 점을 토픽으로 안 보내서 HMI 처럼 관절값 날 끝으로 만듦 (sand_view.ProbeRecorder)."""
        try:
            if self.probe is None:
                from paving_hmi.sand_view import ProbeRecorder, blade_from_joints
                self.probe, self._blade = ProbeRecorder(), blade_from_joints
            blade = self._blade(self.q_deg) if self.q_deg else None
            self.probe.update(s.get("flat") or {}, blade, s.get("action", ""))
        except Exception:
            self.probe = False if self.probe is None else self.probe

    def cell2d(self):
        lay = self.layout()
        if not lay:
            return None
        out = {"layout": lay, "arm": None, "tcp": None}
        q = self.q_deg
        if q:
            try:
                from paving_hmi import robot_model
                m = robot_model.load()
                fk = m.fk(q)
                chain = ["base_link"] + [j[1] for j in m.joints]
                out["arm"] = [[round(float(v) * 1000.0, 1) for v in fk[n][:3, 3]] for n in chain if n in fk]
                F = fk[m.flange]
                tip = F @ [0.0, 0.0, P.FLAT_TCP_MM / 1000.0, 1.0]
                out["tcp"] = [round(float(v) * 1000.0, 1) for v in tip[:3]]
                out["tool_x"] = [round(float(v), 3) for v in F[:3, 0]]       # 플랜지 X (쥔 날 폭·블록 길이 방향)
            except Exception:
                pass
        s = self.status or {}
        fs = self.flat_st or {}
        tool = str(fs.get("tool") or (s.get("flat") or {}).get("tool"))
        handling = tool in ("집는 중", "집음", "사용 중", "반납 중")
        out["scraper"] = bool(fs["gripper_closed"]) if ("gripper_closed" in fs and handling) else tool in ("집음", "사용 중", "반납 중")
        out["grip"] = bool(fs["gripper_closed"]) if ("gripper_closed" in fs and fs.get("tool") not in (None, "보관")) \
            else bool(s.get("gripper_closed"))
        out["block"] = (s.get("place") or {}).get("phase") in ("이동", "내려놓기")
        plan = s.get("plan")
        cells = []
        if plan and getattr(self, "_cell_xy", None):
            rows, cols = plan["rows"], plan["cols"]
            st = (s.get("place") or {}).get("cells") or []
            jd = (s.get("inspect") or {}).get("judge") or []
            for a, side in enumerate(P.plan_areas(plan)):
                for r in range(rows):
                    for c in range(cols):
                        idx = a * rows * cols + r * cols + c
                        x, y = self._cell_xy(side, r, cols - 1 - c, False, cols)
                        cells.append({"x": round(x, 1), "y": round(y, 1), "st": st[idx] if idx < len(st) else 0,
                                      "j": jd[idx] if idx < len(jd) else 0})
        out["cells"] = cells
        out["current"] = (s.get("place") or {}).get("current", -1)
        out["stock"] = (s.get("stock") or {}).get("counts")
        pr = self.probe if self.probe else None
        out["probe"] = {"runs": pr.runs, "plan": pr.plan} if pr else None
        out["flat"] = {"tool": tool, "phase": (s.get("flat") or {}).get("phase"), "mode": (s.get("flat") or {}).get("mode"),
                       "y": None, "v2": self.flat_v2["areas"] or None, "limit": (s.get("plan") or {}).get("passes")}
        if out["scraper"] and out["tcp"] and (s.get("flat") or {}).get("phase"):       # 재는·쓰는 인도 y (날 끝이 있는 쪽)
            side = lay["upper"] if out["tcp"][1] > 0 else lay["lower"]
            out["flat"]["y"] = round((side[2] + side[3]) / 2, 2)
        # 12-16 chan: 다지기 (다짐판 노드가 보낸 값, 없으면 작업 노드가 옮겨 담은 flat.tamp)
        t = self.tamp_st or (s.get("flat") or {}).get("tamp") or {}
        out["tamp"] = {k: t.get(k) for k in ("state", "msg", "holding", "phase", "area", "spot", "spots", "xs",
                                             "press_k", "press_n", "done", "progress", "plate_offset_mm")} if t else None
        if out["tamp"] and out["tamp"]["holding"]:
            out["grip"] = True
        return out

    # ------------------------------------------------------------------ 데이터
    @staticmethod
    def results_from(s):
        plan = s.get("plan")
        if not plan:
            return []
        rows, cols = plan["rows"], plan["cols"]
        areas = P.plan_areas(plan)
        out = []
        for k, idx in enumerate(P.plan_order(plan)):
            a, rest = divmod(idx, rows * cols)
            r, c = divmod(rest, cols)
            j = s["inspect"]["judge"][idx]
            inst = s["place"]["cells"][idx]
            if j == P.J_NONE and inst == P.CELL_SKIP:
                j = P.J_NOT_INST
            out.append({"cell": k + 1, "area": P.AREAS[areas[a]], "row": r + 1, "col": c + 1,
                        "install": ["대기", "작업 중", "완료", "실패", "건너뜀"][inst],
                        "dz_mm": s["inspect"]["dz"][idx], "judge": P.JUDGE_TEXT.get(j, "-"),
                        "by_user": j == P.J_ACCEPT})
        return out

    def snapshot(self):
        with self.lock:
            now = time.time()
            return {"time": time.strftime("%H:%M:%S"), "task_ok": now - self.status_time < LINK_TIMEOUT,
                    "robot_ok": now - self.joint_time < LINK_TIMEOUT, "status": self.status,
                    "hmi_ok": now - self.hmi_time < P.HEARTBEAT_TIMEOUT,     # 12-30 chan: HMI 연결 (작업 노드 E14 와 같은 기준)
                    "force_warn": P.FORCE_WARN_N, "force_danger": P.FORCE_DANGER_N,   # 힘 표시선 (2026-12-14, HMI 와 같음)
                    "hint": P.STATE_HINT.get(self.status["state"], "") if self.status else "",
                    "alarm_e": P.ALARM_E, "events": list(self.events)[-60:],
                    "result_time": self.result_time, "has_result": bool(self.last_result),
                    "stock_meas": self.stock_meas if self.stock_meas and self.stock_meas.get("seq", 0) > 0 else None,
                    "stock_ok": now - self.stock_time < P.STOCK_LINK_TIMEOUT,
                    "insp_meas": self.insp_meas if self.insp_meas and self.insp_meas.get("seq", 0) > 0 else None,
                    "insp_ok": now - self.insp_time < P.INSPECT_LINK_TIMEOUT,
                    "depth_seq": self.depth_seq,          # 12-28 chan: 바뀌면 화면이 /api/depth 를 받아 감
                    # 공정별 진행도 % (2026-12-14): HMI 와 같은 계산 (protocol.stage_progress)
                    "stage_pct": P.stage_progress(self.status, self.insp_meas) if self.status else [0, 0, 0, 0],
                    "cell2d": self.cell2d(), "extra": self.extra()}

    def result_rows(self):
        with self.lock:
            if self.last_result:
                return self.last_result, self.result_time
            return (self.results_from(self.status) if self.status else []), None


def make_handler(node):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *_):
            pass

        def send_body(self, code, ctype, body, extra=None):
            data = body.encode("utf-8") if isinstance(body, str) else body
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            for k, v in (extra or {}).items():
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            path, _, query = self.path.partition("?")
            if path in STATIC:
                name, ctype = STATIC[path]
                try:
                    with open(os.path.join(node.static_dir, name), "rb") as f:
                        self.send_body(200, ctype, f.read())
                except OSError:
                    self.send_body(404, "text/plain; charset=utf-8", f"화면 파일 없음: {name}")
            elif path == "/api/snapshot":
                self.send_body(200, "application/json; charset=utf-8",
                               json.dumps(node.snapshot(), ensure_ascii=False))
            elif path == "/api/depth":              # 12-28 chan: ④ 깊이 단차 그림
                with node.lock:
                    body = node.depth_json or json.dumps({"seq": 0, "areas": []})
                self.send_body(200, "application/json; charset=utf-8", body)
            elif path == "/api/alarms":
                with node.lock:
                    ev = list(node.events)
                self.send_body(200, "application/json; charset=utf-8", json.dumps(ev, ensure_ascii=False))
            elif path == "/api/results":
                rows, t = node.result_rows()
                if "format=json" in query:
                    self.send_body(200, "application/json; charset=utf-8",
                                   json.dumps({"time": t, "rows": rows}, ensure_ascii=False))
                    return
                buf = io.StringIO()
                w = csv.writer(buf)
                w.writerow(["cell", "area", "row", "col", "install", "dz_mm", "judge", "by_user"])
                for r in rows:
                    w.writerow([r["cell"], r["area"], r["row"], r["col"], r["install"],
                                "" if r["dz_mm"] is None else r["dz_mm"], r["judge"], int(r["by_user"])])
                name = "paving_result_" + (t or "live").replace(" ", "_").replace(":", "") + ".csv"
                self.send_body(200, "text/csv; charset=utf-8", "﻿" + buf.getvalue(),
                               {"Content-Disposition": f'attachment; filename="{name}"'})
            elif path == "/cctv.jpg":               # 12-28 chan: CCTV 한 장
                jpg = node.cctv_jpg
                if jpg is None:
                    self.send_body(503, "text/plain; charset=utf-8", "CCTV 화면 없음")
                else:
                    self.send_body(200, "image/jpeg", jpg)
            elif path == "/cctv.mjpg":              # 12-28 chan: CCTV 실시간 (MJPEG)
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                seq = -1
                try:
                    while rclpy.ok():
                        with node.cctv_cond:
                            node.cctv_cond.wait_for(lambda: node.cctv_seq != seq, timeout=2.0)
                            jpg, seq = node.cctv_jpg, node.cctv_seq
                        if jpg is None:
                            continue
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                         + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
                self.close_connection = True
            elif path == "/api/runs" or RUN_PATH.match(path):
                self.send_history(path)
            elif path == "/events":
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Connection", "keep-alive")
                self.end_headers()
                try:
                    while rclpy.ok():
                        data = json.dumps(node.snapshot(), ensure_ascii=False)
                        self.wfile.write(f"data: {data}\n\n".encode("utf-8"))
                        self.wfile.flush()
                        time.sleep(0.2)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
                self.close_connection = True
            else:
                self.send_body(404, "text/plain; charset=utf-8", "없음")

        def send_history(self, path):
            js = "application/json; charset=utf-8"
            try:
                if path == "/api/runs":
                    self.send_body(200, js, json.dumps(node.history.runs(), ensure_ascii=False))
                    return
                m = RUN_PATH.match(path)
                rid, sub = int(m.group(1)), m.group(2)
                if sub:
                    kind = "blocks" if "blocks" in sub else "samples"
                    self.send_body(200, "text/csv; charset=utf-8", node.history.csv(rid, kind),
                                   {"Content-Disposition": f'attachment; filename="paving_run{rid}_{kind}.csv"'})
                    return
                d = node.history.run(rid)
                if d is None:
                    self.send_body(404, js, json.dumps({"error": f"{rid}번 시공 기록 없음"}, ensure_ascii=False))
                else:
                    self.send_body(200, js, json.dumps(d, ensure_ascii=False))
            except (OSError, sqlite3.Error) as e:      # DB 없음·잠김 → 화면에 이유를 보여 줌 (작업에는 영향 없음)
                self.send_body(503, js, json.dumps({"error": str(e)}, ensure_ascii=False))

        def do_POST(self):          # 읽기 전용: 명령 경로 없음
            self.send_body(405, "text/plain; charset=utf-8", "읽기 전용 대시보드입니다")

        do_PUT = do_DELETE = do_POST

    return Handler


def main(args=None):
    rclpy.init(args=args)
    node = DashNode()
    httpd = ThreadingHTTPServer((node.host, node.port), make_handler(node))
    httpd.daemon_threads = True
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    node.get_logger().info(f"웹 대시보드: http://{node.host}:{node.port} (읽기 전용), 화면 파일 {node.static_dir}")
    if not os.path.isfile(os.path.join(node.static_dir, "index.html")):
        node.get_logger().error(f"화면 파일(index.html)이 없습니다: {node.static_dir}  (-p static_dir:=<frontend/src 경로>)")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        httpd.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
