"""CCTV 접근 감시 (12-28 chan) — 관제 웹(backend/app/main.py)이 씀.

사용자: "웹페이지는 CCTV 도 하게. LOGI 카메라로 CCTV, 사람 객체가 로봇 근처를 지나가면 HMI 에 전송하고 일시정지한 다음
TTS 로 '접근 제한 구역입니다', HMI 에는 알람창으로 '민간인이 작업구역 근처로 들어왔습니다'" / "CCTV 는 HMI 가 아니라 UI(웹)에".

  웹 백엔드가 CctvWorker 를 스레드로 돌림: 카메라(Logi C270, /dev/video0) → YOLOv8n (공개 데이터셋 COCO 로 학습한
  공식 모델, class 0 = person, 이 PC 에서만 돌림) → 사람 박스의 발 위치(아래 가운데)가 접근 제한 구역(화면 다각형) 안이면 '안'.
  떨림 거름: on_frames 프레임 연속 안이면 침입 시작, off_sec 동안 아무도 없으면 침입 끝.
  웹은 결과를 P.CCTV_TOPIC 으로 보내고(HMI 가 일시정지·알람창·TTS), 박스 그린 화면은 웹페이지에 /cctv.mjpg 로 보여 줌.
  영상은 저장하지 않고 이 PC 밖으로 보내지 않음.
ultralytics 는 시스템 파이썬이 아니라 ~/.venvs/yolo 에 있음 → 웹을 ~/.venvs/yolo/bin/python 으로 켜면 CCTV 가 켜짐.
사람 판정·구역 계산은 Qt·ROS·torch 없이 함수로 (시험: test/test_cctv.py).
"""
import os
import time

DEFAULT_MODEL = os.path.expanduser("~/c1_logs/yolo/yolov8n_coco.pt")


def bundled_model():
    """12-28 chan: 패키지에 같이 넣은 모델 (setup.py → share/paving_hmi/models, 없으면 소스 models/). 없으면 None."""
    try:
        from ament_index_python.packages import get_package_share_directory
        p = os.path.join(get_package_share_directory("paving_hmi"), "models", "yolov8n_coco.pt")
        if os.path.isfile(p):
            return p
    except Exception:                                  # noqa: BLE001  ROS 없이 시험할 때
        pass
    p = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "models", "yolov8n_coco.pt"))
    return p if os.path.isfile(p) else None


def model_path(path=DEFAULT_MODEL):
    """주어진 경로에 파일이 있으면 그것, 없으면 패키지에 들어 있는 모델 (다른 PC 에서 받아도 바로 됨)."""
    p = os.path.expanduser(str(path))
    return p if os.path.isfile(p) else (bundled_model() or p)
DEFAULT_ZONE = [0.05, 0.05, 0.95, 0.05, 0.95, 0.95, 0.05, 0.95]   # 카메라 위치가 정해지면 로봇 둘레로 바꿈
PERSON = 0


def zone_from_list(v):
    """[x1,y1,x2,y2,...] (0~1) → [[x,y],...]. 점이 3개보다 적으면 기본 구역."""
    v = [float(a) for a in (v or [])]
    if len(v) < 6 or len(v) % 2:
        v = DEFAULT_ZONE
    return [[v[i], v[i + 1]] for i in range(0, len(v), 2)]


def in_poly(x, y, poly):
    """점 (x, y) 가 다각형 안인지 (광선 교차). 좌표는 같은 단위."""
    inside = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            inside = not inside
    return inside


def overlap(box, poly, n=12):
    """박스 면적 중 다각형 안 비율 (n×n 점을 찍어 셈, 0~1)."""
    x1, y1, x2, y2 = box
    hit = sum(in_poly(x1 + (x2 - x1) * (i + 0.5) / n, y1 + (y2 - y1) * (j + 0.5) / n, poly)
              for i in range(n) for j in range(n))
    return hit / float(n * n)


OVERLAP_IN = 0.5   # 12-28 chan: 박스 절반 이상이 구역이면 안 (가까이 앉아 발이 화면 밖으로 잘린 사람도 잡힘)


def judge(boxes, zone, conf_min=0.5, overlap_in=OVERLAP_IN):
    """boxes = [(x1, y1, x2, y2, conf, cls)] 0~1 좌표 → 사람 목록.
    in = 발 위치(아래 가운데)가 구역 안 또는 박스의 overlap_in 이상이 구역과 겹침.
    12-28 chan (사용자 "판정이 이상한데"): 발 위치만 보면 카메라 가까이 있어 박스 아래가 화면 끝에 잘린 사람의
    발이 화면 맨 아래(구역 밖 여백)로 잡혀 '밖'·깜빡임 → 겹친 비율도 봄."""
    out = []
    for x1, y1, x2, y2, c, k in boxes:
        if int(k) != PERSON or c < conf_min:
            continue
        foot = ((x1 + x2) / 2.0, y2)
        ov = overlap((x1, y1, x2, y2), zone)
        out.append({"box": [round(x1, 4), round(y1, 4), round(x2, 4), round(y2, 4)], "conf": round(float(c), 3),
                    "overlap": round(ov, 2), "in": in_poly(foot[0], foot[1], zone) or ov >= overlap_in})
    return out


class Debounce:
    """on_frames 프레임 연속 '안' → 침입. off_sec 동안 '안' 이 없으면 끝. 시각은 넘겨받음 (시험용)."""

    def __init__(self, on_frames=2, off_sec=1.5):
        self.on_frames, self.off_sec = int(on_frames), float(off_sec)
        self.hits, self.last_in, self.active = 0, None, False

    def update(self, any_in, t):
        if any_in:
            self.hits += 1
            self.last_in = t
            if self.hits >= self.on_frames:
                self.active = True
        else:
            self.hits = 0
            if self.active and (self.last_in is None or t - self.last_in >= self.off_sec):
                self.active = False
        return self.active


def draw(frame, persons, zone, active, fps):
    """화면에 구역·사람 박스·상태 글자 (cv2). 글자는 영어 (cv2 기본 글꼴에 한글 없음)."""
    import cv2
    import numpy as np
    h, w = frame.shape[:2]
    pts = np.array([[int(x * w), int(y * h)] for x, y in zone], np.int32)
    over = frame.copy()
    cv2.fillPoly(over, [pts], (0, 0, 255) if active else (0, 180, 255))
    frame = cv2.addWeighted(over, 0.15, frame, 0.85, 0)
    cv2.polylines(frame, [pts], True, (0, 0, 255) if active else (0, 180, 255), 2)
    for p in persons:
        x1, y1, x2, y2 = p["box"]
        col = (0, 0, 255) if p["in"] else (0, 200, 0)
        cv2.rectangle(frame, (int(x1 * w), int(y1 * h)), (int(x2 * w), int(y2 * h)), col, 2)
        cv2.putText(frame, f"person {p['conf']:.2f}", (int(x1 * w), max(12, int(y1 * h) - 4)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1)
    txt = ("INTRUSION - RESTRICTED AREA" if active else "clear") + f"  {fps:.1f} fps  " + time.strftime("%H:%M:%S")
    cv2.rectangle(frame, (0, 0), (w, 22), (0, 0, 0), -1)
    cv2.putText(frame, txt, (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255) if active else (255, 255, 255), 1)
    return frame


class CctvWorker:
    """카메라 + 사람 감지 한 벌. step() 한 번 = 프레임 하나 → (data dict, 그린 화면 jpeg bytes 또는 None)."""

    def __init__(self, device=0, model=DEFAULT_MODEL, conf=0.5, imgsz=320, zone=None, on_frames=2, off_sec=1.5,
                 size=(640, 480), jpeg_q=70):
        import cv2
        self.cv2 = cv2
        self.dev = int(device) if str(device).isdigit() else str(device)
        self.model_path = model_path(model)        # 12-28 chan: 없으면 패키지 모델
        self.conf, self.imgsz, self.size, self.jpeg_q = float(conf), int(imgsz), size, int(jpeg_q)
        self.zone = zone_from_list(zone or DEFAULT_ZONE)
        self.deb = Debounce(on_frames, off_sec)
        self.cap, self.model, self.msg, self.fps, self.t_last, self.t_open = None, None, "", 0.0, time.monotonic(), 0.0
        try:
            from ultralytics import YOLO
            self.model = YOLO(self.model_path)
        except Exception as e:                         # noqa: BLE001  모델·ultralytics 없음 → 화면만, 감지 없음
            self.msg = f"사람 감지 못 함: {type(e).__name__}: {e}"[:200]
        self.open_cam()

    def open_cam(self):
        cv2 = self.cv2
        if self.cap is not None:
            self.cap.release()
        self.t_open = time.monotonic()
        self.cap = cv2.VideoCapture(self.dev, cv2.CAP_V4L2) if isinstance(self.dev, int) else cv2.VideoCapture(self.dev)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.size[0])
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.size[1])
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    def step(self):
        cv2 = self.cv2
        ok, frame = self.cap.read() if self.cap is not None else (False, None)
        now = time.monotonic()
        persons = []
        if not ok or frame is None:
            msg = f"카메라 {self.dev} 영상 없음"
            active = self.deb.update(False, now)
            if now - self.t_open > 5.0:
                self.open_cam()
            return self.data(False, persons, active, msg), None
        if self.model is not None:
            h, w = frame.shape[:2]
            r = self.model.predict(frame, imgsz=self.imgsz, conf=self.conf, classes=[PERSON], verbose=False)[0]
            boxes = [(float(b[0]) / w, float(b[1]) / h, float(b[2]) / w, float(b[3]) / h, float(c), int(k))
                     for b, c, k in zip(r.boxes.xyxy.tolist(), r.boxes.conf.tolist(), r.boxes.cls.tolist())]
            persons = judge(boxes, self.zone, self.conf)
        active = self.deb.update(any(p["in"] for p in persons), now)
        dt, self.t_last = now - self.t_last, now
        if dt > 0:
            self.fps = 0.8 * self.fps + 0.2 / dt
        okj, buf = cv2.imencode(".jpg", draw(frame, persons, self.zone, active, self.fps),
                                [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_q])
        return self.data(self.model is not None, persons, active, self.msg), (buf.tobytes() if okj else None)

    def data(self, ok, persons, active, msg):
        return {"t": time.time(), "ok": ok, "intrude": bool(active), "n_zone": sum(p["in"] for p in persons),
                "n_all": len(persons), "persons": persons, "zone": self.zone, "fps": round(self.fps, 1), "msg": msg}

    def close(self):
        if self.cap is not None:
            self.cap.release()
