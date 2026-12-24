"""블록 불량 판정 모듈 (12-23 chan, 노션 02-2 "영상으로 블록 외관 검사").

언제: 포설할 때 블록을 집으러 가면서 (집기 직전 다시 찍은 컬러 사진 1장). 적재대 개수는 stock_depth(순수 깊이)가 따로.
무엇을: 맨 위 블록(stock_depth.find_top_block / measure_rack 의 칸 결과) 하나가 불량인지.
두 가지 방법, 같은 모양으로 씀:
  RgbDefect   윗면 안 빨간(LAB a > 145) 픽셀 비율 > 0.15 → 불량. 모델 없이 바로 씀 (빨간 표시 불량 전용)
  YoloDefect  Colab 에서 학습한 YOLO (classes 0 normal, 1 defect) → 블록 가운데를 덮는 검출 박스의 클래스.
              가중치: 인자 → 환경변수 PAVING_YOLO_MODEL → ~/c1_logs/yolo/best.pt (다시 학습한 것) → 패키지 models/block_defect_yolo11n.pt
              (12-23 Colab 학습, 실제 사진 210장 mAP50 0.999, 불량 P 0.995·R 0.987). ultralytics 없으면 None (판정 못 함)
  확인: ros2 run paving_stock defect_check <사진> [--yolo]   (사진 전체 검출 결과만 출력, 로봇·카메라 안 씀)
공통
  det = make("rgb" | "yolo" | "both")
  r = det.check(bgr, block, K, T)   # block: x, y, top_z, angle, length, width (BASE mm), K=(fx,fy,cx,cy), T=BASE->카메라
      → {"defect": True/False/None, "score": 0~1, "method": ..., "why": ...}
  inspect = det.inspector(bgr, K, T)   # paving_task sequence.judge(slots, inspect=inspect) 에 그대로
auto: 집을 때 쓰는 것 (paving_task). YOLO 로 판정하고, YOLO 가 답을 못 하면 (설치 안 됨·검출 없음·오류) RGB 로.
both: 둘 중 하나라도 불량이면 불량, 둘 다 판정 못 하면 None.
"""
import os

import numpy as np

RED_A = 145            # LAB a 채널: 이보다 크면 빨강
RED_RATIO = 0.15       # 윗면 중 빨강 비율이 이보다 크면 불량 (합성 데이터: 정상 0.00, 불량 0.45~0.55)
YOLO_CONF = 0.5
YOLO_LOCAL = os.path.expanduser("~/c1_logs/yolo/best.pt")


def yolo_default():
    """다시 학습한 로컬 가중치가 있으면 그것, 없으면 패키지에 든 가중치."""
    if os.path.exists(YOLO_LOCAL):
        return YOLO_LOCAL
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory("paving_stock"), "models", "block_defect_yolo11n.pt")
    except Exception:
        return os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "models", "block_defect_yolo11n.pt")


def top_face_pixels(block, K, T, shrink=0.9):
    """블록 윗면 사각형(BASE) 네 꼭짓점 → 화면 픽셀 (4x2). shrink: 가장자리 섞임 빼려고 조금 줄임."""
    a = np.radians(block["angle"])
    u, v = np.array([np.cos(a), np.sin(a)]), np.array([-np.sin(a), np.cos(a)])
    hl, hw = block.get("length", 75.0) / 2 * shrink, block.get("width", 24.0) / 2 * shrink
    c = np.array([block["x"], block["y"]])
    Ti = np.linalg.inv(np.asarray(T, float))
    fx, fy, cx, cy = K
    out = []
    for sl, sw in ((1, 1), (1, -1), (-1, -1), (-1, 1)):
        p = c + sl * hl * u + sw * hw * v
        q = Ti @ np.array([p[0], p[1], block["top_z"], 1.0])
        out.append([fx * q[0] / q[2] + cx, fy * q[1] / q[2] + cy])
    return np.array(out, np.float32)


def face_mask(shape, poly):
    import cv2
    m = np.zeros(shape[:2], np.uint8)
    cv2.fillPoly(m, [np.round(poly).astype(np.int32)], 1)
    return m.astype(bool)


class RgbDefect:
    method = "rgb"

    def __init__(self, red_a=RED_A, ratio=RED_RATIO):
        self.red_a, self.ratio = red_a, ratio

    def check(self, bgr, block, K, T):
        import cv2
        if bgr is None or block is None:
            return {"defect": None, "score": None, "method": self.method, "why": "사진·블록 없음"}
        m = face_mask(bgr.shape, top_face_pixels(block, K, T))
        if m.sum() < 50:
            return {"defect": None, "score": None, "method": self.method, "why": "윗면이 화면 밖"}
        a = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB)[..., 1][m]
        r = float((a > self.red_a).mean())
        return {"defect": r > self.ratio, "score": r, "method": self.method,
                "why": f"빨강 {r * 100:.0f}% (기준 {self.ratio * 100:.0f}%)"}

    def inspector(self, bgr, K, T):
        return lambda slot: self.check(bgr, slot if slot.get("x") is not None else None, K, T)["defect"]


class YoloDefect:
    """ultralytics YOLO (detect 또는 obb). 화면 전체에 돌리고, 블록 윗면 가운데를 덮는 박스 중 가장 확실한 것."""
    method = "yolo"

    def __init__(self, model=None, conf=YOLO_CONF):
        self.path = model or os.environ.get("PAVING_YOLO_MODEL") or yolo_default()
        self.conf = conf
        self.model, self.err = None, None
        try:
            from ultralytics import YOLO
            if not os.path.exists(self.path):
                raise FileNotFoundError(f"가중치 없음: {self.path} (Colab 에서 학습한 best.pt 를 여기에)")
            self.model = YOLO(self.path)
        except Exception as e:          # ultralytics 없음·가중치 없음 → 판정 못 함 (None)
            self.err = f"{type(e).__name__}: {e}"
        self._cache = (None, None)

    def ready(self):
        return self.model is not None

    def _detect(self, bgr):
        if self._cache[0] is bgr:       # 같은 사진에 칸 여러 개 → 한 번만 돌림
            return self._cache[1]
        res = self.model.predict(bgr, conf=self.conf, verbose=False)[0]
        boxes = []
        if getattr(res, "obb", None) is not None and len(res.obb):
            for poly, c, s in zip(res.obb.xyxyxyxy.cpu().numpy(), res.obb.cls.cpu().numpy(), res.obb.conf.cpu().numpy()):
                boxes.append((poly.reshape(4, 2), int(c), float(s)))
        elif res.boxes is not None:
            for (x0, y0, x1, y1), c, s in zip(res.boxes.xyxy.cpu().numpy(), res.boxes.cls.cpu().numpy(),
                                              res.boxes.conf.cpu().numpy()):
                boxes.append((np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]]), int(c), float(s)))
        self._cache = (bgr, boxes)
        return boxes

    def check(self, bgr, block, K, T):
        import cv2
        if not self.ready():
            return {"defect": None, "score": None, "method": self.method, "why": self.err}
        if bgr is None or block is None:
            return {"defect": None, "score": None, "method": self.method, "why": "사진·블록 없음"}
        cen = top_face_pixels(block, K, T).mean(0)
        hit = [(c, s) for poly, c, s in self._detect(bgr)
               if cv2.pointPolygonTest(poly.astype(np.float32), (float(cen[0]), float(cen[1])), False) >= 0]
        if not hit:
            return {"defect": None, "score": None, "method": self.method, "why": "블록 위치에 검출 없음"}
        c, s = max(hit, key=lambda h: h[1])
        return {"defect": c == 1, "score": s, "method": self.method,
                "why": f"{'defect' if c == 1 else 'normal'} {s:.2f}"}

    def inspector(self, bgr, K, T):
        return lambda slot: self.check(bgr, slot if slot.get("x") is not None else None, K, T)["defect"]


class BothDefect:
    """RGB 와 YOLO 둘 다: 하나라도 불량이면 불량. 둘 다 None 이면 None."""
    method = "both"

    def __init__(self, model=None):
        self.rgb, self.yolo = RgbDefect(), YoloDefect(model)

    def check(self, bgr, block, K, T):
        a, b = self.rgb.check(bgr, block, K, T), self.yolo.check(bgr, block, K, T)
        ds = [r["defect"] for r in (a, b) if r["defect"] is not None]
        return {"defect": (any(ds) if ds else None), "score": max([r["score"] for r in (a, b) if r["score"] is not None], default=None),
                "method": self.method, "why": f"rgb: {a['why']} / yolo: {b['why']}"}

    def inspector(self, bgr, K, T):
        return lambda slot: self.check(bgr, slot if slot.get("x") is not None else None, K, T)["defect"]


class AutoDefect:
    """YOLO 우선, YOLO 가 답을 못 한 블록만 RGB. YOLO 를 못 쓴다고 불량 확인 없이 집지 않게 함."""
    method = "auto"

    def __init__(self, model=None):
        self.rgb, self.yolo = RgbDefect(), YoloDefect(model)

    def status(self):
        """시작할 때 로그에 남길 문구."""
        return (f"불량 판정: YOLO ({self.yolo.path})" if self.yolo.ready()
                else f"불량 판정: YOLO 를 못 써서 빨간 비율로 대신함 ({self.yolo.err})")

    def check(self, bgr, block, K, T):
        try:
            y = self.yolo.check(bgr, block, K, T)
        except Exception as e:          # noqa: BLE001  추론 오류로 작업이 죽지 않게
            y = {"defect": None, "why": f"{type(e).__name__}: {e}"}
        if y["defect"] is not None:
            return y
        r = self.rgb.check(bgr, block, K, T)
        return dict(r, why=f"{r['why']} / yolo: {y['why']}")

    def inspector(self, bgr, K, T):
        return lambda slot: self.check(bgr, slot if slot.get("x") is not None else None, K, T)["defect"]


def make(kind="rgb", model=None):
    return {"auto": lambda: AutoDefect(model), "rgb": RgbDefect, "yolo": lambda: YoloDefect(model), "both": lambda: BothDefect(model)}[kind]()


def main(argv=None):
    """사진 파일 하나에 YOLO 를 돌려 검출 목록을 출력 (가중치·설치 확인용). 블록 위치를 모르니 RGB 판정은 하지 않음."""
    import argparse
    import cv2
    ap = argparse.ArgumentParser(description="블록 불량 YOLO 확인")
    ap.add_argument("image")
    ap.add_argument("--model", default=None)
    ap.add_argument("--conf", type=float, default=YOLO_CONF)
    a = ap.parse_args(argv)
    y = YoloDefect(a.model, a.conf)
    print("가중치:", y.path)
    if not y.ready():
        print("YOLO 못 씀:", y.err)
        return 1
    img = cv2.imread(a.image)
    if img is None:
        print("사진을 못 읽음:", a.image)
        return 1
    for poly, c, s in y._detect(img):
        cx, cy = poly.mean(0)
        print(f"{'defect' if c == 1 else 'normal'} {s:.2f}  가운데 ({cx:.0f}, {cy:.0f}) px")
    return 0
