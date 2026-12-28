"""07 부분 보수 상태를 HMI 로 (12-28 chan, 사용자 "b둘다": 보수 노드에 상태 토픽과 시작 요청을 추가).

/paving/repair_state (std_msgs/String JSON, TRANSIENT_LOCAL depth 1), 바뀔 때마다:
  {"state": "idle|starting|running|done|stopped|fail", "area", "cell": 요청한 칸 (인도 안 설치번호),
   "gone": [뺀 칸 설치번호...], "stage": "lift|push|tamp|back|null", "step": 1~4, "pushes": 민 횟수,
   "judge": "판정 글", "msg": "마지막 한 줄", "ok": 다시 깐 칸 합격 여부 | null, "holding": 무언가 쥐고 멈춤,
   "seq": HMI 요청 번호, "pid", "t"}
repair_node 는 단계마다 set(...), 끝에서 final(record, stage). repair_serve 는 starting·idle·끝난 뒤 종료 코드.
보수 동작·판정은 바꾸지 않음 (기록만 더 보냄).
"""
import json
import os
import time

from .topics import REPAIR_TOPIC


def qos():
    from rclpy.qos import DurabilityPolicy, QoSProfile
    return QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class StatePub:
    def __init__(self, node, **base):
        from std_msgs.msg import String
        self._String = String
        self.pub = node.create_publisher(String, REPAIR_TOPIC, qos())
        self.s = {"state": "running", "area": None, "cell": None, "gone": [], "stage": None, "step": 0, "pushes": 0,
                  "judge": "", "msg": "", "ok": None, "holding": False, "seq": None, "pid": os.getpid()}
        self.s.update(base)
        self.send()

    def set(self, **kw):
        self.s.update(kw)
        self.send()

    def send(self):
        try:
            self.s["t"] = time.time()
            self.pub.publish(self._String(data=json.dumps(self.s, ensure_ascii=False, default=str)))
        except Exception:      # noqa: BLE001  HMI 알림이 보수를 막으면 안 됨
            pass

    def final(self, record, stage):
        err = record.get("error")
        if record.get("done"):
            ok = (record.get("final") or {}).get("ok")
            self.set(state="done", stage=None, ok=ok, holding=False,
                     msg="보수 끝: " + ("다시 깐 칸 합격" if ok else "다시 깐 칸에 아직 단차 → 다시 검사"))
        else:
            self.set(state="stopped" if err == "Ctrl+C" else "fail", stage=stage, holding=bool(record.get("holding")),
                     msg=str(err or "멈춤")[:300])
