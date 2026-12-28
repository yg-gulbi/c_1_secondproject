"""07 부분 보수 요청 받기 (12-28 chan, 사용자 "b둘다").

HMI [부분 보수] → /paving/repair_request {"cmd": "start", "area", "cell", "pattern", "seq"} → 이 노드가
  ros2 run paving_inspect repair --ros-args -p area:=.. -p cell:=.. -p pattern:=.. -p seq:=..  를 자식 프로세스로 실행.
  {"cmd": "stop"} → 자식에 Ctrl+C (SIGINT). repair 는 Ctrl+C 를 받으면 로봇에 정지를 보내고 멈춘 단계를 알림 (기존 동작).
한 번에 하나만. 보수 중 단계는 repair 가 직접 /paving/repair_state 로 보내고, 이 노드는 starting·idle 과
자식이 끝난 뒤 종료 코드 (repair 가 상태를 못 보내고 죽은 경우)만 보냄. 자식 출력은 이 터미널에 그대로.

실행 (로봇 PC, 작업 노드·검사 노드와 함께): ros2 run paving_inspect repair_serve
  -p extra:="-p unseen_ok:=true"  처럼 repair 에 더 넘길 인자 (공백 구분, 기본 없음)
"""
import json
import signal
import subprocess
import time

from .repair_hmi import qos
from .topics import REPAIR_REQ_TOPIC, REPAIR_TOPIC


def build_cmd(req, extra=""):
    """요청 → repair 실행 인자. 잘못된 요청이면 ValueError."""
    area = req.get("area")
    if area not in ("upper", "lower"):
        raise ValueError(f"area 가 upper|lower 가 아님: {area!r}")
    cell = int(req.get("cell", 0))
    if cell < 1:
        raise ValueError(f"cell 이 1 이상이 아님: {cell}")
    cmd = ["ros2", "run", "paving_inspect", "repair", "--ros-args", "-p", f"area:={area}", "-p", f"cell:={cell}",
           "-p", f"seq:={int(req.get('seq', -1))}"]
    pat = str(req.get("pattern") or "").strip()
    if pat:
        if not all(ch.isalnum() for ch in pat):
            raise ValueError(f"pattern 글자 이상: {pat!r}")
        cmd += ["-p", f"pattern:={pat}"]
    return cmd + extra.split()


def main(args=None):
    import rclpy
    from std_msgs.msg import String
    rclpy.init(args=args)
    node = rclpy.create_node("paving_repair_serve")
    log = node.get_logger()
    extra = node.declare_parameter("extra", "").value or ""
    pub = node.create_publisher(String, REPAIR_TOPIC, qos())
    run = {"proc": None, "req": None, "said": 0.0}

    def send(**s):
        s.setdefault("gone", [])
        s["t"] = time.time()
        pub.publish(String(data=json.dumps(s, ensure_ascii=False)))

    def on_req(msg):
        try:
            req = json.loads(msg.data)
        except ValueError:
            log.warn(f"요청 JSON 아님: {msg.data[:80]}")
            return
        p = run["proc"]
        if req.get("cmd") == "stop":
            if p is not None and p.poll() is None:
                log.warn("HMI 요청: 보수 멈춤 (Ctrl+C 보냄)")
                p.send_signal(signal.SIGINT)
            return
        if req.get("cmd") != "start":
            return
        if p is not None and p.poll() is None:
            log.warn("보수 중이라 새 요청을 받지 않음")
            return
        try:
            cmd = build_cmd(req, extra)
        except (ValueError, TypeError) as e:
            send(state="fail", area=req.get("area"), cell=req.get("cell"), seq=req.get("seq"), msg=f"요청 오류: {e}")
            return
        log.info("보수 시작: " + " ".join(cmd))
        run["req"] = req
        run["proc"] = subprocess.Popen(cmd)
        send(state="starting", area=req["area"], cell=req["cell"], seq=req.get("seq"), msg="보수 노드 시작", pid=run["proc"].pid)

    def tick():
        p = run["proc"]
        if p is not None and p.poll() is not None:
            rc, req = p.returncode, run["req"] or {}
            run["proc"] = None
            log.info(f"보수 노드 끝 (종료 코드 {rc})")
            send(state="exited", rc=rc, area=req.get("area"), cell=req.get("cell"), seq=req.get("seq"),
                 msg=f"보수 노드 끝 (종료 코드 {rc})")
        elif p is None and time.time() - run["said"] > 2.0:        # 살아 있음 알림 (HMI 가 버튼을 켬)
            run["said"] = time.time()
            send(state="idle", msg="보수 대기")

    node.create_subscription(String, REPAIR_REQ_TOPIC, on_req, 10)
    node.create_timer(0.5, tick)
    log.info(f"부분 보수 요청 대기: {REPAIR_REQ_TOPIC} → ros2 run paving_inspect repair")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        p = run["proc"]
        if p is not None and p.poll() is None:
            p.send_signal(signal.SIGINT)
            p.wait(timeout=30)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
