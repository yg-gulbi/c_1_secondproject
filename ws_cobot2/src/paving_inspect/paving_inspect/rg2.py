"""RG2 그리퍼를 폭(mm)으로 벌리고 오므린다. 온로봇 드라이버의 /onrobot/sendCommand, /onrobot_joint_states 사용.

RobotIO 의 DO 신호로는 다 벌리거나 다 오므리기만 되고 폭을 읽을 수 없어 따로 둔다.
"""
import math
import time

ARM, SHIFT, PAD = 55.0, 14.4 - 108.505 * math.cos(1.41371), 7.3       # 드라이버의 관절각-폭 식과 손끝 고무 두께 (jhk 브랜치 eyes.py)
OPEN_MAX = 100.0


def width_from_joint(j):
    """관절각 (rad) → 손끝 사이 폭 mm."""
    return 2 * (math.cos(j + 0.76794) * ARM - SHIFT) - PAD


def tip_rise(width):
    """그 폭으로 벌렸을 때 손끝이 다물었을 때보다 위에 있는 거리 mm. 손가락이 원을 그리며 벌어지기 때문이다."""
    if not 0.0 <= width <= OPEN_MAX:
        raise ValueError(f'그리퍼 폭은 0~{OPEN_MAX:.0f} mm: {width}')

    def height(w):
        c = ((w + PAD) / 2 + SHIFT) / ARM
        return ARM * math.sqrt(1.0 - c * c)
    return height(0.0) - height(width)


class Rg2:
    def __init__(self, node, timeout_s=8.0):
        from onrobot_rg_msgs.srv import SetCommand
        from sensor_msgs.msg import JointState
        self.node, self.Set, self.timeout_s = node, SetCommand, timeout_s
        self.j = None
        self.cli = node.create_client(SetCommand, '/onrobot/sendCommand')
        node.create_subscription(JointState, '/onrobot_joint_states', self._joint, 5)

    def _joint(self, m):
        self.j = float(m.position[0])

    def connect(self):
        """드라이버가 있는지만 확인한다. 명령은 보내지 않는다. 반환 지금 폭."""
        if not self.cli.wait_for_service(timeout_sec=5.0):
            raise RuntimeError('그리퍼 서비스 /onrobot/sendCommand 가 없음 → bringup 확인')
        return self.width()

    def ready(self, force_steps):
        """쥐는 힘을 맞춘다. 힘을 끝까지 내렸다가 올리므로 블록을 쥔 채 부르면 놓칠 수 있다."""
        self.connect()
        for c in ['d'] * int(force_steps[0]) + ['i'] * int(force_steps[1]):
            self._send(c)

    def _send(self, command):
        import rclpy
        f = self.cli.call_async(self.Set.Request(command=command))
        rclpy.spin_until_future_complete(self.node, f, timeout_sec=3.0)
        if not f.done() or f.result() is None or not f.result().success:
            raise RuntimeError(f'그리퍼 명령 실패: {command}')

    def width(self):
        """지금 폭. 새로 들어온 값만 쓴다."""
        import rclpy
        self.j, t = None, time.monotonic()
        while self.j is None:
            if time.monotonic() - t > 3.0:
                raise RuntimeError('그리퍼 폭이 들어오지 않음 (/onrobot_joint_states) → bringup 확인')
            rclpy.spin_once(self.node, timeout_sec=0.1)
        return width_from_joint(self.j)

    def _settle(self, before, target=None):
        """멈출 때까지 기다린 뒤의 폭."""
        t, seen = time.monotonic(), []
        while time.monotonic() - t < self.timeout_s:
            seen.append(self.width())
            still = len(seen) > 5 and max(seen[-5:]) - min(seen[-5:]) < 0.3
            there = abs(seen[-1] - before) > 3 if target is None else abs(seen[-1] - target) < 9
            if still and (there or time.monotonic() - t > 1.5):
                return seen[-1]
            time.sleep(0.05)
        raise RuntimeError('그리퍼가 멈추지 않음')

    def open(self, width):
        before = self.width()
        self._send(str(int(round(width * 10))))
        w = self._settle(before, width)
        if abs(w - width) > 9:
            raise RuntimeError(f'그리퍼가 {width:.0f} mm 로 벌어지지 않음 ({w:.1f} mm)')
        return w

    def close(self):
        before = self.width()
        self._send('c')
        return self._settle(before)
