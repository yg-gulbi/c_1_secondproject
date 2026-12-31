"""12-31 chan: drain 의 spin_ready — 할 일 없으면 바로 끝, 있으면 하나씩, 예외·종료 경로는 spin_once 와 같게."""
import time

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String

from paving_hmi.hmi_main import spin_ready


@pytest.fixture()
def ros():
    rclpy.init()
    node = rclpy.create_node("test_drain_spin")
    exe = SingleThreadedExecutor()
    exe.add_node(node)
    yield node, exe
    exe.shutdown()
    node.destroy_node()
    rclpy.shutdown()


def _settle(exe, sec=0.3):
    t = time.time() + sec
    while time.time() < t:
        spin_ready(exe)


def test_idle_returns_false_and_releases(ros):
    node, exe = ros
    _settle(exe)
    assert spin_ready(exe) is False
    assert not exe.is_spinning
    exe.spin_once(timeout_sec=0.0)          # 종료 경로처럼 다른 spin 이 와도 "already spinning" 이 아님


def test_each_message_once(ros):
    node, exe = ros
    got = []
    node.create_subscription(String, "/t_drain", lambda m: got.append(m.data), 50)
    pub = node.create_publisher(String, "/t_drain", 50)
    t = time.time() + 2.0
    while pub.get_subscription_count() == 0 and time.time() < t:
        spin_ready(exe)
    _settle(exe)
    for i in range(5):
        pub.publish(String(data=str(i)))
    time.sleep(0.2)
    n = 0
    for _ in range(40):
        if not spin_ready(exe):
            break
        n += 1
    assert got == [str(i) for i in range(5)]
    assert n >= 5
    assert spin_ready(exe) is False


def test_timer_runs(ros):
    node, exe = ros
    hit = []
    node.create_timer(0.05, lambda: hit.append(1))
    t = time.time() + 1.0
    while not hit and time.time() < t:
        spin_ready(exe)
        time.sleep(0.005)
    assert hit


def test_callback_error_raised_and_released(ros):
    node, exe = ros

    def bad():
        raise ValueError("boom")
    tm = node.create_timer(0.02, bad)
    t = time.time() + 1.0
    with pytest.raises(ValueError):
        while time.time() < t:
            spin_ready(exe)
            time.sleep(0.005)
    tm.cancel()
    assert not exe.is_spinning


def test_fallback_without_internals():
    class Old:
        n = 0

        def spin_once(self, timeout_sec=None):
            Old.n += 1
    assert spin_ready(Old()) is True and Old.n == 1
