"""F16-1 로봇이나 카메라 없이 별도 Python 프로세스와 통신한다."""
import os
import signal
import sys
import threading
import time
from multiprocessing import Pipe

import numpy as np
import pytest

from paving_flatten import choose, sand_sim as sim
from paving_flatten.accelerator import Accelerator
from paving_flatten.evaluate import WALLS
from paving_flatten.site import Area


@pytest.fixture
def worker(tmp_path):
    torch = pytest.importorskip("torch")
    from paving_flatten import ppo
    torch.manual_seed(1)
    path = tmp_path / "policy.pt"
    torch.save(ppo.Policy().state_dict(), path)
    session = Accelerator(sys.executable, path, tmp_path, "cpu")
    try:
        yield session, path
    finally:
        session.close()


def test_f16_1_two_channels_and_recovery(worker):
    from paving_flatten import ppo
    session, path = worker
    assert session.enabled and session.device == "cpu"
    z, p = sim.terrain(np.random.default_rng(6), 20.), sim.Params(clear=2.4)
    with pytest.raises(ValueError, match="pick"):
        session.call("pick", z, 1, p, -1)
    with session.lock:
        with pytest.raises(TimeoutError):
            session.call("pick", z, 1, p, 0)
        # 정책 채널을 사용 중이어도 카메라 채널은 독립적으로 응답한다.
        T = np.diag([1., -1., -1., 1.])
        T[2, 3] = 400
        area = Area(304., 80., (0., 0.), 0.)
        points = np.array([[0., 0., 380.]] * 3)
        grid = session.call("map", 1, area, 45., points, T, 1.)
        assert grid[np.isfinite(grid)].tolist() == [20.]
        new = session.call("map", 2, area, 45., points[:0], T, 1.1)
        assert np.isnan(new).all()

    walls = WALLS[[1, 0, 3, 2]]
    expected = ppo.picker(path, walls)(sim.Bed(z[::-1, ::-1], walls, p), 1)
    expected[5:7] += 0.02
    np.testing.assert_array_equal(session.call("pick", z, 1, p, 3), choose.flipped(expected, 3))
    session.close()
    assert session.process.poll() is not None and session.control.closed and session.frames.closed
    assert not session.enabled


def test_f16_1_no_late_response_after_timeout(worker):
    session, _ = worker
    z, p = np.full(sim.SHAPE, 20.), sim.Params()
    act = np.array([20., 40., 280., 40., 0., 22., 22., 0.])
    with pytest.raises(RuntimeError, match="통신 중단"):
        session.call("fit", z, z, act, p, timeout=0.001)
    assert not session.enabled and session.process.poll() is not None
    with pytest.raises(RuntimeError, match="종료"):
        session.call("pick", z, 1, p)


def test_f16_1_timeout_includes_blocked_send(worker):
    """시험용 자식만 멈춘다. 시스템 소켓 크기에 관계없이 송신이 막히도록 단방향 파이프를 쓴다."""
    session, _ = worker
    session.process.send_signal(signal.SIGSTOP)
    session.frames.close()
    reader, session.frames = Pipe(duplex=False)
    backup = threading.Timer(3, reader.close)  # 기한 처리가 깨져도 시험은 끝낸다.
    backup.start()
    try:
        cloud = np.zeros((500_000, 3), np.float32)
        start = time.monotonic()
        with pytest.raises(RuntimeError, match="응답 없음"):
            session.call("map", 1, Area(304., 80., (0., 0.), 0.), 45., cloud, np.eye(4), 1., timeout=0.1)
        assert time.monotonic() - start < 1.5
        assert not session.enabled and session.process.poll() is not None
    finally:
        backup.cancel()
        reader.close()


def test_f16_1_timeout_after_first_byte():
    reader, writer = Pipe(duplex=False)
    with reader, writer:
        os.write(writer.fileno(), b"\x00")
        backup = threading.Timer(3, writer.close)
        backup.start()
        try:
            with pytest.raises(TimeoutError):
                Accelerator._exchange(reader, None, time.monotonic() + 0.1)
        finally:
            backup.cancel()
