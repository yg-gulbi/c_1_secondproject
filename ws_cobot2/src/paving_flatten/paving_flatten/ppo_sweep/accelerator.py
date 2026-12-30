"""ROS와 다른 Python 환경에 모델을 한 번만 올린다. 전용 소켓은 부모와 자식만 상속한다."""
import os
import socket
import subprocess
import sys
import threading
import time
import traceback
from concurrent.futures import Future
from multiprocessing.connection import Connection

import numpy as np

from . import sand_sim as sim


def _serve(pipe, methods):
    while True:
        try:
            op, args = pipe.recv()
            try:
                result = methods[op](*args)
            except Exception as e:
                traceback.print_exc()
                pipe.send((False, f"{op} 실패: {e}"))
            else:
                pipe.send((True, result))
        except (EOFError, OSError):
            return


def _worker(path, device, control, frames):
    from .moving_map import MovingMap
    from .preview_policy import PolicySession

    session = PolicySession(path, device)
    z = sim.terrain(np.random.default_rng(3), 22.5)
    session.warmup(z, 0, sim.Params(clear=2.4))
    # 연속 촬영은 후보 묶음 계산이나 사후 분석이 끝날 때까지 기다리지 않는다.
    current, grid = None, None

    def update(step, area, z_max, points, transform, stamp):
        nonlocal current, grid
        if step != current:
            grid = MovingMap(area, z_max, session.device)
            current = step
        return grid.update(points, transform, stamp)[0]

    threading.Thread(target=_serve, args=(frames, {"map": update}), daemon=True).start()
    control.send((True, session.device))
    _serve(control, {op: getattr(session, op) for op in ("pick", "verify", "preview", "fit")})


class Accelerator:
    """한 채널에 한 요청만 보낸다. 시간 초과 후에는 늦은 응답을 읽지 않고 작업자를 폐기한다."""

    def __init__(self, python, model, out, device="auto"):
        self.process = None
        self.lock = threading.Lock()
        self.camera_lock = threading.Lock()
        self._close_lock = threading.Lock()
        self._closed = False
        self.enabled = False
        self.log = os.path.join(out, "accelerator.log")
        env = dict(os.environ, PYTHONPATH=os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
                   OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="2", MKL_NUM_THREADS="2", TORCHINDUCTOR_COMPILE_THREADS="1")
        start = time.monotonic()
        try:
            a, b = socket.socketpair()
            c, d = socket.socketpair()
            self.control, self.frames = Connection(a.detach()), Connection(c.detach())
            with b, d, open(self.log, "a") as log:
                fds = b.fileno(), d.fileno()
                self.process = subprocess.Popen(
                    [python, "-u", "-m", "paving_flatten.ppo_sweep.accelerator", model, device, *map(str, fds)],
                    env=env, pass_fds=fds, start_new_session=True, stdin=subprocess.DEVNULL,
                    stdout=log, stderr=log)
            ok, self.device = self._exchange(self.control, None, start + 180)
            if not ok or self.device not in ("cpu", "cuda"):
                raise RuntimeError(f"상주 계산 준비 실패: {self.device}")
            self.ready_time = time.monotonic() - start
            self.enabled = True
        except BaseException:
            self.close()
            raise

    @staticmethod
    def _exchange(pipe, request, deadline):
        # poll은 첫 바이트만 기다린다. 큰 점군 송신부터 응답 전체 수신까지 같은 기한을 쓴다.
        reply = Future()

        def transfer():
            try:
                if request is not None:
                    pipe.send(request)
                reply.set_result(pipe.recv())
            except Exception as e:
                reply.set_exception(e)

        threading.Thread(target=transfer, daemon=True).start()
        result = reply.result(timeout=max(0, deadline - time.monotonic()))
        if time.monotonic() > deadline:
            raise TimeoutError("계산 응답 기한 초과")
        return result

    def call(self, op, *args, timeout=60):
        deadline = time.monotonic() + timeout
        channel, lock = (self.frames, self.camera_lock) if op == "map" else (self.control, self.lock)
        # 메인 루프는 아직 끝나지 않은 선계획을 기다리지 않고 실측으로 다시 고른다.
        wait = min(timeout, 0.05) if op in ("pick", "verify") else timeout
        if not lock.acquire(timeout=wait):
            raise TimeoutError("사전 계산 중")
        try:
            if not self.enabled:
                raise RuntimeError("상주 계산 종료")
            try:
                ok, value = self._exchange(channel, (op, args), deadline)
            except BaseException as e:
                self.close()
                if not isinstance(e, Exception):
                    raise
                why = f"{op} 응답 없음 ({timeout}초)" if isinstance(e, TimeoutError) else str(e)
                raise RuntimeError(f"상주 계산 통신 중단: {why}") from e
            if not self.enabled:
                raise RuntimeError("상주 계산 종료")
            if not ok:
                raise ValueError(value)
            return value
        finally:
            lock.release()

    def fit(self, before, after, act, p):
        return self.call("fit", before, after, act, p)

    def close(self):
        with self._close_lock:
            if self._closed:
                return
            self._closed = True
            self.enabled = False
            if self.process is not None and self.process.poll() is None:
                # 계산 전용 자식이 정지된 상태에서도 종료한다. 장치 정리로 지연되면 따로 회수한다.
                self.process.kill()
                try:
                    self.process.wait(timeout=0.5)
                except subprocess.TimeoutExpired:
                    threading.Thread(target=self.process.wait, daemon=True).start()
            for name in ("control", "frames"):
                pipe = getattr(self, name, None)
                if pipe is not None:
                    pipe.close()


if __name__ == "__main__":
    _worker(sys.argv[1], sys.argv[2], Connection(int(sys.argv[3])), Connection(int(sys.argv[4])))
