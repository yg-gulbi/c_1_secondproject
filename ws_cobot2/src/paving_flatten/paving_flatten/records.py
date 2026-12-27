"""쓸기 전후를 비교하고 저장한다. ROS 노드와 GPU 모델을 복제하지 않는다."""
import json
import multiprocessing
import os
import queue
import threading
from copy import deepcopy
from dataclasses import replace

import numpy as np

from . import planner, sand_sim as sim
from .evaluate import WALLS


def comparison(before, after, expect, act, p, dig=None):
    if dig is None:
        dig = planner.fit_dig(before, after, act, WALLS, p)
    fitted = sim.Bed(before, WALLS, replace(p, dig=dig)).push(act).z
    cells = np.abs(expect - before) > 0.5                # 바뀔 것으로 예상한 칸
    rms = lambda e: float(np.sqrt((e[cells] ** 2).mean()))
    result = {"act": act.tolist(), "dig": dig, "error_fitted": rms(after - fitted), "error_expected": rms(after - expect), "error_unchanged": rms(after - before),
              "volume_change_mL": float((after - before).sum() * sim.CELL ** 2 / 1000),
              "flat_before": [float(x) for x in planner.score(before)[:2]], "flat_after": [float(x) for x in planner.score(after)[:2]]}
    message = (f"파고든 깊이 {dig:.1f} mm (예상 {p.dig}), 바뀐 칸의 오차 {result['error_expected']:.2f} mm, 깊이를 맞추면 {result['error_fitted']:.2f} mm (그대로라고 보면 {result['error_unchanged']:.2f}), "
               f"블록 폭으로 평균 낸 높이의 (평균, 최대) 차이 {np.round(result['flat_before'], 2).tolist()} -> {np.round(result['flat_after'], 2).tolist()} mm")
    return result, fitted, message


def save(out, name, info, act, **maps):
    with open(os.path.join(out, name + ".json"), "w") as f:
        json.dump(info, f, ensure_ascii=False, indent=1)
    np.savez_compressed(os.path.join(out, name + ".npz"), **maps)

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams["font.family"] = ["Noto Sans CJK JP", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    shown = {"쓸기 전": maps["before"], "예상": maps["expect"]}
    if "after" in maps:
        shown |= {"쓸기 후 (실제)": maps["after"], "실제 - 예상": maps["after"] - maps["expect"], "실제 - 깊이를 맞춘 계산": maps["after"] - maps["fitted"]}
    fig, axes = plt.subplots(len(shown), 1, figsize=(10, 2.7 * len(shown)), layout="constrained", sharex=True)
    try:
        lo, hi = np.percentile(maps["before"], [1, 99])
        for ax, (title, z) in zip(axes, shown.items()):
            kw = dict(cmap="RdBu_r", vmin=-5, vmax=5) if "-" in title else dict(cmap="viridis", vmin=lo, vmax=hi)
            im = ax.imshow(z.T, origin="lower", extent=(0, sim.SHAPE[0] * sim.CELL, 0, sim.SHAPE[1] * sim.CELL), **kw)
            fig.colorbar(im, ax=ax, label="차이 (mm)" if "-" in title else "카메라 높이 (mm)")
            for (u, v), line in ((act[:2], "--"), (act[2:4], "-")):              # 날의 시작(점선)과 끝(실선)
                d = sim.Params().blade / 2 * np.array([np.sin(np.radians(act[4])), np.cos(np.radians(act[4]))])
                ax.plot([u - d[0], u + d[0]], [v - d[1], v + d[1]], line, color="red", lw=2)
            ax.annotate("", act[2:4], act[:2], arrowprops=dict(arrowstyle="->", color="red", lw=1.5))
            ax.set(title=title, ylabel="폭 방향 v (mm)")
        axes[-1].set_xlabel("인도 길이 방향 u (mm) · 빨강: 날의 시작(점선)에서 끝(실선)")
        fig.savefig(os.path.join(out, name + ".png"), dpi=130)
    finally:
        plt.close(fig)


def _writer(out, channel):
    """계획·결과 그림을 한 프로세스에서 순서대로 그린다."""
    with channel:
        while True:
            try:
                name, args, dig = channel.recv()
            except EOFError:
                return
            try:
                if "info" in args:
                    save(out, name, args["info"], args["act"], **args["maps"])
                    message = "계획 저장 완료"
                else:
                    before, after, act, p = (args[k] for k in ("before", "after", "act", "p"))
                    # 벽을 피해 옮긴 경로가 계획과 다를 수 있으므로 실제 명령 경로로 예측한다.
                    expect = sim.Bed(before, WALLS, p).push(act).z
                    info, fitted, message = comparison(before, after, expect, act, p, dig)
                    save(out, name, info, act, before=before, after=after, expect=expect, fitted=fitted)
            except Exception as e:
                message = f"기록하지 못함: {type(e).__name__}: {e}"
            channel.send(f"{name} {message}")


class Records:
    """계획 제출 때 입력을 복사한다. 기록 계산과 파일 쓰기는 로봇의 응답을 막지 않는다."""

    def __init__(self, out, fit=None):
        self.fit = fit
        self.jobs, self.messages = queue.SimpleQueue(), queue.SimpleQueue()
        self.cancelled = threading.Event()
        self.thread = None
        self.channel = None
        try:
            ctx = multiprocessing.get_context("spawn")
            self.channel, child = ctx.Pipe()
            with child:
                self.writer = ctx.Process(target=_writer, args=(out, child), daemon=True)
                self.writer.start()
            self.thread = threading.Thread(target=self._work, daemon=True)
            self.thread.start()
        except Exception as e:
            self.messages.put(f"기록 프로세스 시작 실패: {e}")
            if self.channel is not None:
                self.channel.close()
            self.thread = None

    def _submit(self, name, **args):
        if not self.thread or not self.thread.is_alive():
            self.messages.put(f"{name} 기록하지 못함: 기록 프로세스 종료")
            return
        try:
            self.jobs.put((name, deepcopy(args)))
        except Exception as e:
            self.messages.put(f"{name} 기록하지 못함: {type(e).__name__}: {e}")

    def plan(self, name, info, area, act, **maps):
        self._submit(name, info=info, act=act, maps=maps)

    def compare(self, name, before, after, act, area, p):
        self._submit(name, before=before, after=after, act=act, p=p)

    def _work(self):
        with self.channel:
            while (job := self.jobs.get()) is not None and not self.cancelled.is_set():
                name, args = job
                dig = None
                if self.fit is not None and "after" in args:
                    try:
                        value = float(self.fit(args["before"], args["after"], args["act"], args["p"]))
                        if not np.isfinite(value):
                            raise ValueError("유한하지 않은 깊이")
                        dig = value
                    except Exception as e:
                        self.messages.put(f"{name} 파임 추정 실패, CPU로 다시 계산: {e}")
                if self.cancelled.is_set():
                    return
                try:
                    self.channel.send((name, args, dig))
                    self.messages.put(self.channel.recv())
                except Exception as e:
                    self.messages.put(f"{name} 기록하지 못함: {type(e).__name__}: {e}")

    def poll(self):
        messages = []
        while True:
            try:
                messages.append(self.messages.get_nowait())
            except queue.Empty:
                return messages

    def close(self, cancel=False):
        """정상 종료는 반납 후에만 기다린다. 비상 정지 때는 계산·그림을 기다리지 않는다."""
        if self.thread is None:
            return self.poll()
        self.jobs.put(None)
        try:
            if not cancel:
                self.thread.join(timeout=120)
                if not self.thread.is_alive():
                    self.writer.join(timeout=3)
        finally:
            if self.thread.is_alive() or self.writer.is_alive():
                self.cancelled.set()
                self.messages.put("기록 중단. 저장이 끝나지 않은 파일이 있을 수 있음")
                if self.writer.is_alive():
                    self.writer.kill()
            self.thread = None
        return self.poll()
