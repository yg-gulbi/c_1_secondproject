"""매회 다시 고르는 PPO의 지형 예측과 실측. 로봇 명령은 만들지 않는다."""
import time
from pathlib import Path

import numpy as np

from . import height_map as hmap, planner, sand_sim as sim
from .lookahead import LiveSweep
from .moving_map import MIN_DEPTH, TTL

LAST, EVERY = 15, 5
STOP = 1.95                      # 최대 편차가 이 이하면 정상 종료 (mm, 2026-12-29 사용자 결정. 이전 planner.STOP 1.45). 다른 모드와 학습은 그대로
SMALL = 3.0                      # 8 x 8 mm 평균 높이도 모두 전체 평균에서 이 안이어야 정상 종료 (mm, 2026-12-30 사용자 결정). 학습은 2.5, 실제 바닥은 알갱이로 2.1~2.7 튄다
MARGIN = 2 * sim.CELL
U, V = (np.indices(sim.SHAPE) + .5) * sim.CELL


def small(z):
    """8 x 8 mm 로 평균 낸 높이가 전체 평균에서 벗어난 양 (mm). 벽 옆 4 mm 는 복사한 값이라 뺀다. 학습의 합격 판정과 같은 계산."""
    z = np.asarray(z, float)
    e = (z - z[1:-1, 1:-1].mean())[2:-2, 2:-2]
    return np.lib.stride_tricks.sliding_window_view(e, (4, 4)).mean((-2, -1))


def finished(z):
    """정상 종료: 24 mm 평균의 최대 편차가 STOP 이하이고, 구석까지 모든 8 x 8 mm 칸이 SMALL 안이다."""
    return bool(planner.flat(z, STOP) and np.abs(small(z)).max() <= SMALL)


def measured(grid):
    """계획용 가장자리 복제와 결측 보간을 제외한 실측값만 돌려준다."""
    return np.pad(grid.z, 2, constant_values=np.nan)


def stopped(folder, info, area):
    """촬영 사이에 벽 기준을 다시 잡더라도 직전 쓸기의 좌표로 비교할 수 있게 한다."""
    with np.load(Path(folder) / "raw.npz") as data:
        points = data["points"].astype(float)
    local = area.to_local(hmap.transform(points, np.asarray(info["T_base_cloud"])))
    return hmap.build(local, area.length, area.width, margin=MARGIN, z_max=info["z_max"])


# 벽에서 0~2, 2~4 mm 칸에 벽 윗면이 섞여 찍히는 비율과 벽 윗면 높이 (mm). 순서: 로봇 쪽 끝, 먼 쪽 끝, -Y, +Y
# 2026-12-29 실기 지도 52장에서 6~12 mm 안쪽 높이와 비교해 구했다. 카메라, 찍는 자세, 벽을 바꾸면 다시 구한다.
MIX = np.array([[.40, .20], [.42, .21], [.28, .12], [.56, .34]])
WALL = np.array([29.3, 30.7, 29.0, 29.9])
FLOOR = 14.                      # 이보다 낮게 나오면 이 값으로 본다. 바닥 돌기 윗면 약 16


def unmix(raw, z):
    """벽 옆 4 mm 를 복사한 값 대신 실측으로 바꾼다. raw: 벽까지 그대로 만든 지도, z: 계획용 지도. 실측이 없는 칸은 z 를 둔다."""
    keep, mixed = np.ones(sim.SHAPE), np.zeros(sim.SHAPE)
    for k in range(4):
        w = np.zeros(sim.SHAPE)
        line = np.moveaxis(w, k // 2, 0)[::1 if k % 2 == 0 else -1]
        line[:2] = MIX[k][:, None]
        mixed, keep = mixed * (1 - w) + w * WALL[k], keep * (1 - w)      # 구석에서는 두 벽이 차례로 섞인 것으로 본다
    edge = (keep < 1) & np.isfinite(raw)
    return np.where(edge, np.clip((raw - mixed) / keep, FLOOR, WALL.max()), z)


def to_walls(folder, info, area, z):
    """정지 촬영의 점군에서 벽 옆 4 mm 까지 실측을 넣은 계획용 지도."""
    with np.load(Path(folder) / "raw.npz") as data:
        points = data["points"].astype(float)
    local = area.to_local(hmap.transform(points, np.asarray(info["T_base_cloud"])))
    return unmix(hmap.build(local, area.length, area.width, margin=0, z_max=info["z_max"]).z, z)


def track(act):
    """cut_depth와 같은 경로 중앙의 실제 날 통과 위치와 명령 높이."""
    dx, dy = act[2:4] - act[:2]
    du, dv = np.sin(np.radians(act[4])), np.cos(np.radians(act[4]))
    det = dx * dv - dy * du
    if abs(det) < 1e-6:
        return np.zeros(sim.SHAPE, bool), np.zeros(sim.SHAPE)
    x, y = U - act[0], V - act[1]
    t, s = (x * dv - y * du) / det, (dx * y - dy * x) / det
    tip = act[5] + (act[6] - act[5]) * t + s * np.tan(np.radians(act[7]))
    return (t > .12) & (t < .88) & (abs(s) < 25), tip


def merge(prediction, observation, act):
    """지나간 폭에서 관측이 부족하면 전체 촬영을 요청한다. 예측 칸은 별도로 유지한다."""
    if observation is None or observation.shape != sim.SHAPE:
        return None
    valid = np.isfinite(observation)
    if (track(act)[0] & valid).sum() <= 150:
        return None
    return np.where(valid, observation, prediction)


def fit(before, after, act, maximum):
    """실측 하강량과 가장 잘 맞는 날끝 아래 깊이를 찾는다. 기존 틈 자체를 하강으로 세지 않는다."""
    middle, tip = track(act)
    pairs = middle & np.isfinite(before) & np.isfinite(after)
    if pairs.sum() <= 150:
        return None
    # 쓸기 전 24, 명령 25, 쓴 뒤 22라면 2 mm 내려간 결과를 설명하는 파임은 3 mm.
    candidates = np.arange(round(maximum * 10) + 1) / 10
    predicted = np.minimum(before[pairs], tip[pairs] - candidates[:, None])
    errors = np.mean(np.abs(predicted - after[pairs]), axis=1)
    best = np.argmin(errors)
    if errors[best] >= np.mean(abs(before[pairs] - after[pairs])) or np.isclose(errors, errors[best]).sum() != 1:
        return None
    return float(candidates[best])


SURE = 1.2                       # 예상한 파임이 이보다 얕으면 지도 잡음과 구별되지 않아 판단하지 않는다 (mm)
LESS, LEAST_DIG = .7, 1.5         # 덜 파였을 때 한 번에 줄이는 한도와 가장 작은 파임 (mm). 작게 볼수록 날이 더 내려간다. 1.5 면 실제로 2.7 파여도 미는 양이 한도 10 mL 안 (20:09 실기 지형)


def shallow(before, after, act, dig):
    """파일 것으로 본 자리가 예상의 절반도 낮아지지 않았으면 줄인 파임, 아니면 None.

    fit 은 실제로 낮아진 쓸기에서만 값을 낸다. 파임을 크게 잡으면 날을 들게 되어 닿지 않고, 닿지 않으니 값도 고치지 못했다 (2026-12-29 20:09 실기, 8번 내내 2.9).
    """
    middle, tip = track(act)
    cut = middle & np.isfinite(before) & np.isfinite(after) & (before > tip - dig + .5)
    if cut.sum() <= 150:
        return None
    expected, real = (before - tip + dig)[cut].mean(), (before - after)[cut].mean()
    if expected < SURE or real >= expected / 2:
        return None
    tries = np.arange(0, dig + 1e-6, .1)
    errors = [np.abs(np.minimum(before[cut], tip[cut] - d) - after[cut]).mean() for d in tries]
    new = float(max(tries[np.argmin(errors)], dig - LESS, LEAST_DIG))
    return new if new < dig - 1e-6 else None


class RollingSweep(LiveSweep):
    """TCP 진행률로 예측을 갱신한다. 날 뒤에서 본 값만 같은 쓸기 내에서 0.3초까지 보존한다."""

    def __init__(self, out, step, area, info, z, act, p, topic, ends, stages):
        super().__init__(None, out, step, area, info, z, act, p, topic, plan=False)
        self.origin = np.asarray(ends[0][:2])
        self.direction = np.asarray(ends[1][:2]) - self.origin
        self.stages = stages
        self.prediction = self.current = z
        self.timeline = []
        self.raised = np.inf
        self.seen = np.full(sim.SHAPE, -np.inf)
        self.samples = np.full(sim.SHAPE, np.nan)
        self.stamp = -np.inf

    def progress(self, pose):
        d = self.direction
        fraction = np.clip((pose[:2] - self.origin) @ d / max(d @ d, 1e-9), 0., 1.)
        return int(fraction * (len(self.stages) - 1))

    def advance(self, stamp, pose):
        # 카메라가 안 보일 때도 진행한다. 힘 감시 중에는 미리 계산한 지도만 선택한다.
        index = self.progress(pose)
        if not self.timeline or index > self.timeline[-1][1]:
            self.prediction = self.stages[index]
            self.timeline.append((stamp, index))

    def update(self, points, transform, stamp, pose):
        if self.stop.is_set() or stamp <= self.stamp or not 0 <= time.time() - stamp <= TTL:
            return
        self.stamp = stamp
        xyz = points[np.isfinite(points).all(axis=1) & (points[:, 2] > 0)]
        local = self.area.to_local(hmap.transform(xyz, transform))
        keep = ((local[:, :2] >= 0) & (local[:, :2] < [self.area.length, self.area.width])).all(1)
        local, xyz = local[keep], xyz[keep]
        high = self.info["z_max"]
        local[(xyz[:, 2] <= MIN_DEPTH) | (local[:, 2] < 0), 2] = high + 1
        grid = hmap.build(local, self.area.length, self.area.width, margin=MARGIN, z_max=high, max_high=0)
        obs = measured(grid)
        index = self.progress(pose[:3, 3])
        lifted = stamp >= self.raised
        if not lifted:
            # 날 앞의 더미와 날 주위는 아직 변한다. 뒤쪽만 이동 지도에 반영한다.
            d = self.act[2:4] - self.act[:2]
            here = self.act[:2] + d * index / (len(self.stages) - 1)
            behind = (here[0] - U) * d[0] + (here[1] - V) * d[1]
            obs[behind <= np.linalg.norm(d) * self.p.blade / 2] = np.nan
        else:
            index = len(self.stages) - 1
        blocked = np.pad(grid.state == hmap.OCCLUDED, 2)
        valid = np.isfinite(obs)
        self.seen[blocked] = -np.inf
        self.samples[valid], self.seen[valid] = obs[valid], stamp
        fresh = stamp - self.seen <= TTL
        self.current = np.where(fresh, self.samples, self.stages[index])
        self.frames += 1
        np.savez(self.folder / f"cloud_{self.frames:04d}.npz", points=xyz, T_base_cloud=transform,
                 stamp=stamp, observed=obs, index=index, lifted=lifted, fused=self.current, blocked=blocked)
        if lifted and not self.stop.is_set() and 0 <= time.time() - stamp <= TTL:
            if blocked.any() or not valid.any():
                self.messages.append("상승 후 관측에 가림 또는 유효점 없음. 전체 재촬영")
            self.observed.set()

    def finish(self):
        """상승 완료 후의 새 프레임이 있어야 이번 쓸기의 최신 실측을 채택한다."""
        self.close()
        if not self.observed.is_set() or self.messages or (self.camera_thread and self.camera_thread.is_alive()):
            return None
        age = time.time() - self.seen
        return np.where((age >= 0) & (age <= TTL), self.samples, np.nan)
