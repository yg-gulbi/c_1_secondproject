"""깊이 지도에 등록한 사각형 주변에서 색 영상의 안쪽 경계선을 직접 측정한다 (mm, 도)."""
from dataclasses import dataclass, replace

import cv2
import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.optimize import least_squares

from .site import Area

SURFACE = 28.6               # 작업대 벽의 안쪽 모서리 높이. 돌기 윗면은 사용하지 않는다.
LIMIT = 5.0                  # 등록 위치와의 허용 차이, 보이지 않는 끝의 안쪽 여유 (mm)
STRIP = 4.0                  # 서로 겹치지 않는 경계 구간 길이
MOUNT_DEG = .3               # F8-4 가상 시험의 카메라 장착 회전 오차 범위
STEP = .125                 # 경계에 수직으로 밝기를 비교하는 간격 (mm)
OFFSETS = np.arange(-7.5, 7.51, STEP)


@dataclass(frozen=True)
class Boundary(Area):
    # 경로 좌표계의 크기를 고정하고 안쪽으로 더 들어온 네 면은 간격 검사에만 반영한다.
    inset: tuple             # 가까운 끝, 먼 끝, -Y, +Y
    anchors: tuple           # 양옆 벽을 잰 구간의 중앙값 (구역 중심 기준 길이 방향 mm)


def _project(shape, K, T, area, axis, side, hide):
    """위치별 벽 탐색 범위를 투영한다. 화면 밖과 공구 뒤는 제외한다."""
    size = np.array([area.length, area.width])
    along = np.arange(4, size[1 - axis] - 4, .25)
    across = size[axis] - OFFSETS if side else OFFSETS
    s, d = np.meshgrid(along, across, indexing="ij")
    uv = np.stack((s, d) if axis else (d, s), axis=-1).reshape(-1, 2)
    xyz = np.column_stack((area.to_base(uv), np.full(len(uv), SURFACE)))
    q = (xyz - T[:3, 3]) @ T[:3, :3] @ K.T
    if not np.isfinite(q).all() or (q[:, 2] <= 0).any():
        raise ValueError("벽 모서리 투영 오류")
    xy = (q[:, :2] / q[:, 2:]).reshape(*s.shape, 2).astype(np.float32)
    x, y = xy.transpose(2, 0, 1)
    valid = (x >= 3) & (x < shape[1] - 4) & (y >= 3) & (y < shape[0] - 4)
    if hide is not None:
        valid &= ~((x > hide[0]) & (x < hide[2]) & (y > hide[1]))
    visible = valid.all(1)
    groups = (along[visible] // STRIP).astype(int)
    sections = [np.flatnonzero(groups == g) for g in np.unique(groups)]
    return xy[visible], along[visible], [idx for idx in sections if len(idx) >= 12]


def both_visible(shape, K, T, area, hide):
    """양옆을 최소 네 구간씩 볼 수 없는 후보는 팔을 움직이기 전에 제외한다."""
    return all(len(_project(shape, K, T, area, 1, side, hide)[2]) >= 4 for side in (0, 1))


def _profiles(image, K, T, area, axis, side, hide, *, overview=False):
    """변을 따라 0.25 mm마다 직각 방향으로 밝기 변화를 잰다."""
    xy, along, sections = _project(image.shape, K, T, area, axis, side, hide)
    if not sections:
        return np.empty((0, 2)), 0
    colors = cv2.remap(image, xy, None, cv2.INTER_LINEAR).astype(np.float32)
    grad = np.gradient(gaussian_filter1d(colors, 1.2, axis=1), axis=1)
    # 같은 변에서도 표면 재질이 달라질 수 있어 구간 안에서만 변화 방향의 일치를 요구한다.
    positions = np.array([along[idx].mean() for idx in sections])
    energy = np.linalg.norm([np.median(grad[idx], axis=0) for idx in sections], axis=2)
    # 반사 한 곳의 강한 모서리보다 여러 구간에서 이어지는 선을 우선한다.
    arm = (positions - (area.length if axis else area.width) / 2) * (1 if axis != side else -1)
    slopes = np.tan(np.deg2rad(np.arange(-1.5, 1.51, .1))) if overview else np.zeros(1)
    shifts = np.arange(-LIMIT, LIMIT + .01, STEP)
    idx = np.rint((shifts[None, :, None] + slopes[:, None, None] * arm - OFFSETS[0]) / STEP).astype(int)
    vote = np.clip(gaussian_filter1d(energy, 1.6, axis=1) - 1.5, 0, 6)
    scores = vote[np.arange(len(arm)), idx.clip(0, len(OFFSETS) - 1)].sum(2)
    i, j = np.unravel_index(scores.argmax(), scores.shape)
    expected = shifts[j] + slopes[i] * arm
    k = np.where(np.abs(OFFSETS - expected[:, None]) < .75, energy, 0).argmax(1)
    peak = energy[np.arange(len(k)), k]
    good = (peak >= 2.5) & (peak > 2.5 * np.median(energy, axis=1)) & (np.abs(OFFSETS[k] - expected) < .75)
    return np.column_stack((arm[good], OFFSETS[k[good]])), len(sections)


def heading(image, K, T, area, hide=None, *, centerline=False):
    """전체 사진에서 긴 두 벽의 공통 방향을 구한다. BASE 계획에는 두 벽 사이 중심선도 쓴다."""
    groups = [_profiles(image, K, T, area, 1, side, hide, overview=True)[0] for side in (0, 1)]
    minimum = int(np.ceil(area.length / (2 * STRIP)))
    if any(len(g) < minimum for g in groups):
        raise ValueError("전체 사진에서 양옆 벽이 충분히 보이지 않음")

    def errors(x):
        return np.concatenate([g[:, 0] * x[2] + x[i] - g[:, 1] for i, g in enumerate(groups)])

    fit = least_squares(errors, np.zeros(3), loss="soft_l1", f_scale=.18).x
    residual = np.abs(errors(fit))
    angle = float(np.degrees(np.arctan(fit[2])))
    if (np.max(abs(fit[:2])) > LIMIT or abs(fit[:2].sum()) > LIMIT or
            np.percentile(residual, 90) > .8 or abs(angle) > 1.5):
        raise ValueError("전체 사진의 벽 위치·폭·잔차·방향 기준 미달")
    support = []
    for g, r in zip(groups, np.split(residual, [len(groups[0])])):
        arms = g[r <= .5, 0]
        if len(arms) < minimum or arms.min() > -area.length / 4 or arms.max() < area.length / 4:
            raise ValueError("양옆 벽의 앞뒤 구간이 함께 보여야 함")
        support.append(len(arms))
    evidence = dict(support=support, delta_deg=angle, residual_mm=float(np.median(residual)))
    if centerline:
        # 양쪽 변에서 안쪽이 각각 +v, -v다. 길이 방향 위치는 깊이 지도의 측정값을 유지한다.
        offset = float((fit[0] - fit[1]) / 2)
        center = area.to_base([area.length / 2, area.width / 2 + offset])
        area = replace(area, center=tuple(center.tolist()))
        evidence.update(center_offset_mm=offset, side_inset_mm=max(0., float(fit[0] + fit[1]) / 2))
    return replace(area, yaw=area.yaw + angle), evidence


def find(image, K, T, area, hide=None):
    """근접 사진에서는 전체 사진의 방향을 유지하고 각 벽까지 직각 거리만 잰다."""
    seen, support, residuals = [], [], []
    fit = np.zeros(4)
    anchors = np.zeros(2)
    for i in range(4):
        samples, count = _profiles(image, K, T, area, i // 2, i % 2, hide)
        seen.append(count)
        if count < 4 or not len(samples):
            support.append(0)
            continue
        fit[i] = np.median(samples[:, 1])
        delta = np.abs(samples[:, 1] - fit[i])
        support.append(int((delta <= .5).sum()))
        if i >= 2 and support[-1]:
            anchors[i - 2] = np.median(samples[delta <= .5, 0]) * (1 if i == 2 else -1)
        residuals.extend(delta)
    support = np.array(support)
    enough = support >= np.maximum(4, .5 * np.array(seen))
    if not enough[2:].all() or any(n >= 4 and not ok for n, ok in zip(seen, enough)):
        raise ValueError(f"안쪽 경계선 부족 (4 mm 구간 {support.tolist()} / {seen})")
    if support.sum() < 16 or np.percentile(residuals, 90) > .8:
        raise ValueError("경계선 길이·잔차 기준 미달")
    low, high = fit[:4:2], fit[1:4:2]
    diff = low + high
    if np.max(abs(fit[:4])) > LIMIT or np.max(abs(diff)) > LIMIT:
        raise ValueError("벽 위치 또는 작업 영역 크기가 깊이 기준에서 5 mm 넘게 벗어남")
    move = (low - high) / 2
    inset = np.repeat(np.maximum(diff, 0) / 2, 2)
    if not enough[:2].all():
        move[0] = low[0] if enough[0] else -high[0] if enough[1] else 0.
        inset[:2] = [0. if ok else LIMIT for ok in enough[:2]]
    center = area.to_base(np.array([area.length, area.width]) / 2 + move)
    found = Boundary(area.length, area.width, tuple(center.tolist()), area.yaw, tuple(inset.tolist()),
                     tuple((anchors - move[0]).tolist()))
    info = dict(support=support.tolist(), visible=seen, inward_mm=[v if ok else None for v, ok in zip(fit[:4].tolist(), enough)],
                inset_mm=list(found.inset), anchors_mm=list(found.anchors), residual_mm=float(np.median(residuals)))
    return found, info
