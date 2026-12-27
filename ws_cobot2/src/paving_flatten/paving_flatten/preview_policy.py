"""다음 쓸기를 미리 계산하는 상주 정책. ROS와 로봇 명령은 사용하지 않는다.

실측 지도 한 장에 대한 선택과 재검사는 choose.main과 같은 CPU 계산이다.
예측 지도에서의 후보 비교와 사후 깊이 추정만 GPU 묶음 계산을 사용한다.
"""
from dataclasses import replace

import numpy as np
import torch

from . import choose, planner, ppo, sand_sim as sim, sand_torch as st
from .evaluate import WALLS


def _array(value, shape):
    x = np.asarray(value, dtype=float)
    if x.shape != shape or not np.isfinite(x).all() or np.any(np.abs(x) > np.finfo(np.float32).max):
        raise ValueError(f"유한한 {shape} 배열이 필요함")
    return x


def _view(z, flip):
    """뒤집은 지도와 같은 순서로 네 벽을 정렬한다."""
    if flip not in range(4):
        raise ValueError("지도 방향은 0~3")
    walls = WALLS
    if flip & 1:
        z, walls = z[::-1], walls[[1, 0, 2, 3]]
    if flip & 2:
        z, walls = z[:, ::-1], walls[[0, 1, 3, 2]]
    return torch.from_numpy(z.copy()).float(), walls


def _physical(act, flip):
    """choose.main과 같이 32비트 반올림 여유를 한 번만 넣는다."""
    a = act.double().cpu().numpy()
    if not np.isfinite(a).all():
        raise ValueError("후보 검사에서 유효하지 않은 값이 나옴")
    a[5:7] += 0.02
    return choose.flipped(a, flip)


class PolicySession:
    """모델 하나를 작업 종료까지 재사용한다. 입력 지도와 날 높이의 단위는 mm."""

    def __init__(self, path, device="auto"):
        if device == "auto":
            device = "cuda" if torch.cuda.is_available() else "cpu"
        if device not in ("cpu", "cuda"):
            raise ValueError(f"지원하지 않는 장치 {device}")
        self.device = device
        self.net = ppo.Policy()
        self.net.load_state_dict(torch.load(path, map_location="cpu", weights_only=True))
        self.net.eval()

    def _decode(self, z, n, p):
        mean = z.mean((1, 2))
        code = self.net(z - mean[:, None, None], z.new_full((len(z),), float(n)), greedy=True)[0]
        acts = ppo.decode(code, mean + p.dig)
        if not torch.isfinite(acts).all():
            raise ValueError("정책이 유효한 후보를 반환하지 않음")
        return acts

    @torch.no_grad()
    def pick(self, z, n, p, flip=0):
        """실측 지도에서 새로 선택한 후보 [8]. flip은 choose.flipped와 같다."""
        x, walls = _view(_array(z, sim.SHAPE), flip)
        act = self._decode(x[None], n, p)
        return _physical(ppo.safe(st.Beds(x[None], walls, p), act)[0], flip)

    @torch.no_grad()
    def verify(self, z, n, p, flip, action):
        """미리 고른 실제 좌표의 후보를 새 지도와 새 파임 깊이로 다시 검사한다.

        로봇 쪽에서는 반환값에 gentle과 최종 한도·벽 검사를 그대로 적용한다.
        """
        x, walls = _view(_array(z, sim.SHAPE), flip)
        a = choose.flipped(_array(action, (8,)), flip)
        if abs(a[4]) > 90 or abs(a[7]) > ppo.TILT:
            raise ValueError("정책이 허용하는 각도를 벗어난 후보")
        a[5:7] -= 0.02
        act = torch.from_numpy(a[None]).float()
        return _physical(ppo.safe(st.Beds(x[None], walls, p), act)[0], flip)

    @torch.no_grad()
    def preview(self, z, n, p):
        """예상 최대 높이 편차(mm)가 작은 순서. order에 든 후보만 verify에 넘긴다.

        acts와 scores의 인덱스는 flip이다. CPU에서는 첫 방향만 시뮬레이션한다.
        한도를 넘거나 계산을 생략한 방향의 점수는 None이다.
        """
        z = _array(z, sim.SHAPE)
        views, walls = zip(*(_view(z, i) for i in range(4)))
        batch = torch.stack(views)
        acts = self._decode(batch, n, p)
        count = 4 if self.device == "cuda" else 1
        beds = st.Beds(batch[:count].to(self.device), np.stack(walls[:count]), p)
        acts[:count] = ppo.safe(beds, acts[:count].to(self.device)).cpu()
        physical = np.stack([_physical(a, i) for i, a in enumerate(acts)])

        # 실제 좌표계에서 한 번 더 밀어 본다. 한도에 걸린 방향은 순위에서 뺀다.
        a = torch.as_tensor(physical[:count], device=self.device, dtype=torch.float32)
        base = st.Beds(batch[:1].expand(count, -1, -1).to(self.device), WALLS, p)
        pushed = base.push(a)
        peak = st.sweep(base.z, a, base.p)[1]
        spill = pushed.amount()[1] - base.amount()[1]
        worst = st.score(pushed.z)[1]
        ok = st.fits(a, base.p) & (peak <= ppo.PUSH) & (spill <= 0.11) & torch.isfinite(worst)
        scores = [None] * 4
        for i, (valid, score) in enumerate(zip(ok.tolist(), worst.tolist())):
            if valid:
                scores[i] = score
        order = sorted((i for i in range(count) if scores[i] is not None), key=scores.__getitem__)
        return dict(order=order, acts=physical.tolist(), scores=scores)

    @torch.no_grad()
    def fit(self, before, after, act, p):
        """사후 기록용 파임 깊이. planner.fit_dig의 13개, 9개 후보를 두 묶음으로 비교한다."""
        before, after, act = _array(before, sim.SHAPE), _array(after, sim.SHAPE), _array(act, (8,))
        if self.device == "cpu":
            return planner.fit_dig(before, after, act, WALLS, p)
        z, target, a = (torch.as_tensor(np.ascontiguousarray(x), device=self.device, dtype=torch.float32)
                        for x in (before, after, act))

        def best_of(digs):
            params = [replace(p, dig=float(dig)) for dig in digs]
            beds = st.Beds(z.expand(len(digs), -1, -1), WALLS, params)
            predicted = beds.push(a.expand(len(digs), -1)).z
            errors = (predicted - target).abs().mean((1, 2))
            if not torch.isfinite(errors).all():
                raise ValueError("파임 깊이 후보의 오차가 유한하지 않음")
            return digs[errors.argmin().item()]

        best = best_of(np.arange(-1, 5.01, 0.5))
        return float(best_of(np.arange(best - 0.4, best + 0.41, 0.1)))

    def warmup(self, z, n, p):
        """동작 전에 신경망과 CUDA 시뮬레이션을 한 번 돌려 컴파일을 마친다."""
        if self.device == "cuda":
            sample = self.preview(z, n, p)
            self.fit(z, z, sample["acts"][0], p)
        else:
            with torch.no_grad():
                self._decode(_view(_array(z, sim.SHAPE), 0)[0][None], n, p)
