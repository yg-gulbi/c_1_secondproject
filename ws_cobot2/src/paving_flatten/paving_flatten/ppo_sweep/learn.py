"""쓸기 선택 학습. 여러 지형을 끝까지 쓸어 본 기록으로 '앞으로 몇 번 더 쓸어야 하는지'를 신경망이 배운다. 로봇 명령은 만들지 않는다.

python3 -m paving_flatten.learn play --out 폴더 [--n 600] [--first 100000] [--net net.pt]     쓸어 본 기록을 모은다. net 이 없으면 지금 방식이 고른다
python3 -m paving_flatten.learn fit --out 폴더 --data 폴더 [폴더 ...]                          기록으로 신경망을 가르쳐 net.pt 를 만든다
성적은 evaluate 의 --net 과 --look 12 로 잰다. 시험 지형(1000~1099)은 학습에 쓰지 않는다.
"""
import argparse
import glob
import os
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from datetime import datetime

import numpy as np
import torch
from torch import nn

from . import planner, sand_sim as sim, sand_torch as st
from .evaluate import NOISE, WALLS

RANGE = dict(dig=(0.5, 3.5), repose=(26, 38), moving=(12, 38), shift=(0, 3))      # 계획이 모르는 자갈 값
HEIGHT, ROUGH, LONGEST, LOOK = (19, 27), (2, 12), 25, 12
FAIL = 10.0                                                            # 끝내 평평하지 않으면 쓸기 10번, 밖으로 1 mL 흘려도 10번으로 친다


def play(job):
    """지형 하나를 끝까지 쓸고, 찍은 지도와 쓸기를 모두 저장한다."""
    seed, out, net = job
    torch.set_num_threads(1)
    rng = np.random.default_rng(seed)
    real = sim.Params(**{k: rng.uniform(*v) for k, v in RANGE.items()})
    bed = sim.Bed(planner.rough(sim.terrain(rng, rng.uniform(*HEIGHT)), rng.uniform(*ROUGH)), WALLS, real)
    for _ in range(rng.integers(0, 3)):                                # 아무 쓸기나 0~2번. 지금 방식이 고르지 않을 지형도 겪게 한다
        a = planner.candidates(rng, bed.z.mean() + real.dig, 50)
        a = a[(sim.sweep(bed.z, a, real)[1] <= 15) & sim.fits(a)]
        bed = bed.push(a[0]) if len(a) else bed
    maps, amount = [], []

    def see(b):
        maps.append(b.z + rng.normal(0, NOISE, sim.SHAPE))
        amount.append(b.amount())
        return maps[-1]

    acts, bed, _ = planner.run(bed, see, WALLS, rng, LONGEST, **(dict(judge=judge(net), look=LOOK) if net else {}))
    z = np.array(maps)
    np.savez_compressed(os.path.join(out, f"{seed}.npz"), z=(z - z.mean((1, 2), keepdims=True)).astype(np.float16), mean=z.mean((1, 2)), amount=amount,
                        acts=np.reshape(acts, (-1, 8)), flat=planner.flat(bed.z), real=[getattr(real, k) for k in RANGE])
    return len(acts), planner.flat(bed.z), amount[-1][1] - amount[0][1]


def features(z, mean):
    """지도에서 바로 구하는 값 8개: 네 벽까지 남은 높이, 지금 방식의 점수들. z: 평균을 뺀 지도 [N, u, v]."""
    return np.column_stack([(WALLS - np.reshape(mean, (-1, 1))) / 5, np.column_stack(planner.score(z)) / 3, planner.cost(z) / 10]).astype(np.float32)


class Net(nn.Module):
    def __init__(self):
        super().__init__()
        size = [1, 16, 32, 64]
        self.map = nn.Sequential(*(x for i, o in zip(size, size[1:]) for x in (nn.Conv2d(i, o, 3, 2, 1), nn.ReLU(), nn.Conv2d(o, o, 3, 1, 1), nn.ReLU())), nn.Flatten())
        self.out = nn.Sequential(nn.Linear(64 * 19 * 5 + 8, 128), nn.ReLU(), nn.Linear(128, 1))

    def forward(self, z, x):
        return self.out(torch.cat([self.map(z[:, None] / 3), x], 1))[:, 0]


def left(path, dev="cpu"):
    """지도 여러 장 [B, u, v] → 앞으로 더 쓸 횟수 [B] 를 돌려주는 함수. 합격한 지도는 0."""
    net = Net().to(dev)
    net.load_state_dict(torch.load(path, map_location=dev, weights_only=True))
    net.eval()

    @torch.no_grad()
    def f(z):
        mean = z.mean((1, 2))
        e = z - mean[:, None, None]
        x = torch.from_numpy(features(e.cpu().numpy(), mean.cpu().numpy())).to(dev)
        return torch.where(st.score(z)[1] <= planner.STOP, 0.0, net(e, x).clamp(min=1))
    return f


def judge(path):
    """planner.plan 에 넘기는 함수: 쓸고 난 Bed → 앞으로 더 쓸 횟수."""
    f = left(path)
    return lambda bed: float(f(torch.from_numpy(bed.z[None]).float())[0])


def logger(out):
    """화면과 out/run.log 에 시각을 붙여 남기는 함수."""
    os.makedirs(out, exist_ok=True)
    log = open(os.path.join(out, "run.log"), "a")

    def say(text):
        line = f"{datetime.now().astimezone().isoformat(timespec='seconds')} {text}"
        print(line, flush=True)
        print(line, file=log, flush=True)
    return say


def load(folders):
    """기록을 (지도, 값 8개, 남은 횟수, 기록 번호) 로."""
    Z, X, Y, K = [], [], [], []
    for k, f in enumerate(sorted(x for d in folders for x in glob.glob(os.path.join(d, "*.npz")))):
        d = np.load(f)
        z, lost = d["z"].astype(np.float32), d["amount"][:, 1]
        Z.append(z)
        X.append(features(z, d["mean"]))
        Y.append(np.arange(len(z))[::-1] + FAIL * (lost[-1] - lost) + FAIL * (not d["flat"]))
        K.append(np.full(len(z), k))
    return np.concatenate(Z), np.concatenate(X), np.concatenate(Y).astype(np.float32), np.concatenate(K)


def fit(a, say):
    Z, X, Y, K = load(a.data)
    held = K % 10 == 0                                                 # 기록 열 개 중 하나는 배우지 않고 채점에만 쓴다
    dev = "cuda" if torch.cuda.is_available() else "cpu"
    torch.manual_seed(0)
    net, rng = Net().to(dev), np.random.default_rng(0)
    opt = torch.optim.AdamW(net.parameters(), 1e-3, weight_decay=1e-2)
    plan = torch.optim.lr_scheduler.CosineAnnealingLR(opt, a.epochs)
    put = lambda *x: [torch.from_numpy(np.ascontiguousarray(q)).to(dev) for q in x]
    base = np.polyval(np.polyfit(np.log(X[~held, 7]), Y[~held], 3), np.log(X[held, 7]))      # 지금 방식의 점수 하나로 맞힌 것
    say(f"기록 {K.max() + 1}개, 지도 {len(Y)}장 (채점용 {held.sum()}), {dev}. 지금 점수만으로 맞힌 남은 횟수의 오차 평균 {np.abs(base - Y[held]).mean():.2f}번")
    best = np.inf
    for e in range(a.epochs):
        net.train()
        for i in np.array_split(rng.permutation(np.flatnonzero(~held)), max(1, (~held).sum() // 128)):
            z, x = Z[i], X[i].copy()
            if rng.random() < 0.5:                                     # 길이 방향으로 뒤집기
                z, x[:, :2] = z[:, ::-1], x[:, 1::-1].copy()
            if rng.random() < 0.5:                                     # 폭 방향으로 뒤집기
                z, x[:, 2:4] = z[:, :, ::-1], x[:, 3:1:-1].copy()
            z, x, y = put(z, x, Y[i])
            loss = nn.functional.smooth_l1_loss(net(z, x), y)
            opt.zero_grad()
            loss.backward()
            opt.step()
        plan.step()
        net.eval()
        with torch.no_grad():
            q = np.concatenate([net(*put(Z[i], X[i])).cpu().numpy() for i in np.array_split(np.flatnonzero(held), held.sum() // 256 + 1)])
        miss = np.abs(q - Y[held]).mean()
        if miss < best:
            best = miss
            torch.save(net.state_dict(), os.path.join(a.out, "net.pt"))
        if e % 5 == 4 or e == a.epochs - 1:
            say(f"{e + 1}/{a.epochs}회 학습 오차 {loss.item():.3f}, 배우지 않은 기록에서 남은 횟수의 오차 평균 {miss:.2f}번 (가장 좋은 것 {best:.2f})")


def main():
    ap = argparse.ArgumentParser(formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    ap.add_argument("what", choices=["play", "fit"])
    ap.add_argument("--out", required=True)
    ap.add_argument("--n", type=int, default=600)
    ap.add_argument("--first", type=int, default=100000, help="첫 지형 번호. 시험에 쓰는 0~1099 와 겹치지 않게 한다")
    ap.add_argument("--jobs", type=int, default=os.cpu_count())
    ap.add_argument("--net", help="쓸기를 고를 신경망. 비우면 지금 방식")
    ap.add_argument("--data", nargs="+", default=[])
    ap.add_argument("--epochs", type=int, default=40)
    a = ap.parse_args()
    say = logger(a.out)
    say(f"시작 {vars(a)} {sim.Params()} 범위 {RANGE} 높이 {HEIGHT} 거칠기 {ROUGH} 최대 {LONGEST}번")
    if a.what == "fit":
        fit(a, say)
    else:
        t, res = time.time(), []
        with ProcessPoolExecutor(a.jobs) as ex:
            for f in as_completed([ex.submit(play, (s, a.out, a.net)) for s in range(a.first, a.first + a.n) if not os.path.exists(os.path.join(a.out, f"{s}.npz"))]):
                res.append(f.result())
                if len(res) % 50 == 0:
                    n, ok, lost = np.array(res, float).T
                    say(f"{len(res)}개 {time.time() - t:.0f}초, 평평함 {ok.mean():.0%}, 쓸기 중앙 {np.median(n):g} 평균 {n.mean():.1f}, 0.1 mL 넘게 흘림 {(lost > 0.1).mean():.0%}")
    say("끝")


if __name__ == "__main__":
    main()
