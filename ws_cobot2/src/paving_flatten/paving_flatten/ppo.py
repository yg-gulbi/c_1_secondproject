"""다음 쓸기 하나를 고르는 정책을 시뮬레이션에서 학습한다 (모방학습 → PPO). 설계와 시험은 docs/parts/flatten/learning.md. 로봇 명령은 만들지 않는다.

python3 -m paving_flatten.ppo imitate --out 폴더 --data 폴더 [폴더 ...]            지금 방식의 기록(learn play)을 따라 하게 해 imitate.pt 를 만든다
python3 -m paving_flatten.ppo train --out 폴더 --start imitate.pt --left net.pt   PPO 로 학습해 ppo.pt 를 만든다. 이어서 하려면 --start 에 앞의 ppo.pt 를 준다
성적은 evaluate 의 --policy 로 잰다. 시험 지형(0~1099)은 학습에 쓰지 않는다.
"""
import argparse
import glob
import os
import time
from concurrent.futures import ProcessPoolExecutor

import numpy as np
import torch
from torch import nn
from torch.distributions import Categorical, Normal

from . import learn, planner, sand_sim as sim, sand_torch as st
from .evaluate import NOISE, WALLS

LAST = 15                                                              # 쓸기 횟수의 한도
LOWEST, PUSH, SPILL = 17.0, 15.0, 0.1                                  # 날끝의 가장 낮은 높이 (mm), 한 번에 미는 양 (mL): stroke_node 와 같은 값. 밖으로 흘리는 양 (mL)
GRID, PITCH, SHORT = (38, 10), 8.0, 25.0                               # 시작과 끝을 고르는 칸의 수와 크기, 가장 짧은 쓸기 (mm)
SCALE, TILT = (15.0, 1.5, 1.5, 1.0), 3.0                               # 정책이 내는 1 의 크기: 날 각도 (도), 시작 높이, 끝 높이 (mm), 기울기 (도). 기울기의 한도 (도)
FAIL, LOSS = 10.0, 10.0                                                # 벌점: 합격하지 못함, 흘린 1 mL
LR, EPOCHS, BATCH, LAMBDA, CLIP, ENTROPY = 2e-4, 3, 2048, 0.95, 0.2, (2e-3, 2e-4)      # 1차 PPO 와 같은 값


def middle(cell):
    """칸 번호 → 칸 가운데의 위치 (mm)."""
    return (torch.stack([cell // GRID[1], cell % GRID[1]], -1) + 0.5) * PITCH


def turned(yaw, tilt):
    """같은 날 자세를 yaw -90~90 으로 나타낸다. 날을 반 바퀴 돌리면 좌우 기울기의 부호가 바뀐다."""
    k = torch.round(yaw / 180)
    return yaw - 180 * k, tilt * (1 - 2 * (k % 2))


def heading(a, b):
    return torch.rad2deg(torch.atan2(b[:, 1] - a[:, 1], b[:, 0] - a[:, 0]))


def decode(code, height):
    """정책의 출력 (시작 칸, 끝 칸, 숫자 4개) → 쓸기 [B, 8]. height: 높이 0 이 뜻하는 날 높이 (자갈 평균 + 날이 파고드는 깊이)."""
    s, e, r = code
    a, b, r = middle(s).to(r), middle(e).to(r), r * r.new_tensor(SCALE)
    yaw, tilt = turned(-heading(a, b) - r[:, 0], r[:, 3].clamp(-TILT, TILT))
    return torch.cat([a, b, torch.stack([yaw, height + r[:, 1], height + r[:, 2], tilt], 1)], 1)


def encode(acts, height):
    """decode 의 반대. 위치는 칸 가운데로 맞춰진다."""
    s, e = ((p[:, 0] / PITCH).long().clamp(0, GRID[0] - 1) * GRID[1] + (p[:, 1] / PITCH).long().clamp(0, GRID[1] - 1) for p in (acts[:, :2], acts[:, 2:4]))
    skew, tilt = turned(-heading(middle(s).to(acts), middle(e).to(acts)) - acts[:, 4], acts[:, 7])
    return s, e, torch.stack([skew, acts[:, 5] - height, acts[:, 6] - height, tilt], 1) / acts.new_tensor(SCALE)


def flip(z, code, axis):
    """지형과 정책의 출력을 길이(0) 또는 폭(1) 방향으로 뒤집는다."""
    def turn(c):
        u, v = c // GRID[1], c % GRID[1]
        return (GRID[0] - 1 - u) * GRID[1] + v if axis == 0 else u * GRID[1] + GRID[1] - 1 - v
    s, e, r = code
    return z.flip(axis + 1), (turn(s), turn(e), r * r.new_tensor([-1, 1, 1, -1]))


def safe(beds, acts):
    """한도를 넘는 쓸기는 날을 올려 한도 안으로 만든다. 0.5 mm 단위로 가장 적게 올린다. beds: 찍은 지도와 지금까지 맞춘 자갈 값."""
    acts = st.limit(acts, beds.p)
    low = acts[:, 5:7].amin(1) - st.D.blade / 2 * torch.tan(torch.deg2rad(acts[:, 7].abs()))
    acts[:, 5:7] += (LOWEST - low).clamp(min=0)[:, None]
    calm = beds[:]
    calm.map = st.relax(beds.map, beds.p, floor=beds.floor, old=beds.map)
    calm = calm.amount()[1]                                            # 쓸지 않아도 무너져 떨어질 양

    def over(i, up):
        """i 번 쓸기의 날을 up 단위만큼 올려도 한도를 넘는지."""
        a = acts[i]
        a[:, 5:7] += 0.5 * up[:, None]
        bad = st.sweep(beds.z[i], a, beds.p[i])[1] > PUSH
        k = (~bad).nonzero()[:, 0]
        if len(k):
            bad[k] = beds[i[k]].push(a[k]).amount()[1] > calm[i[k]] + SPILL
        return bad

    i = torch.arange(len(acts), device=acts.device)
    i = i[over(i, 0 * i)]
    lo, hi = 0 * i, 0 * i + 60                                         # 30 mm 올리면 어떤 지형에서도 날이 자갈에 닿지 않는다
    for _ in range(6 if len(i) else 0):                                # 한도를 넘는 lo 와 넘지 않는 hi 사이를 반씩 좁힌다
        mid = (lo + hi) // 2
        bad = over(i, mid)
        lo, hi = torch.where(bad, mid, lo), torch.where(bad, hi, mid)
    acts[i, 5:7] += 0.5 * hi[:, None]
    return acts


class Policy(nn.Module):
    """지도(평균을 뺀 값)와 쓴 횟수를 보고 시작 칸 → 끝 칸 → 날 각도, 두 높이, 기울기를 차례로 고른다. 앞으로 받을 점수의 예상도 낸다."""

    def __init__(self, c=64, g=256):
        super().__init__()
        conv = lambda i, o, k=3, s=1, d=1: nn.Conv2d(i, o, k, s, d * (k // 2), d)
        self.register_buffer("at", torch.stack(torch.meshgrid(*(torch.linspace(-1, 1, k) for k in sim.SHAPE), indexing="ij")), persistent=False)
        self.register_buffer("spot", middle(torch.arange(GRID[0] * GRID[1])) / 100, persistent=False)
        self.map = nn.Sequential(conv(4, 32, 5, 2), nn.ReLU(), conv(32, c, 3, 2))                       # 2 mm 칸 → 8 mm 칸
        self.more = nn.ModuleList(nn.Sequential(nn.ReLU(), conv(c, c, d=d), nn.ReLU(), conv(c, c)) for d in (1, 2, 4))
        self.all = nn.Sequential(nn.ReLU(), conv(c, 32, 3, 2), nn.ReLU(), nn.Flatten(), nn.Linear(32 * 19 * 5, g), nn.ReLU())
        self.back = nn.Linear(g, c)
        self.start = nn.Linear(c, 1)
        self.here, self.there, self.gap = nn.Linear(c, c), nn.Linear(c, c), nn.Linear(2, c)
        self.end = nn.Sequential(nn.ReLU(), nn.Linear(c, c), nn.ReLU(), nn.Linear(c, 1))
        self.rest = nn.Sequential(nn.Linear(2 * c + 2 + g, 128), nn.ReLU(), nn.Linear(128, 4))
        self.value = nn.Sequential(nn.Linear(g, 128), nn.ReLU(), nn.Linear(128, 1))
        self.spread = nn.Parameter(torch.full((4,), -0.5))             # 숫자 4개를 고를 때 흩어지는 정도 (log)

    def forward(self, z, n, code=None, greedy=False):
        """반환 (선택, 그 선택의 log 확률, 엔트로피, 점수 예상). code 를 주면 새로 고르지 않는다. greedy: 가장 그럴듯한 것만 고른다."""
        def choose(p, given):
            return given if code else p.probs.argmax(1) if greedy else p.sample()

        b = torch.arange(len(z), device=z.device)
        f = self.map(torch.cat([z[:, None] / 3, (n / LAST)[:, None, None, None].expand(-1, 1, *z.shape[1:]), self.at.expand(len(z), -1, -1, -1)], 1))
        for m in self.more:
            f = f + m(f)
        g = self.all(f)
        f = torch.relu(f + self.back(g)[:, :, None, None]).flatten(2).transpose(1, 2)                   # [B, 칸, c]
        p = Categorical(logits=self.start(f)[:, :, 0], validate_args=False)
        s = choose(p, code and code[0])
        far = self.spot - self.spot[s][:, None]                        # 시작 칸에서 본 위치 (100 mm)
        q = self.end(self.here(f[b, s])[:, None] + self.there(f) + self.gap(far))[:, :, 0]
        q = Categorical(logits=q.masked_fill(far.norm(dim=2) < SHORT / 100, -1e9), validate_args=False)
        e = choose(q, code and code[1])
        w = Normal(self.rest(torch.cat([f[b, s], f[b, e], far[b, e], g], 1)), self.spread.clamp(-3, 1).exp(), validate_args=False)
        r = code[2] if code else w.mean if greedy else w.sample()
        return (s, e, r), p.log_prob(s) + q.log_prob(e) + w.log_prob(r).sum(1), p.entropy() + q.entropy() + w.entropy().sum(1), self.value(g)[:, 0]


def ground(seed):
    """연습 지형 하나 (평균 0)."""
    rng = np.random.default_rng(seed)
    return planner.rough(sim.terrain(rng, 0.0), rng.uniform(*learn.ROUGH)).astype(np.float32)


class Env:
    """지형 B 개를 한꺼번에 쓴다. 정책에는 찍은 지도와 쓴 횟수만 보인다 (view). left: 지도 → 앞으로 더 쓸 횟수, 합격한 지도는 0 (learn.left)."""

    def __init__(self, pool, B, left, dev, seed=0):
        self.pool, self.left, self.rng = pool, left, np.random.default_rng(seed)
        self.beds = st.Beds(torch.zeros(B, *sim.SHAPE, device=dev), WALLS, sim.Params())
        self.z = self.beds.z.clone()
        self.n, self.togo, self.lost, self.dig = torch.zeros(4, B, device=dev)
        self.new(torch.arange(B, device=dev))

    def new(self, i):
        """i 번을 새 지형과 새 자갈 값으로 바꾼다."""
        if not len(i):
            return
        rng, k = self.rng, len(i)
        z = self.pool[rng.integers(0, len(self.pool), k)]
        for axis in (1, 2):
            f = rng.random(k) < 0.5
            z[f] = np.flip(z[f], axis)
        z = torch.from_numpy(z + rng.uniform(*learn.HEIGHT, (k, 1, 1)).astype(np.float32)).to(self.z)
        new = st.Beds(z, WALLS, [sim.Params(**{q: rng.uniform(*v) for q, v in learn.RANGE.items()}) for _ in range(k)])
        self.beds.map[i] = new.map
        for q in new.p.keys:
            getattr(self.beds.p, q)[i] = getattr(new.p, q)
        self.n[i], self.lost[i], self.dig[i] = 0, 0, sim.Params().dig
        self.look(i)

    def look(self, i):
        self.z[i] = self.beds.z[i] + NOISE * torch.randn_like(self.z[i])
        self.togo[i] = self.left(self.z[i])

    def view(self):
        return self.z - self.z.mean((1, 2), keepdim=True), self.n.clone()

    def step(self, code):
        """지형마다 쓸기 하나. 반환 (점수, 끝났는지, 합격했는지)."""
        guess = st.Beds(self.z, WALLS, sim.Params())
        guess.p.dig = self.dig
        self.acts = safe(guess, decode(code, self.z.mean((1, 2)) + self.dig))
        togo, lost = self.togo.clone(), self.lost
        self.beds = self.beds.push(self.acts)
        self.lost, self.dig = self.beds.amount()[1], self.beds.p.dig.clone()                            # planner.run 이 맞춘 값은 실제와 0.17 mm 안으로 같아서 실제 값을 쓴다
        self.n += 1
        self.look(torch.arange(len(self.n), device=self.n.device))
        flat = self.togo == 0
        done = flat | (self.n >= LAST)
        return togo - self.togo - 1 - LOSS * (self.lost - lost) - FAIL * (done & ~flat), done, flat


@torch.no_grad()
def trial(net, pool, left, dev):
    """늘 같은 지형들을 가장 그럴듯한 쓸기로만 쓴 성적: 점수 합의 평균, 합격 비율, 합격한 지형의 쓸기 횟수 평균, 0.1 mL 넘게 흘린 비율."""
    env, going, got = Env(pool, len(pool), left, dev, seed=1), torch.ones(len(pool), dtype=torch.bool, device=dev), torch.zeros(len(pool), 4, device=dev)
    for _ in range(LAST):
        r, done, flat = env.step(net(*env.view(), greedy=True)[0])
        got[:, 0] += r * going
        now, spilled = going & done, env.lost > SPILL
        got[now, 1:] = torch.stack([flat & ~spilled, env.n, spilled], 1).float()[now]
        going = going & ~done
    return got[:, 0].mean().item(), got[:, 1].mean().item(), got[got[:, 1] == 1, 2].mean().item(), got[:, 3].mean().item()


def records(folders):
    """합격한 기록에서 (지도, 쓴 횟수, 쓸기, 높이 기준, 기록 번호)."""
    rows = []
    for k, f in enumerate(sorted(x for d in folders for x in glob.glob(os.path.join(d, "*.npz")))):
        d = np.load(f)
        T, lost = len(d["acts"]), d["amount"][:, 1]
        if d["flat"] and lost[-1] - lost[0] <= SPILL:
            dig = np.r_[sim.Params().dig, np.full(T, d["real"][0])][:T]                                 # 첫 쓸기는 시작값으로, 그 뒤는 맞춘 값으로 높이를 정했다
            rows.append((d["z"][:T], np.minimum(np.arange(T), LAST - 1), d["acts"], d["mean"][:T] + dig, np.full(T, k)))
    return [torch.from_numpy(np.concatenate(c).astype(np.float32)) for c in zip(*rows)]


def imitate(a, say, dev):
    z, n, acts, height, k = records(a.data)
    code = encode(acts, height)
    ok = (middle(code[0]) - middle(code[1])).norm(dim=1) >= SHORT
    use, held = (ok & (k % 10 != 0)).nonzero()[:, 0], (ok & (k % 10 == 0)).nonzero()[:, 0]             # 기록 열 개 중 하나는 배우지 않고 채점에만 쓴다
    say(f"합격한 기록 {len(k.unique())}개, 쓸기 {len(use)}번 (채점용 {len(held)}, 너무 짧아 뺀 것 {(~ok).sum()}), {dev}")
    net = Policy().to(dev)
    opt = torch.optim.AdamW(net.parameters(), 1e-3, weight_decay=1e-2)
    plan = torch.optim.lr_scheduler.CosineAnnealingLR(opt, a.epochs)

    def logp(i, *axes):
        x, c = z[i].to(dev), [q[i].to(dev) for q in code]
        for axis in axes:
            x, c = flip(x, c, axis)
        return net(x, n[i].to(dev), c)[1]

    best = -np.inf
    for t in range(a.epochs):
        for i in use[torch.randperm(len(use))].split(128):
            loss = -logp(i, *(axis for axis in (0, 1) if torch.rand(()) < 0.5)).mean()                  # 반은 뒤집어 배운다
            opt.zero_grad()
            loss.backward()
            nn.utils.clip_grad_norm_(net.parameters(), 1.0)
            opt.step()
        plan.step()
        with torch.no_grad():
            got = torch.cat([logp(i) for i in held.split(256)]).mean().item()
        if got > best:
            best = got
            torch.save(net.state_dict(), os.path.join(a.out, "imitate.pt"))
        if t % 5 == 4 or t == a.epochs - 1:
            say(f"{t + 1}/{a.epochs}회 log 확률: 배운 쓸기 {-loss.item():.2f}, 배우지 않은 기록의 쓸기 {got:.2f} (가장 좋은 것 {best:.2f})")


def train(a, say, dev):
    t0 = time.time()
    with ProcessPoolExecutor(a.jobs) as ex:
        pool = np.stack(list(ex.map(ground, range(a.first, a.first + a.check + a.pool), chunksize=8)))
    check, pool = pool[:a.check], pool[a.check:]
    say(f"연습 지형 {len(pool)}개, 채점 지형 {len(check)}개 만듦 {time.time() - t0:.0f}초, {dev}")
    net, left = Policy().to(dev), learn.left(a.left, dev)
    if a.start:
        net.load_state_dict(torch.load(a.start, map_location=dev, weights_only=True))
    else:
        nn.init.zeros_(net.value[-1].weight)
    env, opt = Env(pool, a.beds, left, dev), torch.optim.Adam(net.parameters(), LR)
    rounds, best, t0 = max(1, a.strokes // (a.beds * a.steps)), -np.inf, time.time()

    def report(k):
        nonlocal best
        total, ok, n, spilled = trial(net, check, left, dev)
        torch.save(net.state_dict(), os.path.join(a.out, "last.pt"))
        if total > best:
            best = total
            torch.save(net.state_dict(), os.path.join(a.out, "ppo.pt"))
        say(f"채점 {k}/{rounds}: 점수 {total:.2f} (가장 좋은 것 {best:.2f}), 합격 {ok:.0%}, 합격한 지형의 쓸기 평균 {n:.1f}번, 흘림 {spilled:.0%}")

    report(0)
    for k in range(rounds):
        part = k / rounds
        for x in opt.param_groups:
            x["lr"] = LR * (1 - 0.8 * part)
        rows, ends = [], []
        with torch.no_grad():
            for _ in range(a.steps):
                x = env.view()
                code, logp, _, v = net(*x)
                r, done, flat = env.step(code)
                rows.append((*x, *code, logp, v, r, done))
                ends.append(torch.stack([flat & (env.lost <= SPILL), env.n, env.lost > SPILL], 1).float()[done])
                env.new(done.nonzero()[:, 0])
            v1, gain, gains = net(*env.view())[3], 0.0, []
        for *_, v, r, done in reversed(rows):
            gain = r + ~done * (v1 + LAMBDA * gain) - v
            v1 = v
            gains.insert(0, gain)
        z, n, s, e, q, logp, v, *_ = (torch.cat(c) for c in zip(*rows))
        gain = torch.cat(gains)
        want, gain = gain + v, (gain - gain.mean()) / (gain.std() + 1e-6)
        for _ in range(EPOCHS):
            far = []
            for i in torch.randperm(len(z), device=dev).split(BATCH):
                _, new, spread, v = net(z[i], n[i], (s[i], e[i], q[i]))
                ratio = (new - logp[i]).exp()
                loss = (-torch.minimum(ratio * gain[i], ratio.clamp(1 - CLIP, 1 + CLIP) * gain[i]).mean() + 0.5 * nn.functional.smooth_l1_loss(v, want[i])
                        - ENTROPY[0] * (ENTROPY[1] / ENTROPY[0]) ** part * spread.mean())
                opt.zero_grad()
                loss.backward()
                nn.utils.clip_grad_norm_(net.parameters(), 0.5)
                opt.step()
                far.append((logp[i] - new).mean().item())
            if np.mean(far) > 0.03:                                    # 정책이 한 번에 너무 많이 바뀌면 그만 고친다
                break
        ok, n, spilled = torch.cat(ends).mean(0).tolist() if sum(map(len, ends)) else [np.nan] * 3
        done = (k + 1) * a.beds * a.steps
        say(f"{k + 1}/{rounds} 쓸기 {done}번 (1초에 {done / (time.time() - t0):.0f}번) 연습 합격 {ok:.0%}, 쓸기 평균 {n:.1f}번, 흘림 {spilled:.0%}, 엔트로피 {spread.mean().item():.2f}, 바뀐 정도 {np.mean(far):.3f}")
        if (k + 1) % a.every == 0 or k + 1 == rounds:
            report(k + 1)


def picker(path, walls):
    """planner.run 에 넘기는 함수: (찍은 Bed, 지금까지 쓴 횟수) → 정책이 고른 쓸기 하나 [8]."""
    net = Policy()
    net.load_state_dict(torch.load(path, map_location="cpu", weights_only=True))

    @torch.no_grad()
    def pick(bed, n):
        z = torch.from_numpy(bed.z[None]).float()
        mean = z.mean((1, 2))
        code = net(z - mean[:, None, None], torch.tensor([float(n)]), greedy=True)[0]
        return safe(st.Beds(z, walls, bed.p), decode(code, mean + bed.p.dig))[0].double().numpy()
    return pick


def main():
    ap = argparse.ArgumentParser(formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    ap.add_argument("what", choices=["imitate", "train"])
    ap.add_argument("--out", required=True)
    ap.add_argument("--data", nargs="+", default=[], help="imitate: learn play 가 만든 기록 폴더")
    ap.add_argument("--epochs", type=int, default=40, help="imitate: 기록을 되풀이해 배우는 횟수")
    ap.add_argument("--start", help="train: 이어서 학습할 정책 (imitate.pt 또는 앞의 ppo.pt)")
    ap.add_argument("--left", help="train: learn fit 이 만든 '남은 횟수' 신경망 (net.pt)")
    ap.add_argument("--strokes", type=int, default=2_000_000, help="train: 모두 몇 번 쓸어 볼지")
    ap.add_argument("--beds", type=int, default=1024, help="train: 한꺼번에 쓰는 지형 수")
    ap.add_argument("--steps", type=int, default=16, help="train: 정책을 고치기 전에 지형마다 쓰는 횟수")
    ap.add_argument("--pool", type=int, default=10000, help="train: 연습 지형 수. 뒤집기, 평균 높이, 자갈 값은 쓸 때마다 새로 고른다")
    ap.add_argument("--check", type=int, default=256, help="train: 채점에만 쓰는 지형 수")
    ap.add_argument("--first", type=int, default=1_000_000, help="train: 첫 지형 번호. 시험에 쓰는 0~1099 와 겹치지 않게 한다")
    ap.add_argument("--every", type=int, default=5, help="train: 정책을 몇 번 고칠 때마다 채점할지")
    ap.add_argument("--jobs", type=int, default=os.cpu_count(), help="train: 지형을 만드는 프로세스 수")
    a = ap.parse_args()
    if a.what == "train" and not a.left or a.what == "imitate" and not a.data:
        ap.error("train 은 --left, imitate 는 --data 가 있어야 합니다")
    say, dev = learn.logger(a.out), "cuda" if torch.cuda.is_available() else "cpu"
    say(f"시작 {vars(a)} {sim.Params()} 범위 {learn.RANGE} 높이 {learn.HEIGHT} 거칠기 {learn.ROUGH} 벽 {WALLS.tolist()} 한도 {LOWEST, PUSH, SPILL} 벌점 {FAIL, LOSS}")
    torch.manual_seed(0)
    dict(imitate=imitate, train=train)[a.what](a, say, dev)
    say("끝")


if __name__ == "__main__":
    main()
