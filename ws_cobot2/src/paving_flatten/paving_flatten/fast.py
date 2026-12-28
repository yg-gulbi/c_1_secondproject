"""route 담금질의 빠른 계산(sand_sim.sweep 과 점수). GPU(torch CUDA)가 있으면 GPU, 없으면 C(sweep.c), C 를 만들 수 없으면 numpy 로 한다.

지형은 [M, 조건, u, v], 조건마다 자갈 성질(파임, 옮긴 자갈의 비탈, 닿는 면)이 다르다. 결과는 sand_sim.sweep, repair.Score 와 같다 (test/test_fast.py).
sweep.c 는 처음 쓸 때 gcc 로 컴파일해 ~/.cache/paving_flatten 에 둔다 (소스 내용과 컴퓨터마다 따로).
"""
import ctypes as ct
import hashlib
import os
import subprocess
import tempfile
from dataclasses import replace

import numpy as np

from . import repair, sand_sim as sim
from .planner import STOP

PD, PI = ct.POINTER(ct.c_double), ct.c_int


def load_c():
    """컴파일한 sweep.c. 안 되면 OSError 나 subprocess 오류."""
    src = os.path.join(os.path.dirname(os.path.abspath(__file__)), "sweep.c")
    with open(src, "rb") as f:
        key = hashlib.sha256(f.read()).hexdigest()[:16]
    d = os.path.join(os.path.expanduser(os.environ.get("XDG_CACHE_HOME") or "~/.cache"), "paving_flatten")
    so = os.path.join(d, f"sweep_{key}_{os.uname().nodename}.so")       # -march=native 라 컴퓨터마다 따로
    if not os.path.isfile(so):
        os.makedirs(d, exist_ok=True)
        fd, tmp = tempfile.mkstemp(suffix=".so", dir=d)
        os.close(fd)
        try:
            subprocess.run(["gcc", "-O3", "-march=native", "-ffp-contract=off", "-shared", "-fPIC", src, "-o", tmp, "-lm"], check=True, capture_output=True, timeout=60)
            os.replace(tmp, so)
        finally:
            if os.path.exists(tmp):
                os.remove(tmp)
    lib = ct.CDLL(so)
    lib.push.restype = None
    lib.push.argtypes = [PI, PI, PI, PD, PD, PD, PD, PD, PD, PD, ct.c_double, ct.c_double, ct.c_double, PD]
    PU, PN, D = ct.POINTER(ct.c_ubyte), ct.POINTER(ct.c_int), ct.c_double
    lib.rate.restype = None
    lib.rate.argtypes = [PI, PI, PI, PD, PU, PU, PU, PU, PI, PI, D, D, D, D, PN, PN, PN, PN, PD, D, D, PD]
    return lib


def pick(device="auto"):
    """쓸 계산 장치: cuda, c, numpy. auto 면 있는 것 가운데 앞의 것."""
    if device not in ("auto", "cuda", "c", "numpy", "torch_cpu"):
        raise ValueError(f"device 는 auto, cuda, c, numpy: {device!r}")
    if device == "torch_cpu":                                          # 시험용
        return device
    if device in ("auto", "cuda"):
        try:
            import torch
            if torch.cuda.is_available():
                return "cuda"
        except ImportError:
            pass
        if device == "cuda":
            raise RuntimeError("GPU(torch CUDA)를 쓸 수 없음")
    if device in ("auto", "c"):
        try:
            load_c()
            return "c"
        except (OSError, subprocess.SubprocessError) as e:
            if device == "c":
                raise RuntimeError(f"sweep.c 를 컴파일하거나 불러올 수 없음: {e}") from None
    return "numpy"


def _ptr(a):
    return a.ctypes.data_as(PD)


class Engine:
    """조건별 빠른 계산. cases: [(파임 차이, 비탈, 닿는 면)], device: cuda, c, numpy (pick 으로 고른 값) 또는 시험용 torch_cpu."""

    def __init__(self, task, level, p, cases, device):
        self.task, self.p, self.cases, self.device, self.lib = task, p, cases, device, None
        self.tdev = {"cuda": "cuda", "torch_cpu": "cpu"}.get(device)          # torch 로 계산할 장치. torch_cpu 는 GPU 없는 PC 에서 시험하려고 둔다
        self.score, self.shape = repair.Score(task, level), task.region.shape
        self.dig = np.array([p.dig + d for d, _, _ in cases])
        self.tan = np.tan(np.radians([min(m, p.repose) for _, m, _ in cases]))
        self.shift = np.array([s for _, _, s in cases])
        if self.tdev:
            self._torch(level)

    def __getstate__(self):
        s = dict(self.__dict__, lib=None)
        if self.tdev:
            s = {k: v for k, v in s.items() if k not in ("gravel", "ts")}
        return s

    def __setstate__(self, s):
        self.__dict__.update(s)
        if self.tdev:
            self._torch(self.score.level)

    # ---- 지형 배열
    def start(self, z):
        """처음 지형 [1, 조건, u, v]."""
        Z = np.repeat(z[None, None], len(self.cases), 1).astype(float)
        return self.torch.tensor(Z, device=self.tdev, dtype=self.torch.float64) if self.tdev else Z

    def cat(self, zs):
        return self.torch.cat(zs) if self.tdev else np.concatenate(zs)

    # ---- 쓸기
    def step(self, Z, acts):
        """Z [M, 조건, u, v] 에 acts [M, 8] 를 조건마다 쓴다. 반환 (새 Z, 조건 평균 미는 양 [M], numpy)."""
        M, C = len(acts), len(self.cases)
        A = np.repeat(np.asarray(acts, float), C, 0)
        if self.tdev:
            T = self.torch
            g = self.gravel[T.arange(M * C, device=self.tdev) % C]
            new, peak = self.st.sweep(Z.reshape(M * C, *self.shape), T.tensor(A, device=self.tdev, dtype=T.float64), g)
            return new.reshape(Z.shape), peak.reshape(M, C).mean(1).cpu().numpy()
        z = Z.reshape(M * C, *self.shape)
        idx = np.tile(np.arange(C), M)
        if self.device == "numpy":
            out, peak = np.empty_like(z), np.empty(M * C)
            for k, (d, m, s) in enumerate(self.cases):
                on = idx == k
                out[on], peak[on] = sim.sweep(z[on], A[on], replace(self.p, dig=self.p.dig + d, moving=m, shift=s))
        else:
            out, peak = self._sweep_c(z, A, idx)
        return out.reshape(Z.shape), peak.reshape(M, C).mean(1)

    def _sweep_c(self, z, acts, idx):
        """sand_sim.sweep 과 같은 준비를 하고 _push 만 C 로 한다."""
        if self.lib is None:
            self.lib = load_c()
        p, shape = self.p, self.shape
        a = sim.limit(acts, shape, p)
        a[:, :4] += np.tile(self.shift[idx][:, None] * sim.ahead(a), 2)
        yaw = np.radians(a[:, 4])
        t = np.column_stack([np.sin(yaw), np.cos(yaw)])
        out, peak = np.empty_like(z), np.empty(len(a))
        along_v = np.abs(t[:, 1]) >= np.abs(t[:, 0])
        for pick, (r, c) in ((along_v, (0, 1)), (~along_v, (1, 0))):
            if not pick.any():
                continue
            g = np.ascontiguousarray(z[pick] if r == 0 else z[pick].transpose(0, 2, 1), dtype=float)
            b = a[pick]
            st, en, tt = (np.ascontiguousarray(x, dtype=float) for x in (b[:, [r, c]], b[:, [r + 2, c + 2]], t[pick][:, [r, c]]))
            h = np.ascontiguousarray(b[:, 5:7] - self.dig[idx[pick]][:, None])
            sl, tn, w = np.ascontiguousarray(np.tan(np.radians(b[:, 7]))), np.ascontiguousarray(self.tan[idx[pick]]), np.empty(len(b))
            B, R, W = g.shape
            self.lib.push(B, R, W, _ptr(g), _ptr(st), _ptr(en), _ptr(tt), _ptr(h), _ptr(sl), _ptr(tn), p.blade, p.slip, p.spread, _ptr(w))
            out[pick] = g if r == 0 else g.transpose(0, 2, 1)
            peak[pick] = w
        return out, peak

    # ---- 점수
    def cost(self, Z, n, miss, each):
        """경로마다 조건 평균 점수 + each × 쓸기 수 [M]. 점수는 route.Planner.rate 와 같다."""
        if self.tdev:
            r = self._rate_torch(Z.reshape(-1, *self.shape)).reshape(len(Z), -1).mean(1).cpu().numpy()
        elif self.device == "c":
            r = self._rate_c(np.ascontiguousarray(Z.reshape(-1, *self.shape), dtype=float), miss).reshape(len(Z), -1).mean(1)
        else:
            flat = Z.reshape(-1, *self.shape)
            r = (self.score(flat) + miss * np.maximum(self.task.worst(flat) - STOP, 0)).reshape(len(Z), -1).mean(1)
        return r + each * np.asarray(n)

    def _rate_c(self, z, miss):
        if self.lib is None:
            self.lib = load_c()
        from .region import N, RIM
        t, sc = self.task, self.score
        u8 = lambda m: np.ascontiguousarray(m, dtype=np.uint8)
        i32 = lambda k: np.ascontiguousarray(np.stack([w[k] for w in sc.wide]), dtype=np.int32)
        keep = [u8(t.todo), u8(t.full), u8(t.side[0]), u8(t.side[1]), *(i32(k) for k in range(4)), np.ascontiguousarray(np.stack(sc.count), dtype=float)]
        out, (B, R, W) = np.empty(len(z)), z.shape
        U8, I32 = ct.POINTER(ct.c_ubyte), ct.POINTER(ct.c_int)
        self.lib.rate(B, R, W, _ptr(z), *(k.ctypes.data_as(U8) for k in keep[:4]), N, RIM, sc.level, t.target, float(sc.n), float(sc.sides),
                      *(k.ctypes.data_as(I32) for k in keep[4:8]), _ptr(keep[8]), STOP, miss, _ptr(out))
        return out

    def at(self, on):
        """번호 배열을 Z 를 고를 수 있는 꼴로."""
        return self.torch.as_tensor(on, device=self.tdev) if self.tdev else on

    # ---- GPU
    def _torch(self, level):
        import torch
        from . import sand_torch
        from .route import MISS
        self.torch, self.st, self.miss = torch, sand_torch, MISS
        dev, f = self.tdev, torch.float64
        self.gravel = sand_torch.Gravel([replace(self.p, dig=self.p.dig + d, moving=min(m, self.p.repose), shift=s) for d, m, s in self.cases], len(self.cases), dev, f)
        t, sc = self.task, self.score
        T = lambda x: torch.as_tensor(np.asarray(x), device=dev)
        self.ts = dict(todo=T(t.todo), full=T(t.full), sides=[T(s) for s in t.side], wide=[[T(i) for i in w] for w in sc.wide], count=[T(c).to(f) for c in sc.count])

    def _boxes(self, z, a, b):
        c = self.torch.nn.functional.pad(z, (1, 0, 1, 0)).cumsum(-2).cumsum(-1)
        return c[..., a:, b:] - c[..., :-a, b:] - c[..., a:, :-b] + c[..., :-a, :-b]

    def _rate_torch(self, z):
        """repair.Score + MISS × (task.worst - STOP) 의 torch 판."""
        T, ts, sc, task = self.torch, self.ts, self.score, self.task
        from .region import N, RIM
        zero = z.new_zeros(())
        e = T.where(ts["todo"], z - sc.level, zero)
        c = T.sqrt((e ** 2).sum((-2, -1)) / sc.n)
        s = T.nn.functional.pad(e, (1, 0, 1, 0)).cumsum(-2).cumsum(-1)
        for w, k in zip(ts["wide"], ts["count"]):
            a = s.index_select(-2, w[0]) - s.index_select(-2, w[1])
            a = a.index_select(-1, w[2]) - a.index_select(-1, w[3])
            c = c + 3 * T.sqrt((T.where(ts["todo"], a / k, zero) ** 2).sum((-2, -1)) / sc.n)
        means = [T.where(ok, self._boxes(z - task.target, a, b) / (a * b), zero) for ok, a, b in ((ts["full"], N, N), (ts["sides"][0], RIM, N), (ts["sides"][1], N, RIM))]
        off = task.target - sc.level
        c = c + 3 * T.sqrt(sum((T.where(ok, m + off, zero) ** 2).sum((-2, -1)) for ok, m in zip(ts["sides"], means[1:])) / sc.sides)
        worst = T.stack([m.abs().flatten(-2).amax(-1) if m.numel() else z.new_zeros(len(z)) for m in means]).amax(0)
        return c + worst + self.miss * T.clamp(worst - STOP, min=0)
