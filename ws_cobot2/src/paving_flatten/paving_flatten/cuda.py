"""route_fast.c 의 담금질을 NVIDIA GPU 에서 돌린다. 로봇 명령은 만들지 않는다. docs/parts/flatten/fast-anneal.md

그래픽 드라이버(libcuda.so.1)와 NVRTC 만 직접 부른다. PyTorch 를 불러오지 않으므로 ROS 의 파이썬에서도 돈다.
NVRTC(libnvrtc.so)는 PyTorch 나 CUDA 를 깔면 같이 들어온다. find 가 못 찾으면 환경 변수 PAVING_NVRTC 에 그 경로를 준다.
쓸 수 없으면 route_fast.Unusable 을 내고, route_fast.search 가 CPU 로 넘어간다.

쓸 수 있는지 보고 미리 컴파일하기: python3 -m paving_flatten.cuda      (GPU 가 없는 컴퓨터에서는 컴파일만 해 본다)
"""
import ctypes as ct
import glob
import hashlib
import os
import site
import sys
import time

import numpy as np

from . import region, route, sand_sim as sim
from .route_fast import FEW, SOURCE, Unusable, cache, chains, macros, problem, source

LANES = 128                                                            # 블록 하나의 스레드 수. 지도의 폭 (칸) 과 날이 걸치는 칸보다 적으면 그만큼 늘린다
PER_SM = 2                                                             # 연산 묶음 (SM) 하나에서 한꺼번에 도는 담금질 수. 하나가 공유 메모리를 42 KB 쯤 쓰고 RTX 40 은 100 KB 까지다
ONCE = 0.25                                                            # 한 번 부를 때 도는 시간 (s). 화면을 그리는 GPU 는 오래 붙잡으면 드라이버가 끊는다
MAJOR, MINOR, SMS = 75, 76, 16                                         # cuda.h 의 CU_DEVICE_ATTRIBUTE_*


# ---- 컴파일
def find():
    """libnvrtc.so 의 경로. 여러 개면 뒤 버전부터."""
    if path := os.environ.get("PAVING_NVRTC"):
        return path
    home = os.path.expanduser("~")
    roots = [*sys.path, site.getusersitepackages(), *glob.glob(f"{home}/.local/lib/python3*/site-packages"), *glob.glob("/usr/local/lib/python3*/dist-packages"),
             *glob.glob(f"{home}/*/lib/python3*/site-packages"), *glob.glob(f"{home}/*/envs/*/lib/python3*/site-packages"), *glob.glob(f"{home}/.*/lib/python3*/site-packages")]
    found = [p for r in dict.fromkeys(roots) if r for q in ("nvidia/*/lib/libnvrtc.so*", "torch/lib/libnvrtc*.so*") for p in glob.glob(os.path.join(r, q))]
    found += [p for q in ("/usr/local/cuda*/lib64/libnvrtc.so*", "/usr/lib/x86_64-linux-gnu/libnvrtc.so*", "/opt/cuda*/lib64/libnvrtc.so*") for p in glob.glob(q)]
    found = [p for p in found if "builtins" not in p and ".alt." not in p]
    if not found:
        raise Unusable("NVRTC(libnvrtc.so)를 찾지 못함. PyTorch 가 깔린 곳의 경로를 환경 변수 PAVING_NVRTC 에 주어야 함")
    return found[0]


def cubin(sizes, lanes, arch):
    """route_fast.c 를 그 GPU (arch, 예: 89) 의 기계어로. 소스와 크기가 같으면 저장해 둔 것을 쓴다."""
    options = [f"--gpu-architecture=sm_{arch}", "--std=c++17", f"-DNT={lanes}", *(f"-D{k}={v}" for k, v in sizes)]
    path = cache(f"route_{hashlib.sha256(source() + ' '.join(options).encode()).hexdigest()[:16]}.cubin")
    if os.path.isfile(path):
        with open(path, "rb") as f:
            return f.read()
    where = find()
    try:
        for b in glob.glob(os.path.join(os.path.dirname(where), "libnvrtc-builtins*.so*")):
            if ".alt." not in b:
                ct.CDLL(b)                                             # NVRTC 가 이름만으로 찾으므로 먼저 불러 둔다
        lib = ct.CDLL(where)
    except OSError as e:
        raise Unusable(f"NVRTC 를 불러오지 못함: {e}") from None
    prog, n = ct.c_void_p(), ct.c_size_t()
    libc = ct.CDLL(None)
    libc.uselocale.argtypes, libc.uselocale.restype = [ct.c_void_p], ct.c_void_p
    words = libc.uselocale(None)                                       # NVRTC 가 컴파일하며 이 스레드의 로캘을 C 로 바꿔 놓는다. 그대로 두면 뒤에 한글 파일을 쓰다가 죽는다
    made = lib.nvrtcCreateProgram(ct.byref(prog), source(), os.path.basename(SOURCE).encode(), 0, None, None)
    if made:
        raise Unusable(f"NVRTC 오류 {made} ({where})")
    try:
        code = lib.nvrtcCompileProgram(prog, len(options), (ct.c_char_p * len(options))(*(o.encode() for o in options)))
        if code:
            lib.nvrtcGetProgramLogSize(prog, ct.byref(n))
            log = ct.create_string_buffer(n.value + 1)
            lib.nvrtcGetProgramLog(prog, log)
            raise Unusable(f"GPU 컴파일 실패 ({where}): {log.value.decode(errors='replace').strip()[:2000]}")
        lib.nvrtcGetCUBINSize(prog, ct.byref(n))
        out = ct.create_string_buffer(n.value)
        lib.nvrtcGetCUBIN(prog, out)
    finally:
        lib.nvrtcDestroyProgram(ct.byref(prog))
        libc.uselocale(words)
    tmp = f"{path}.{os.getpid()}"
    with open(tmp, "wb") as f:
        f.write(out.raw)
    os.replace(tmp, path)
    return out.raw


# ---- 드라이버
class Gpu:
    """with 로 열고 닫는 GPU 하나. 닫으면 잡았던 메모리를 모두 돌려준다 (인식 프로그램이 다른 때에 같은 GPU 를 쓴다)."""

    def __init__(self, index=0):
        try:
            self.lib = ct.CDLL("libcuda.so.1")
        except OSError as e:
            raise Unusable(f"NVIDIA 드라이버가 없음: {e}") from None
        for name, args in (("cuMemFree_v2", [ct.c_uint64]), ("cuMemcpyDtoH_v2", [ct.c_void_p, ct.c_uint64, ct.c_size_t]), ("cuMemcpyHtoD_v2", [ct.c_uint64, ct.c_void_p, ct.c_size_t])):
            if not hasattr(self.lib, name):
                raise Unusable(f"NVIDIA 드라이버에 {name} 가 없음")
            getattr(self.lib, name).argtypes = args
        self.dev, self.ctx, self.held, name = ct.c_int(), ct.c_void_p(), [], ct.create_string_buffer(100)
        self.call("cuInit", 0)
        self.call("cuDeviceGet", ct.byref(self.dev), index)
        self.call("cuDeviceGetName", name, 100, self.dev)
        self.name, self.arch, self.sms = name.value.decode(), f"{self.ask(MAJOR)}{self.ask(MINOR)}", self.ask(SMS)

    def call(self, name, *args):
        try:
            code = getattr(self.lib, name)(*args)
        except AttributeError:
            raise Unusable(f"NVIDIA 드라이버에 {name} 가 없음") from None
        if code:
            text = ct.c_char_p()
            self.lib.cuGetErrorString(code, ct.byref(text))
            raise Unusable(f"GPU 오류 {name}: {code} {(text.value or b'').decode()}")

    def ask(self, what):
        x = ct.c_int()
        self.call("cuDeviceGetAttribute", ct.byref(x), what, self.dev)
        return x.value

    def __enter__(self):
        self.call("cuDevicePrimaryCtxRetain", ct.byref(self.ctx), self.dev)
        self.call("cuCtxSetCurrent", self.ctx)
        return self

    def __exit__(self, *_):
        for p in self.held:
            self.lib.cuMemFree_v2(p)
        self.held = []
        self.lib.cuCtxSetCurrent(None)
        self.lib.cuDevicePrimaryCtxRelease_v2(self.dev)

    def free(self):
        """남은 메모리 (바이트)."""
        a, b = ct.c_size_t(), ct.c_size_t()
        self.call("cuMemGetInfo_v2", ct.byref(a), ct.byref(b))
        return a.value

    def room(self, size):
        p = ct.c_uint64()
        self.call("cuMemAlloc_v2", ct.byref(p), ct.c_size_t(size))
        self.held.append(p)
        return p.value

    def put(self, data):
        """배열이나 ctypes 값을 GPU 로 옮긴 자리."""
        at, size = (data.ctypes.data, data.nbytes) if isinstance(data, np.ndarray) else (ct.addressof(data), ct.sizeof(data))
        p = self.room(size)
        self.call("cuMemcpyHtoD_v2", p, at, size)
        return p

    def get(self, p, out):
        self.call("cuMemcpyDtoH_v2", ct.addressof(out), p, ct.sizeof(out))

    def kernel(self, code, name):
        module, f = ct.c_void_p(), ct.c_void_p()
        self.call("cuModuleLoadData", ct.byref(module), code)
        self.call("cuModuleGetFunction", ct.byref(f), module, name.encode())
        return f

    def run(self, f, blocks, lanes, *args):
        """커널을 돌리고 끝날 때까지 기다린다. args 는 ctypes 값."""
        table = (ct.c_void_p * len(args))(*(ct.addressof(a) for a in args))
        self.call("cuLaunchKernel", f, blocks, 1, 1, lanes, 1, 1, 0, None, table, None)
        self.call("cuCtxSynchronize")


# ---- 담금질
def lanes(sizes):
    """블록의 스레드 수. 지도의 폭과 날이 걸치는 칸을 스레드 하나가 하나씩 맡는다."""
    n = dict(sizes)
    return max(LANES, -(-max(n["NV"] + 2 * n["R"], n["BLADE"]) // 32) * 32)


def anneal(planner_, rule, starts, rng, seconds, steps=0, count=0, **how):
    """담금질 여러 개를 GPU 에서 한꺼번에 돌린다. 반환 (담금질들, GPU 이름, 커널을 한 번 부른 가장 긴 시간 s). count: 담금질 수 (0 이면 GPU 에 맞춘다), how: problem 에 넘기는 값.

    seconds 에는 컴파일하는 시간도 들어간다. 처음 한 번은 20초쯤 걸리므로 main 으로 미리 해 둔다.
    """
    gpu, t0, longest = Gpu(), time.monotonic(), 0.0
    p = planner_
    s = problem(p, rule, stride=p.bed.map.shape[1], **how)
    n = dict(s.sizes)
    code, each = cubin(s.sizes, nt := lanes(s.sizes), gpu.arch), 2 * n["MAXN"] * (n["CASES"] + 1) * p.bed.map.size
    with gpu:
        f = gpu.kernel(code, "anneal")
        count = min(count or PER_SM * gpu.sms, int(gpu.free() * 0.8 // (4 * each)))
        if count < 1:
            raise Unusable(f"GPU 메모리가 모자람: {gpu.free() / 1e6:.0f} MB 남음")
        group = chains(s, starts, rng.integers(2 ** 63, size=count))
        there = type(s.set).from_buffer_copy(s.set)                    # 포인터만 GPU 쪽 주소로 바꾼 설정
        for k, a in s.arrays.items():
            setattr(there, k, gpu.put(a))
        at, maps, done, turn, tried, took, seconds = gpu.put(group), gpu.room(4 * each * count), 0.0, 1, 0, 0.0, max(seconds, 1e-3)
        while done < 1:
            t = time.monotonic()
            turn = min(turn, steps - tried) if steps else turn
            last = min((tried + turn) / steps if steps else done + turn * took / seconds, 1.0)
            gpu.run(f, count, nt, there, ct.c_uint64(at), ct.c_uint64(maps), ct.c_size_t(each), ct.c_int(turn), ct.c_float(done), ct.c_float(last), ct.c_int(tried), ct.c_int(steps))
            tried, longest = tried + turn, max(longest, time.monotonic() - t)
            took = (time.monotonic() - t) / turn                       # 한 번 바꿔 보는 시간. 첫 번에는 처음 지형 계산이 들어 있어 길다
            turn = max(1, min(int(ONCE / took), 4 * turn))
            done = tried / steps if steps else (time.monotonic() - t0) / seconds
        gpu.get(at, group)
    return group, gpu.name, longest


def main():
    """이 컴퓨터에서 쓸 수 있는지 차례로 보고, 작업대 인도 (152 x 40 칸) 에서 쓸 것을 미리 컴파일한다."""
    arch = "89"
    try:
        print("NVRTC:", find())
        try:
            gpu = Gpu()
            arch = gpu.arch
            with gpu:
                print(f"GPU: {gpu.name}, sm_{arch}, SM {gpu.sms}개, 남은 메모리 {gpu.free() / 1e6:.0f} MB")
        except Unusable as e:
            print(f"GPU 를 쓸 수 없음: {e}. sm_{arch} 로 컴파일만 해 봄")
        bed = sim.Bed(np.zeros(sim.SHAPE), [30.0] * 4, region.Robot().params())
        for cases in (len(FEW), len(route.CASES)):
            t, sizes = time.monotonic(), tuple(macros(bed.z.shape, bed.inside[0].start, cases, bed.p.blade).items())
            code = cubin(sizes, lanes(sizes), arch)
            print(f"자갈 조건 {cases}개짜리 컴파일: 됨 ({len(code)} 바이트, {time.monotonic() - t:.1f} s, 스레드 {lanes(sizes)}개)")
    except Unusable as e:
        print("안 됨:", e)
        sys.exit(1)


if __name__ == "__main__":
    main()
