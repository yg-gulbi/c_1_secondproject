/* 영역 보수의 쓸기 경로를 담금질로 찾는 계산. route_fast.py 가 컴파일해 부른다. docs/parts/flatten/fast-anneal.md

   같은 소스를 세 가지로 컴파일한다.
     gcc            CPU. 스레드 하나가 담금질 하나를 맡고, 안쪽 반복문은 SIMD 로 바뀐다.
     NVRTC (CUDA)   GPU. 블록 하나가 담금질 하나를 맡고, LANES 로 쓴 반복문을 블록의 NT 개 스레드가 나눠 한다.
     gcc -DTEAM     GPU 에서 도는 코드를 CPU 에서 흉내 낸다. 스레드가 BAR 를 빠뜨리거나 서로의 값을 덮어쓰는지 볼 때 쓴다.
   컴파일할 때 정하는 값: NU, NV (지도의 안쪽 칸), R (연석 폭 칸), CASES (자갈 조건 수), MAXN (쓸기 한도), BLADE (날이 걸치는 칸), GPU 쪽은 NT (블록의 스레드 수. NV + 2R 과 BLADE 이상).

   정밀 계산은 sand_sim.Bed.push, 빠른 계산은 sand_sim.sweep, 점수는 repair.Score, 날 올리기는 repair.lift, 제약은 repair.allowed 를 그대로 옮긴 것이다. 날은 0도와 90도만 다룬다.
   원본을 고치면 여기도 같이 고친다. test_route_fast.py 가 둘을 견준다.
   GPU 쪽에서 스칼라 계산은 모든 스레드가 똑같이 하고, 나눠 한 값은 BAR 뒤에 읽는다. */
#ifdef __CUDACC__
#define FN static __device__
typedef unsigned long long u64;
#else
#define _GNU_SOURCE
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#define FN static
typedef unsigned long long u64;
#endif

#ifdef DOUBLE
typedef double real;
#define M(name) name
#else
typedef float real;
#define M(name) name##f
#endif
#define K(x) ((real)(x))
#define ABS(x) M(fabs)(x)
#define MAX(a, b) M(fmax)(a, b)
#define MIN(a, b) M(fmin)(a, b)

/* ---- 나눠 하기 */
#ifdef __CUDACC__
#define SPLIT
#define TID ((int)threadIdx.x)
#define BAR() __syncthreads()
#define ADD(p, x) atomicAdd(p, x)
#define HIGH(p, x) atomicMax(p, x)
#define LOW(p, x) atomicMin(p, x)
#define BITS(x) __float_as_int(x)
#define REAL(x) __int_as_float(x)
#elif defined(TEAM)
#include <ucontext.h>
#define SPLIT
static volatile int TID;                                               /* 지금 도는 스레드의 번호. 스레드는 BAR 에서 다음 스레드로 넘어간다 */
static ucontext_t team_main, team_lane[NT];
static void BAR(void) { swapcontext(&team_lane[TID], &team_main); }
#define ADD(p, x) (*(p) += (x))
static void HIGH(int *p, int x) { if (x > *p) *p = x; }
static void LOW(int *p, int x) { if (x < *p) *p = x; }
static int BITS(float x) { int i; memcpy(&i, &x, 4); return i; }
static float REAL(int i) { float x; memcpy(&x, &i, 4); return x; }
#endif

#ifdef SPLIT
#define LANES(j, n) for (int j = TID; j < (n); j += NT)
#define LANE(i) if (TID == (i))                                        /* 한 스레드만 */
#define OWN(name, n) real name = 0                                     /* 칸마다 하나인 값: 스레드가 칸 하나씩 맡으므로 저마다 하나 */
#define MY(name, j) name
#define SUM(x)
#define SIMD
#else
#define BAR()
#define LANES(j, n) for (int j = 0; j < (n); j++)
#define LANE(i)
#define OWN(name, n) real name[n]
#define MY(name, j) name[j]
#define PRAGMA(x) _Pragma(#x)
#define SUM(x) PRAGMA(omp simd reduction(+ : x))
#define SIMD PRAGMA(GCC ivdep)
#endif

/* ---- 크기와 상수 */
#define CELL 2                                                         /* 칸 (mm) */
#define STEP K(1.25)                                                   /* 날이 한 번에 나아가는 거리 (mm) */
#ifndef SEG
#define SEG 6                                                          /* 이만큼 (mm) 나아갈 때마다 날 둘레의 더미를 무너뜨린다 */
#define TURN 40                                                        /* 그때마다 되풀이하는 수 */
#endif
#define H (NU + 2 * R)
#define W (NV + 2 * R)
#ifdef SPLIT
#define S W                                                            /* 한 줄의 칸 */
#else
#define S ((W + 7) / 8 * 8)
#endif
#define SIZE (H * S)
#define LONG ((NU > NV ? NU : NV) + 1)
#define PAD 10                                                         /* 42 mm 평균의 반쪽 칸 */
#define PW (NV + 1 + 2 * PAD)
#define BANDS 5
#define ML (K(CELL * CELL) / 1000)                                     /* 한 칸에서 높이 1 mm 의 부피 (mL) */
#define RAD K(0.017453292519943295)
#define NONE K(-1e8)                                                   /* 이보다 낮은 바닥은 바닥이 없는 것이다 */
#define BIG K(1e30)
#define EVEN K(1e-4)
#define N 12                                                           /* 판정하는 네모 24 mm 와 띠 6 mm (region.N, RIM) */
#define RIM 3
#define TURNS (LONG * CELL * 4 / 5 + 3)                                /* 가장 긴 쓸기의 걸음 수 */

typedef struct { real dig, shift, tan; } Sand;                         /* 자갈 성질: 파임 (mm), 닿는 면이 앞선 양 (mm), 옮긴 자갈의 비탈 */

typedef struct {
    const real *first, *floor;                                         /* [SIZE] 처음 지형, 자갈이 그 아래로 내려가지 못하는 높이 */
    const real *far, *top;                                             /* [4][NU][NV] repair.walls: 네 방향의 벽까지 거리와 윗면 */
    const real *todo, *near11, *near21;                                /* [NU][NV] 고를 칸 1, 둘레 22 mm 와 42 mm 네모의 칸 수의 역수 (고를 칸이 아니면 0) */
    const real *full, *side0, *side1;                                  /* [NU][NV] 판정하는 자리 1: 24 mm 네모, 길이 쪽 띠, 폭 쪽 띠 */
    const real *rule, *avoid, *blocks;                                 /* [..][8] 규칙 후보, 첫 쓸기로 하지 않을 쓸기, [..][8] 블록 (u, v, 절반, 절반, cos, sin, 0, 0) */
    int rules, avoids, n_blocks, left, tries, looks;                   /* 개수, 남은 횟수, 쓸기를 조금 바꿀 때와 새로 뽑을 때 빠른 계산으로 견주는 수 */
    real blade, half, clear, side, still;                              /* 날 길이, 두께의 절반, 간격, 한 걸음에 옆 칸으로 퍼지는 비율, 멈춰 있던 자갈의 비탈 */
    real level, target, cells, edges;                                  /* 작업 높이, 목표, 고를 칸 수, 띠 수 */
    real most, over, spill, had, cost, miss, stop;                     /* 한 번에 미는 양 (mL), repair.OVER, SPILL, 이미 넘쳐 있던 양 (mL), route.COST, MISS, STOP */
    real low, reach0, reach1, angle0, angle1, room0, room1, done0, done1;      /* 날끝의 가장 낮은 높이, 작업 범위, 지금 자리에서 닿는 길이, 끝난 구역 */
    real base[6];                                                      /* 지도 (u, v) 를 BASE 로: x = b0 + b1 u + b2 v, y = b3 + b4 u + b5 v */
    real box[4], height, step[8];                                      /* 영역의 (u 시작, 끝, v 시작, 끝), 새 쓸기의 날 높이, 쓸기를 조금 바꾸는 크기 */
    real hot, cold;                                                    /* 처음과 마지막 온도 */
    Sand sand, cases[CASES];                                           /* 지금 믿는 성질, 견주는 조건들 */
    int still_robot;                                                   /* 작업 범위를 보는지 (옮겨 다니는 로봇이 아니면 1) */
} Setup;

typedef struct { int n; real cost, raw[MAXN][8], act[MAXN][8]; } Route;                 /* 쓸기 수, 점수, 고른 값, 그때의 예상 지형에 맞춰 날을 올린 실제 쓸기 */
typedef struct { Route now, best; u64 seed; int ready, tried, taken, worse, looked, flip[MAXN + 1]; } Chain;      /* flip: 그 번째 지형이 두 벌 가운데 어느 것인지 */

typedef struct {                                                       /* 스레드가 함께 쓰는 자리. GPU 는 공유 메모리 (48 KB 이하) */
    union {
        real z[SIZE];                                                  /* 쓸고 있는 지형 */
        real sum[(NU + 1) * PW];                                       /* 점수를 낼 때의 누적합 */
        struct { real over[LONG][BANDS], side[LONG][BANDS], gap[LONG][BANDS], ahead[LONG][BANDS]; } lift;
    } u;
    real q[BLADE + 2];
    Route next;
#ifdef SPLIT
    int peak[TURNS], most[3], from[3], to[3];
    real part[NT];
#endif
} Work;

FN int inti(int x, int a, int b) { return x < a ? a : x > b ? b : x; }
FN int least(int a, int b) { return a < b ? a : b; }
FN int large(int a, int b) { return a > b ? a : b; }
FN real clamp(real x, real a, real b) { return MIN(MAX(x, a), b); }

/* 스레드마다의 몫을 모은다. CPU 에서는 그대로다. 더하는 순서가 정해져 있어 다시 계산해도 같다 */
FN real total(real x, Work *w)
{
#ifdef SPLIT
    w->part[TID] = x;
    BAR();
    x = 0;
    for (int i = 0; i < NT; i++) x += w->part[i];
    BAR();
#else
    (void)w;
#endif
    return x;
}
FN real largest(real x, Work *w)
{
#ifdef SPLIT
    w->part[TID] = x;
    BAR();
    for (int i = 0; i < NT; i++) x = MAX(x, w->part[i]);
    BAR();
#else
    (void)w;
#endif
    return x;
}

/* ---- 쓸기 */
#ifdef SPLIT
#define AT(row, j) g[(row) * A + (j) * B]
#else
#define AT(row, j) g[(row) * A + (j)]                                  /* 날이 놓인 축이 이어져 있어야 SIMD 로 바뀐다 */
#endif

/* 날이 x0 에서 x1 로 가며 쓴다. 움직이는 축은 rows 칸 (간격 A), 날이 놓인 축은 n 칸 (간격 B), 날 가운데는 c. 반환: 밀린 최대량 (칸의 높이를 더한 mm). weigh 가 0 이면 재지 않는다 */
FN real drag(real *g, int A, int B, int rows, int n, real x0, real x1, real c, real h0, real h1, real slope, const Setup *s, const Sand *p, Work *w, int weigh)
{
    OWN(carry, BLADE); OWN(cover, BLADE); OWN(keep, BLADE); OWN(drop, BLADE); OWN(lean, BLADE);
    real *q = w->q, peak = 0, fall = p->tan * CELL, move = x1 - x0, side = s->side;
    int steps = (int)M(ceil)(ABS(move) / STEP), way = move < 0 ? -1 : 1, row = 0;
    LANES(j, n) {
        real d = (j + K(0.5)) * CELL - c, f = clamp((s->blade / 2 - ABS(d)) / CELL + K(0.5), 0, 1);
        MY(carry, j) = 0;
        MY(cover, j) = f;                                              /* 칸에서 날이 덮은 비율 */
        MY(keep, j) = f > 0 ? 1 - f : 0;
        MY(drop, j) = f > 0 ? K(0) : K(1);                             /* 날 밖으로 흐른 자갈은 그 자리에 남는다 */
        MY(lean, j) = d * slope;
    }
#ifdef SPLIT
    if (weigh) LANES(i, steps + 1) w->peak[i] = 0;
    BAR();
#endif
    for (int i = 0; i <= steps; i++) {
        real f = steps ? (real)i / steps : K(0), h = h0 + f * (h1 - h0), all = 0;
        row = inti((int)M(floor)((x0 + f * move) / CELL), 0, rows - 1);
        SUM(all)
        LANES(j, n) {
            real old = AT(row, j), tot = old + MY(carry, j), cut = MIN(tot, h + MY(lean, j));
            real rest = MY(cover, j) * cut + MY(keep, j) * old + MY(drop, j) * tot;
            AT(row, j) = rest;
            q[j + 1] = tot - rest;
            all += tot - rest;
        }
        LANE(0) q[0] = q[1];                                           /* 끝 칸에서는 밖으로 퍼지지 않는다 */
        LANE(n - 1) q[n + 1] = q[n];
#ifdef SPLIT
        if (weigh) ADD(&w->peak[i], (int)(all * 4096));
#else
        peak = MAX(peak, all);
#endif
        BAR();
        SIMD
        LANES(j, n) MY(carry, j) = q[j + 1] * (1 - 2 * side) + (q[j] + q[j + 2]) * side;
        BAR();
    }
    /* 날 앞에 남은 자갈을 옮긴 자갈의 비탈로 내려놓는다 */
#ifdef SPLIT
    LANES(j, n) {
        real a = MAX(carry, K(0)), top = M(sqrt)(2 * a * fall), sum = K(1e-9);
        for (int k = 1; k <= 25 && top > k * fall; k++) sum += top - k * fall;
        for (int k = 1; k <= 25 && (k == 1 || top > k * fall); k++) AT(inti(row + way * k, 0, rows - 1), j) += (MAX(top - k * fall, K(0)) + (k == 1 ? K(1e-9) : K(0))) * a / sum;
    }
    BAR();
    if (weigh) {
        int m = 0;
        LANES(i, steps + 1) m = large(m, w->peak[i]);
        peak = largest((real)m, w) / 4096;
    }
#else
    (void)B; (void)weigh;
    real top[BLADE], sum[BLADE], most = 0;
    for (int j = 0; j < n; j++) {
        carry[j] = MAX(carry[j], K(0));
        top[j] = M(sqrt)(2 * carry[j] * fall);
        most = MAX(most, top[j]);
        sum[j] = K(1e-9);
    }
    int far = inti((int)(most / fall) + 1, 1, 25);
    for (int k = 1; k <= far; k++)
        for (int j = 0; j < n; j++) sum[j] += MAX(top[j] - k * fall, K(0));
    for (int j = 0; j < n; j++) sum[j] = carry[j] / sum[j];
    for (int k = 1; k <= far; k++) {
        real *z = &AT(inti(row + way * k, 0, rows - 1), 0), tiny = k == 1 ? K(1e-9) : K(0);
        SIMD
        for (int j = 0; j < n; j++) z[j] += (MAX(top[j] - k * fall, K(0)) + tiny) * sum[j];
    }
#endif
    return peak;
}

/* sand_sim.sweep: 지형 m [SIZE] 의 안쪽에 쓸기 하나. a 는 limit 을 지난 것. 반환: 미는 양 mL */
FN real sweep(real *m, const real *a, const Setup *s, const Sand *p, Work *w, int weigh)
{
    int i = a[4] > 45, rows = i ? NV : NU;                             /* i: 움직이는 축 (0 은 u, 1 은 v) */
    int lo = large((int)((a[1 - i] - s->blade / 2) / CELL) - 1, 0), hi = least((int)((a[1 - i] + s->blade / 2) / CELL) + 2, i ? NU : NV);      /* 날이 걸치는 칸 */
    real go = a[i + 2] - a[i], off = go > 0 ? p->shift : go < 0 ? -p->shift : K(0), slope = M(tan)(a[7] * RAD), *g = m + R * S + R + lo * (i ? S : 1);
#ifndef SPLIT
    if (i) {                                                           /* 폭 방향: 바뀔 수 있는 칸만 돌려 담아 계산한다 */
        real t[(NV + 1) * BLADE];
        int n = hi - lo, from = large((int)((MIN(a[1], a[3]) - ABS(off)) / CELL) - 27, 0), to = least((int)((MAX(a[1], a[3]) + ABS(off)) / CELL) + 28, NV);
        for (int j = 0; j < n; j++)
            for (int v = from; v < to; v++) t[(v - from) * n + j] = g[j * S + v];
        real x = drag(t, n, 1, to - from, n, a[1] + off - from * CELL, a[3] + off - from * CELL, a[0] - lo * CELL, a[5] - p->dig, a[6] - p->dig, slope, s, p, w, weigh);
        for (int j = 0; j < n; j++)
            for (int v = from; v < to; v++) g[j * S + v] = t[(v - from) * n + j];
        return x * ML;
    }
#endif
    return drag(g, i ? 1 : S, i ? S : 1, rows, hi - lo, a[i] + off, a[i + 2] + off, a[1 - i] - lo * CELL, a[5] - p->dig, a[6] - p->dig, slope, s, p, w, weigh) * ML;
}

/* ---- 무너짐 (sand_sim.relax) */
#ifdef SPLIT
/* 칸 i 와 j 사이에서 흐르는 높이. j 가 높으면 + */
FN real flow(const real *m, const real *old, const real *fl, int i, int j, real hi, real lo)
{
    real d = m[j] - m[i], x = ABS(d);
    if (x <= lo) return 0;
    int k = d > 0 ? j : i;
    real fresh = MIN(MIN(x, hi) - lo, MAX(m[k] - old[k], K(0))), g = MIN(MAX(x - hi, K(0)) + fresh, m[k] - fl[k]) / 4;
    return d > 0 ? g : -g;
}

/* 나란한 줄 n 개 (간격 A) 에서, 줄마다 이웃한 칸 (len 개, 간격 B) 사이로 자갈을 흘린다. 스레드가 줄보다 많으면 한 줄을 parts 토막으로 나눠 맡는다.
   줄 [c0, c1) 의 칸 cut 과 다음 칸 사이는 날이 막는다. out: 흐름이 있던 첫 줄, 끝 줄, 첫 칸, 끝 칸. 반환: 이 스레드가 본 가장 큰 흐름 */
FN real slide(real *m, const real *old, const real *fl, int n, int len, int A, int B, int cut, int c0, int c1, real hi, real lo, int *out)
{
    int parts = inti(NT / n, 1, large(len / 4, 1));
    real worst = 0, head = 0, tail = 0;                                /* 토막의 앞 끝과 뒤 끝을 지나는 흐름. 옆 토막이 바꾸기 전에 먼저 계산한다 */
#define FLOW(j, k) ((k) == cut && (j) >= c0 && (j) < c1 ? K(0) : flow(m, old, fl, (j) * A + (k) * B, (j) * A + ((k) + 1) * B, hi, lo))
    if (parts > 1) {
        LANES(t, n * parts) {
            int j = t % n, p = t / n, a = len * p / parts, b = len * (p + 1) / parts;
            if (a > 0) head = FLOW(j, a - 1);
            if (b < len) tail = FLOW(j, b - 1);
        }
        BAR();
    }
    LANES(t, n * parts) {
        int j = t % n, p = t / n, a = len * p / parts, b = len * (p + 1) / parts;
        real last = head;
        for (int k = a; k < b; k++) {
            real f = k + 1 < b ? FLOW(j, k) : tail;
            if (f != 0) {
                out[0] = least(out[0], j), out[1] = large(out[1], j), out[2] = least(out[2], k), out[3] = large(out[3], k);
                worst = MAX(worst, ABS(f));
            }
            m[j * A + k * B] += f - last;
            last = f;
        }
    }
    return worst;
}
#else
/* 이웃한 두 줄 사이에서 흐르는 높이 q. 반환: 가장 큰 값 */
static inline real flows(real *restrict q, const real *z0, const real *z1, const real *o0, const real *o1, const real *f0, const real *f1, int n, real hi, real lo)
{
    real most = 0;
    SIMD
    for (int v = 0; v < n; v++) {
        real a = z0[v], b = z1[v], oa = o0[v], ob = o1[v], fa = f0[v], fb = f1[v], d = b - a, x = ABS(d);
        real fresh = MIN(MAX(MIN(x, hi) - lo, K(0)), MAX(d > 0 ? b - ob : a - oa, K(0)));
        real g = MIN(MAX(x - hi, K(0)) + fresh, d > 0 ? b - fb : a - fa) / 4;
        q[v] = d > 0 ? g : -g;
        most = MAX(most, g);
    }
    return most;
}
#endif

/* 줄 a ~ b-1 에서 비탈보다 가파른 곳을 무너뜨린다. old 위에 새로 쌓인 자갈은 lo, 나머지는 hi 까지 버틴다.
   날이 막는 곳: 줄 cut_u 와 다음 줄 사이의 칸 [c0, c1), 또는 칸 cut_v 와 다음 칸 사이의 줄 [c0, c1). 없으면 -1.
   지난 번에 바뀐 줄 [x, y) 의 둘레 한 줄 밖에서는 흐름이 0 이므로 계산하지 않는다. */
FN void relax(real *m, const real *old, const real *fl, int a, int b, real hi, real lo, int iters, int cut_u, int cut_v, int c0, int c1, Work *w)
{
    int x = a, y = b;
#ifdef SPLIT
    LANE(0) for (int i = 0; i < 3; i++) w->most[i] = 0, w->from[i] = b, w->to[i] = a;
    BAR();
#else
    real before[W], q[W + 1];
    (void)w;
#endif
    for (int it = 0; it < iters; it++) {
        int from = large(x - 1, a), to = least(y + 1, b);
        real worst = 0;
        if (to <= from) break;
        x = b, y = a;
#ifdef SPLIT
        int k1[4] = {W, -1, H, -1}, k2[4] = {H, -1, W, -1};
        real *z = m + from * S;
        const real *o = old + from * S, *f = fl + from * S;
        worst = slide(z, o, f, W, to - from, 1, S, cut_u - from, c0, c1, hi, lo, k1);      /* 줄 방향 */
        BAR();
        worst = MAX(worst, slide(z, o, f, to - from, W, S, 1, cut_v, c0 - from, c1 - from, hi, lo, k2));      /* 칸 방향 */
        if (k1[1] >= 0) x = from + k1[2], y = from + k1[3] + 2;
        if (k2[1] >= 0) x = least(x, from + k2[0]), y = large(y, from + k2[1] + 1);
        int k = it % 3;                                                /* 모으는 자리 셋을 돌려 쓴다. 다음다음에 쓸 자리를 미리 비운다 */
        LANE(0) { int e = (it + 2) % 3; w->most[e] = 0; w->from[e] = b; w->to[e] = a; }
        if (worst > 0) {                                               /* 흐름을 본 스레드만 적는다 */
            HIGH(&w->most[k], BITS(worst));
            LOW(&w->from[k], x);
            HIGH(&w->to[k], y);
        }
        BAR();
        worst = REAL(w->most[k]), x = w->from[k], y = w->to[k];
#else
        for (int v = 0; v < W; v++) before[v] = 0;
        for (int u = from; u + 1 < to; u++) {
            real *z = m + u * S;
            const real *o = old + u * S, *f = fl + u * S;
            real t = flows(q, z, z + S, o, o + S, f, f + S, W, hi, lo);
            if (u == cut_u) {
                t = 0;
                for (int v = c0; v < c1; v++) q[v] = 0;
                for (int v = 0; v < W; v++) t = MAX(t, ABS(q[v]));
            }
            SIMD
            for (int v = 0; v < W; v++) {
                z[v] = z[v] + q[v] - before[v];
                before[v] = q[v];
            }
            if (t > 0) { x = least(x, u); y = u + 2; }
            worst = MAX(worst, t);
        }
        for (int v = 0; v < W; v++) m[(to - 1) * S + v] -= before[v];
        for (int u = from; u < to; u++) {
            real *z = m + u * S;
            const real *o = old + u * S, *f = fl + u * S;
            real t = flows(q + 1, z, z + 1, o, o + 1, f, f + 1, W - 1, hi, lo);
            q[0] = q[W] = 0;
            if (cut_v >= 0 && u >= c0 && u < c1) {
                q[cut_v + 1] = t = 0;
                for (int v = 0; v < W; v++) t = MAX(t, ABS(q[v]));
            }
            if (t > 0) {
                SIMD
                for (int v = 0; v < W; v++) z[v] = z[v] + q[v + 1] - q[v];
                x = least(x, u); y = large(y, u + 1);
            }
            worst = MAX(worst, t);
        }
#endif
        if (worst < K(0.01)) break;
    }
}

/* sand_sim.Bed.push: old 에 쓸기 하나를 쓴 지형을 m 에. a 는 limit 을 지난 것 */
FN void push(real *m, const real *old, const real *a, const Setup *s, const Sand *p, Work *w)
{
    int i = a[4] > 45;
    real go = a[i + 2] - a[i], off = go > 0 ? p->shift : go < 0 ? -p->shift : K(0), reach = (i ? s->blade / 2 : K(0)) + 46, hi = s->still * CELL, lo = p->tan * CELL, b[8];
    int n = large(1, (int)M(ceil)(ABS(go) / SEG));
    SIMD
    LANES(j, SIZE) m[j] = old[j];
    BAR();
    for (int j = 0; j < 8; j++) b[j] = a[j];
    for (int k = 0; k < n; k++) {
        real f0 = (real)k / n, f1 = (real)(k + 1) / n;
        b[i] = a[i] + f0 * go;
        b[i + 2] = a[i] + f1 * go;
        b[5] = a[5] + f0 * (a[6] - a[5]);
        b[6] = a[5] + f1 * (a[6] - a[5]);
        sweep(m, b, s, p, w, 0);
        real e = b[i + 2] + off, c = b[3 - i], cu = i ? c : e;         /* 자갈이 닿는 면, 날 가운데, 그 가운데 u 쪽 */
        /* 날의 앞과 뒤를 가르는 칸과, 날이 걸친 칸 [c0, c1). 칸 가운데에 꼭 맞으면 반올림에 따라 갈리므로 EVEN 만큼 한쪽으로 본다 */
        int edge = (int)M(floor)(e / CELL - K(0.5) + EVEN) + R;
        int c0 = large((int)M(ceil)((c - s->blade / 2 - 1) / CELL - K(0.5) - EVEN) + R, 0), c1 = least((int)M(floor)((c + s->blade / 2 + 1) / CELL - K(0.5) + EVEN) + R + 1, i ? H : W);
        relax(m, old, s->floor, large(0, (int)((cu - reach) / CELL) + R), least((int)((cu + reach) / CELL) + R + 1, H), hi, lo, TURN, i ? -1 : edge, i ? edge : -1, c0, c1, w);
    }
    relax(m, old, s->floor, 0, H, hi, lo, 300, -1, -1, 0, 0, w);
}

/* 연석이나 블록 위, 밖에 있는 자갈 (mL). sum(Bed.amount()) */
FN real spilled(const real *m, const Setup *s, Work *w)
{
    real x = 0;
    const real *f = s->floor;
    SUM(x)
    LANES(j, SIZE) x += f[j] > NONE ? m[j] - f[j] : K(0);
    return total(x, w) * ML;
}

/* ---- 점수: repair.Score 와 기준을 넘은 양의 벌점 (route.Planner.rate) */
FN void sums(const real *z, const real *mask, real level, Work *w)
{
    real *P = w->u.sum;
    LANES(x, PW) P[x] = 0;
    LANES(u, NU) {                                                     /* 좌우로 PAD 칸 늘려 둘레 네모가 지도 밖으로 나가도 그대로 읽는다 */
        real run = 0, *p = P + (u + 1) * PW;
        const real *r = z + (u + R) * S + R, *k = mask ? mask + u * NV : 0;
        for (int v = 0; v <= PAD; v++) p[v] = 0;
        for (int v = 0; v < NV; v++) {
            run += k ? k[v] * (r[v] - level) : r[v] - level;
            p[PAD + 1 + v] = run;
        }
        for (int v = NV + PAD + 1; v < PW; v++) p[v] = run;
    }
    BAR();
    for (int u = 2; u <= NU; u++) {
        SIMD
        LANES(x, PW) P[u * PW + x] += P[(u - 1) * PW + x];
    }
    BAR();
}

/* 자리마다 a x b 칸 네모의 합. ok 인 자리의 (평균 - 작업 높이) 제곱을 sq 에 더하고, 목표에서 벗어난 가장 큰 양을 돌려준다 */
FN real boxes(const real *ok, int a, int b, real off, real *sq, const Work *w)
{
    const real *P = w->u.sum + PAD, each = K(1) / (a * b);
    real most = 0, all = 0;
    LANES(u, NU - a + 1) {
        const real *p = P + u * PW, *q = p + a * PW, *k = ok + u * NV;
#ifndef SPLIT
#pragma omp simd reduction(+ : all) reduction(max : most)
#endif
        for (int v = 0; v < NV - b + 1; v++) {
            real x = (q[v + b] - p[v + b] - q[v] + p[v]) * each;
            all += k[v] * x * x;
            most = MAX(most, k[v] * ABS(x + off));
        }
    }
    *sq += all;
    return most;
}

FN real rate(const real *z, const Setup *s, Work *w)
{
    real a = 0, b = 0, c = 0, d = 0, none = 0, worst, off = s->level - s->target;
    const real *P = w->u.sum + PAD;
    sums(z, s->todo, s->level, w);
    LANES(u, NU) {
        const real *r = z + (u + R) * S + R, *k = s->todo + u * NV, *n11 = s->near11 + u * NV, *n21 = s->near21 + u * NV;
        const real *p5 = P + large(u - 5, 0) * PW, *q5 = P + least(u + 6, NU) * PW, *p10 = P + large(u - 10, 0) * PW, *q10 = P + least(u + 11, NU) * PW;
#ifndef SPLIT
#pragma omp simd reduction(+ : a, b, c)
#endif
        for (int v = 0; v < NV; v++) {
            real e = k[v] * (r[v] - s->level), x = (q5[v + 6] - p5[v + 6] - q5[v - 5] + p5[v - 5]) * n11[v], y = (q10[v + 11] - p10[v + 11] - q10[v - 10] + p10[v - 10]) * n21[v];
            a += e * e;
            b += x * x;
            c += y * y;
        }
    }
    a = total(a, w), b = total(b, w), c = total(c, w);
    sums(z, 0, s->level, w);
    worst = boxes(s->full, N, N, off, &none, w);
    worst = MAX(worst, boxes(s->side0, RIM, N, off, &d, w));
    worst = MAX(worst, boxes(s->side1, N, RIM, off, &d, w));
    d = total(d, w), worst = largest(worst, w);
    return M(sqrt)(a / s->cells) + 3 * M(sqrt)(b / s->cells) + 3 * M(sqrt)(c / s->cells) + 3 * M(sqrt)(d / s->edges) + worst + s->miss * MAX(worst - s->stop, K(0));
}

/* ---- 쓸기를 할 수 있게 고치고 확인하기 */
/* sand_sim.limit: 날이 연석에 닿지 않게 시작과 끝을 안쪽으로 옮긴다 */
FN void limit(real *a, const Setup *s)
{
    int wide = a[4] > 45;
    for (int i = 0; i < 4; i++) {
        real n = (i % 2 ? NV : NU) * CELL, half = MIN(((i % 2) ^ wide ? s->blade / 2 : s->half) + s->clear, n / 2);
        a[i] = clamp(a[i], half, n - half);
    }
}

/* 날을 up 올렸을 때 미는 양과 옆으로 넘치는 것이 한도 안인지 */
FN int fits(real up, int n, real most, real tan, const Work *w)
{
    real c[BANDS] = {0};
    for (int t = 0; t < n; t++) {
        real sum = 0;
        int ok = 1;
        for (int b = 0; b < BANDS; b++) {
            real x = MAX(c[b] + w->u.lift.over[t][b] - up, K(0)), y = MAX(w->u.lift.side[t][b] - up, K(0));
            c[b] = x;
            sum += x;
            ok &= 2 * tan * CELL * x <= y * y;
        }
        if (!ok || sum > most) return 0;
    }
    return 1;
}

/* repair.lift: 지형 z 에서 한 번에 미는 양을 넘거나 옆으로 넘칠 쓸기는 날을 올리고, 앞 벽과 날 사이에 더미가 들어가지 않으면 그 전에 멈춘다 */
FN void lift(const real *z, real *a, const Setup *s, Work *w)
{
    int i = a[4] > 45, cols = i ? NU : NV, rows = i ? NV : NU, A = i ? 1 : S, B = i ? S : 1;
    const real *g = z + R * S + R;
    real band = s->blade / BANDS, tan = s->sand.tan, x[BANDS + 1], far = ABS(a[i + 2] - a[i]), go = a[i + 2] < a[i] ? K(-1) : K(1), most = s->most / (band * CELL / 1000), high = 0;
    int n = (int)(far / CELL + K(0.5)), k = (go > 0 ? 0 : 1) + 2 * i;
    for (int b = 0; b <= BANDS; b++) x[b] = clamp((a[1 - i] + ((real)b / BANDS - K(0.5)) * s->blade) / CELL, 0, (real)cols);
    LANES(t, n) {
        real at = (t + K(0.5)) * CELL, tip = a[5] + (a[6] - a[5]) * at / far - s->sand.dig, sum = 0, last = 0;
        int row = inti((int)M(floor)((a[i] + go * at) / CELL), 0, rows - 1), c = (int)x[0];
        const real *r = g + row * A;
        for (int b = 0; b <= BANDS; b++) {                             /* 나눈 폭마다의 평균 높이. 칸에 걸친 만큼만 더한다 */
            int e = least((int)x[b], cols - 1);
            for (; c < e; c++) sum += r[c * B];
            real q = sum + r[e * B] * (x[b] - e);
            if (b) {
                int m = least((int)((x[b] + x[b - 1]) / 2), cols - 1), j = i ? m * NV + row : row * NV + m;
                real side = BIG;
                w->u.lift.over[t][b - 1] = (q - last) / MAX(x[b] - x[b - 1], K(1e-9)) - tip;
                for (int d = i ? 0 : 2; d < (i ? 2 : 4); d++) side = MIN(side, s->top[d * NU * NV + j] + s->over - tip + MAX(s->far[d * NU * NV + j] - band / 2, K(0)) * tan);
                w->u.lift.side[t][b - 1] = side;
                w->u.lift.gap[t][b - 1] = MAX(s->far[k * NU * NV + j] - s->sand.shift, K(0));
                w->u.lift.ahead[t][b - 1] = s->top[k * NU * NV + j] + s->over - tip;
            }
            last = q;
        }
    }
    BAR();
    if (!fits(0, n, most, tan, w)) {
        real low = 0;
        for (int t = 0; t < n; t++)
            for (int b = 0; b < BANDS; b++) high = MAX(high, w->u.lift.over[t][b]);
        for (int j = 0; j < 7; j++) {
            real mid = (low + high) / 2;
            if (fits(mid, n, most, tan, w)) high = mid; else low = mid;
        }
    }
    real c[BANDS] = {0}, stop = far;
    for (int t = 0; t < n && stop == far; t++)
        for (int b = 0; b < BANDS; b++) {
            real gap = w->u.lift.gap[t][b];
            c[b] = MAX(c[b] + w->u.lift.over[t][b] - high, K(0));
            if (CELL * c[b] > MAX(w->u.lift.ahead[t][b] - high, K(0)) * gap + gap * gap * tan / 2) stop = t * K(CELL);      /* 다 들어가지 않는 걸음의 앞까지 */
        }
    BAR();
    a[6] = a[5] + (a[6] - a[5]) * stop / MAX(far, K(1e-9)) + high;
    a[5] += high;
    a[i + 2] = a[i] + go * stop;
}

/* region.apart: 지도에 나란한 네모와 블록 사이의 거리의 아래쪽 한계 */
FN real apart(real u, real v, real hu, real hv, const real *b)
{
    real c = b[4], t = b[5], C = ABS(c), T = ABS(t), du = u - b[0], dv = v - b[1];
    real p = MAX(ABS(du) - hu - b[2] * C - b[3] * T, ABS(dv) - hv - b[2] * T - b[3] * C);
    return MAX(p, MAX(ABS(du * c + dv * t) - b[2] - hu * C - hv * T, ABS(dv * c - du * t) - b[3] - hu * T - hv * C));
}

/* repair.allowed 와 5 mm 이상 움직이는지. 32비트 반올림으로 경계를 넘지 않게 TINY 만큼 안쪽으로 본다 */
#define TINY K(1e-3)
FN int allowed(const real *a, const Setup *s, int first)
{
    int i = a[4] > 45;
    real hu = (i ? s->blade / 2 : s->half) + s->clear, hv = (i ? s->half : s->blade / 2) + s->clear;
    if (ABS(a[i + 2] - a[i]) < 5 || hu > NU * CELL / K(2) || hv > NV * CELL / K(2)) return 0;
    for (int b = 0; b < s->n_blocks; b++)
        if (apart((a[0] + a[2]) / 2, (a[1] + a[3]) / 2, ABS(a[2] - a[0]) / 2 + hu, ABS(a[3] - a[1]) / 2 + hv, s->blocks + 8 * b) < TINY) return 0;
    if (s->still_robot)
        for (int k = 0; k < 9; k++) {
            real u = a[0] + (a[2] - a[0]) * k / 8, v = a[1] + (a[3] - a[1]) * k / 8, x = s->base[0] + s->base[1] * u + s->base[2] * v, y = s->base[3] + s->base[4] * u + s->base[5] * v;
            real r = M(sqrt)(x * x + y * y), t = M(atan2)(y, x) / RAD - s->angle0;
            t -= 360 * M(floor)(t / 360);
            if (r < s->reach0 + TINY || r > s->reach1 - TINY || t > s->angle1 - s->angle0) return 0;
        }
    if (MIN(a[5], a[6]) - s->blade / 2 * M(tan)(ABS(a[7]) * RAD) < s->low + TINY) return 0;
    if (MIN(a[0], a[2]) < s->room0 || MAX(a[0], a[2]) > s->room1 || (a[2] >= s->done0 && a[2] < s->done1)) return 0;
    for (int b = 0; first && b < s->avoids; b++) {
        real d = 0;
        for (int k = 0; k < 5; k++) d = MAX(d, ABS(a[k] - s->avoid[8 * b + k]));
        if (d <= 15) return 0;                                         /* repair.SAME */
    }
    return 1;
}

/* ---- 담금질 */
FN real rnd(u64 *s)                                                    /* 0 이상 1 미만 (PCG32) */
{
    u64 o = *s;
    *s = o * 6364136223846793005ULL + 1442695040888963407ULL;
    unsigned x = (unsigned)(((o >> 18) ^ o) >> 27), r = (unsigned)(o >> 59);
    x = (x >> r) | (x << ((32 - r) & 31));
    return (x >> 8) * K(5.9604644775390625e-08);
}
FN real gauss(u64 *s)
{
    real a = rnd(s), b = rnd(s);
    return M(sqrt)(-2 * M(log)(1 - a)) * M(cos)(K(6.283185307179586) * b);
}

FN real *map_of(real *maps, int flip, int t, int e) { return maps + (((size_t)flip * MAXN + t - 1) * (CASES + 1) + e) * SIZE; }      /* t 번 쓴 뒤 e 번째 조건의 지형. e 가 CASES 면 조건들의 평균 */

/* w->next 의 from 번째부터 쓸기를 차례로 쓰고 점수를 낸다 (route.Planner.extend). 앞의 지형은 지금 경로의 것을 쓴다.
   뒤를 잘라 낸 경로가 더 좋으면 거기까지만 남긴다. 할 수 없는 쓸기가 있으면 BIG */
FN real evaluate(const Setup *s, const Chain *c, real *maps, Work *w, int from)
{
    real best = BIG, a[8];
    int n = w->next.n, keep = 0;
    for (int t = from; t < n; t++) {
        int flip = t == from ? c->flip[t] : !c->flip[t];
        const real *mean = t ? map_of(maps, flip, t, CASES) : s->first;
        real *next = map_of(maps, !c->flip[t + 1], t + 1, CASES), cost = 0;
        for (int k = 0; k < 8; k++) a[k] = w->next.raw[t][k];
        BAR();
        lift(mean, a, s, w);
        if (!allowed(a, s, t == 0)) break;
        SIMD
        LANES(j, SIZE) w->u.z[j] = mean[j];
        BAR();
        if (sweep(w->u.z, a, s, &s->sand, w, 1) > s->most) break;
        for (int e = 0; e < CASES; e++) {
            real *out = map_of(maps, !c->flip[t + 1], t + 1, e);
            push(w->u.z, t ? map_of(maps, flip, t, e) : s->first, a, s, &s->cases[e], w);
            SIMD
            LANES(j, SIZE) {
                out[j] = w->u.z[j];
                next[j] = (e ? next[j] : K(0)) + out[j] / CASES;
            }
            BAR();
            cost += rate(out, s, w) + s->spill * (spilled(out, s, w) - s->had);
        }
        cost = cost / CASES + s->cost * (t + 1);
        LANE(0) for (int k = 0; k < 8; k++) w->next.act[t][k] = a[k];
        if (cost < best) best = cost, keep = t + 1;
        if (t == n - 1) {                                              /* 끝까지 할 수 있는 경로만 받아들인다 */
            BAR();
            LANE(0) w->next.n = keep, w->next.cost = best;
            BAR();
            return best;
        }
    }
    BAR();
    return BIG;
}

/* 새 쓸기 하나 (repair.candidates). 셋 가운데 하나는 규칙 후보를 조금 바꾼 것이다 */
FN void fresh(real *a, const Setup *s, u64 *r)
{
    int i = rnd(r) < K(0.5);
    if (s->rules && rnd(r) < K(0.33)) {
        const real *b = s->rule + 8 * least((int)(rnd(r) * s->rules), s->rules - 1);
        for (int k = 0; k < 8; k++) a[k] = b[k] + gauss(r) * s->step[k];
        i = a[4] > 45;
    } else {
        real c = s->box[2 - 2 * i] - 30 + rnd(r) * (s->box[3 - 2 * i] - s->box[2 - 2 * i] + 60);
        a[i] = s->box[2 * i] - 80 + rnd(r) * (s->box[2 * i + 1] - s->box[2 * i] + 160);
        a[i + 2] = s->box[2 * i] - 80 + rnd(r) * (s->box[2 * i + 1] - s->box[2 * i] + 160);
        a[1 - i] = c;
        a[5] = s->height - 1 + 4 * rnd(r);
        a[6] = a[5] + (rnd(r) < K(0.5) ? K(3) * rnd(r) - K(1.5) : K(0));
        a[7] = rnd(r) < K(0.5) ? K(3) * rnd(r) - K(1.5) : K(0);
    }
    a[4] = i ? K(90) : K(0);
    a[3 - i] = a[1 - i];
    limit(a, s);
}

/* 지형 z 에서 쓸 쓸기 하나를 빠른 계산으로 고른다. from 이 있으면 그것을 조금 바꾼 것, 없으면 새로 뽑은 것 가운데, 뒤의 쓸기 after 까지 쓴 결과가 가장 좋은 것. 없으면 0 */
FN int screen(real *out, const real *z, const real *from, const real (*after)[8], int n, int first, const Setup *s, real *spare, Work *w, u64 *r, real size)
{
    real best = BIG;
    for (int t = 0, all = from ? s->tries : s->looks; t < all; t++) {
        real a[8], b[8];
        if (from) {
            int i = from[4] > 45;
            for (int k = 0; k < 8; k++) a[k] = from[k] + gauss(r) * s->step[k] * size;
            a[4] = from[4];
            a[3 - i] = a[1 - i];
            limit(a, s);
        } else fresh(a, s, r);
        for (int k = 0; k < 8; k++) b[k] = a[k];
        lift(z, b, s, w);
        if (!allowed(b, s, first)) continue;
        SIMD
        LANES(j, SIZE) w->u.z[j] = z[j];
        BAR();
        if (sweep(w->u.z, b, s, &s->sand, w, 1) > s->most) continue;
        for (int k = 0; k < n; k++) sweep(w->u.z, after[k], s, &s->sand, w, 0);
#ifdef SPLIT
        LANES(j, SIZE) spare[j] = w->u.z[j];                           /* 누적합과 자리를 같이 쓰므로 옮겨 둔다 */
        BAR();
        real x = rate(spare, s, w);
#else
        (void)spare;
        real x = rate(w->u.z, s, w);
#endif
        if (x < best) {
            best = x;
            for (int k = 0; k < 8; k++) out[k] = a[k];
        }
    }
    return best < BIG;
}

/* 경로를 한 번 바꿔 보고 받아들일지 정한다. f: 지금까지 지난 비율 (0 ~ 1) */
FN void trial(const Setup *s, Chain *c, real *maps, Work *w, u64 *r, real f)
{
    const Route *now = &c->now;
    real op = rnd(r), temp = s->hot * M(exp)(f * M(log)(s->cold / s->hot)), size = 1 - K(0.7) * f, a[8] = {0}, cost;
    int n = now->n, i = least((int)(rnd(r) * n), n - 1), kind = !n ? 3 : op < K(0.6) ? 0 : op < K(0.75) ? 1 : op < K(0.85) && n > 1 ? 2 : op < K(0.95) && n < s->left ? 3 : op >= K(0.95) && n > 1 ? 4 : 0;
    if (kind == 3) i = least((int)(rnd(r) * (n + 1)), n);              /* 0 조금 바꾸기, 1 새로 뽑기, 2 빼기, 3 넣기, 4 이웃한 두 쓸기의 순서 바꾸기 */
    if (kind == 4) i = least((int)(rnd(r) * (n - 1)), n - 2);
    int skip = kind == 3 ? 0 : 1, new_ = kind != 2 && kind != 4;       /* 뒤에 이어질 쓸기는 i + skip 번째부터 */
    if (new_) {
        const real *z = i ? map_of(maps, c->flip[i], i, CASES) : s->first;
        if (!screen(a, z, kind == 0 ? now->raw[i] : 0, now->act + i + skip, n - i - skip, i == 0, s, map_of(maps, !c->flip[MAXN], MAXN, CASES), w, r, size)) return;
    }
    LANE(0) {
        Route *q = &w->next;
        q->n = n + (kind == 3) - (kind == 2);
        for (int t = 0; t < i; t++)
            for (int k = 0; k < 8; k++) q->raw[t][k] = now->raw[t][k], q->act[t][k] = now->act[t][k];
        if (new_) for (int k = 0; k < 8; k++) q->raw[i][k] = a[k];
        for (int t = i + new_; t < q->n; t++)
            for (int k = 0; k < 8; k++) q->raw[t][k] = now->raw[kind == 4 ? (t == i ? i + 1 : t == i + 1 ? i : t) : t - (kind == 3) + (kind == 2)][k];
    }
    BAR();
    if (w->next.n == i) {                                              /* 마지막 쓸기를 뺐다. 지형은 이미 있다 */
        cost = 0;
        for (int e = 0; e < CASES; e++) {
            const real *z = i ? map_of(maps, c->flip[i], i, e) : s->first;
            cost += rate(z, s, w) + s->spill * (spilled(z, s, w) - s->had);
        }
        cost = cost / CASES + s->cost * i;
        LANE(0) w->next.cost = cost;
        BAR();
    } else cost = evaluate(s, c, maps, w, i);
    real u = rnd(r), had = now->cost;
    int ok = cost < BIG && (cost < had || u < M(exp)((had - cost) / temp));
    BAR();
    LANE(0) {
        c->tried++;
        c->looked += new_ ? (kind ? s->looks : s->tries) : 0;
        if (ok) {
            c->taken++;
            c->worse += cost > had;
            for (int t = i + 1; t <= w->next.n; t++) c->flip[t] = !c->flip[t];
            for (int t = w->next.n; t < MAXN; t++)                     /* 안 쓰는 칸을 비운다. GPU 의 공유 메모리에는 앞 커널이 남긴 값이 있다 */
                for (int k = 0; k < 8; k++) w->next.raw[t][k] = w->next.act[t][k] = 0;
            c->now = w->next;
            if (cost < c->best.cost) c->best = w->next;
        }
    }
    BAR();
}

/* 처음 경로 (now.raw) 의 지형과 점수를 계산한다. 할 수 없는 쓸기가 있으면 빈 경로로 시작한다 */
FN void begin(const Setup *s, Chain *c, real *maps, Work *w)
{
    real none = rate(s->first, s, w) + s->spill * (spilled(s->first, s, w) - s->had), cost = BIG;
    LANE(0) {
        for (int t = 0; t <= MAXN; t++) c->flip[t] = 0;
        c->tried = c->taken = c->worse = c->looked = 0;
        w->next = c->now;
    }
    BAR();
    int n = w->next.n;
    if (n) cost = evaluate(s, c, maps, w, 0);
    LANE(0) {
        if (cost < none) {
            for (int t = 1; t <= w->next.n; t++) c->flip[t] = 1;
        } else w->next.n = 0, w->next.cost = none;
        c->now = c->best = w->next;
        c->ready = 1;
    }
    BAR();
}

/* ---- 밖에서 부르는 것 */
#ifdef __CUDACC__
/* 블록마다 담금질 하나를 steps 번 이어 간다. 온도는 f0 ~ f1 에 맞춘다. whole 이 있으면 모두 whole 번 가운데 first 번째부터다 (나눠 부른 방식이 달라도 f 가 비트까지 같다) */
extern "C" __global__ void anneal(Setup s, Chain *chains, real *maps, size_t each, int steps, float f0, float f1, int first, int whole)
{
    __shared__ Work w;
    Chain *c = chains + blockIdx.x;
    real *m = maps + each * blockIdx.x;
    if (!c->ready) begin(&s, c, m, &w);
    u64 r = c->seed;
    BAR();
    for (int i = 0; i < steps; i++) trial(&s, c, m, &w, &r, whole ? (float)(first + i) / whole : f0 + (f1 - f0) * i / steps);
    LANE(0) c->seed = r;
}
#else
size_t sizes(int k) { return k == 0 ? sizeof(Setup) : k == 1 ? sizeof(Chain) : k == 2 ? (size_t)2 * MAXN * (CASES + 1) * SIZE : k == 3 ? S : sizeof(Work); }      /* route_fast.py 가 자리를 맞게 잡았는지 확인한다 */

#ifdef TEAM
int team_order, team_bad;                                              /* 스레드를 도는 순서 (0 앞에서부터, 1 뒤에서부터, 2 번갈아), 일부 스레드만 BAR 에서 기다린 적이 있으면 1 (GPU 라면 멈춘다) */
static struct { const Setup *s; Chain *c; real *maps; Work *w; int steps, done[NT]; } team;
static void lane(void)
{
    if (!team.c->ready) begin(team.s, team.c, team.maps, team.w);
    u64 r = team.c->seed;
    BAR();
    for (int i = 0; i < team.steps; i++) trial(team.s, team.c, team.maps, team.w, &r, (real)i / team.steps);
    LANE(0) team.c->seed = r;
    team.done[TID] = 1;
}
void anneal(const Setup *s, Chain *c, real *maps, int steps, double seconds, const volatile int *stop)
{
    const size_t room = 1 << 18;
    char *stack = malloc(room * NT);
    (void)seconds; (void)stop;
    memset(&team, 0, sizeof team);
    team.s = s, team.c = c, team.maps = maps, team.steps = steps, team.w = malloc(sizeof(Work)), team_bad = 0;
    memset(team.w, 0x4b, sizeof(Work));                                /* GPU 의 공유 메모리처럼 아무 값이나 들어 있게 (실수로 1.3e7) */
    for (int i = 0; i < NT; i++) {
        getcontext(&team_lane[i]);
        team_lane[i].uc_stack.ss_sp = stack + room * i, team_lane[i].uc_stack.ss_size = room, team_lane[i].uc_link = &team_main;
        makecontext(&team_lane[i], lane, 0);
    }
    for (int turn = 0, over = 0; !over && !team_bad; turn++) {
        for (int k = 0; k < NT; k++) {
            int i = team_order == 1 || (team_order == 2 && turn % 2) ? NT - 1 - k : k;
            TID = i;
            swapcontext(&team_main, &team_lane[i]);
            over += team.done[i];
        }
        team_bad = over && over != NT;
    }
    free(team.w);
    free(stack);
}
#else
static double clock_s(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec * 1e-9; }

/* 담금질 하나를 steps 번 (0 이면 seconds 초 동안) 한다. stop 이 1 이 되면 멈춘다 */
void anneal(const Setup *s, Chain *c, real *maps, int steps, double seconds, const volatile int *stop)
{
    Work *w = malloc(sizeof(Work));
    double t0 = clock_s(), f = 0;
    if (!c->ready) begin(s, c, maps, w);
    for (int i = 0; !*stop; i++) {
        f = steps ? (double)i / steps : seconds > 0 ? (clock_s() - t0) / seconds : 1;
        if (f >= 1) break;
        trial(s, c, maps, w, &c->seed, (real)f);
    }
    free(w);
}

/* 시험과 다른 계산에서 하나씩 부르는 것 */
void one_push(const Setup *s, const real *old, const real *act, int e, real *out)
{
    real a[8];
    Work *w = malloc(sizeof(Work));
    memcpy(a, act, sizeof a);
    limit(a, s);
    push(out, old, a, s, e < 0 ? &s->sand : &s->cases[e], w);
    free(w);
}
real one_sweep(const Setup *s, real *z, const real *act)
{
    real a[8];
    Work *w = malloc(sizeof(Work));
    memcpy(a, act, sizeof a);
    limit(a, s);
    real x = sweep(z, a, s, &s->sand, w, 1);
    free(w);
    return x;
}
real one_rate(const Setup *s, const real *z) { Work *w = malloc(sizeof(Work)); real x = rate(z, s, w); free(w); return x; }
real one_spill(const Setup *s, const real *z) { return spilled(z, s, 0); }
void one_lift(const Setup *s, const real *z, real *a) { Work *w = malloc(sizeof(Work)); lift(z, a, s, w); free(w); }
int one_allowed(const Setup *s, const real *a, int first) { return allowed(a, s, first); }
#endif
#endif
