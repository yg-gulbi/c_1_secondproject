/* sand_sim._push 를 C 로 옮긴 것 (2026-12-28). fast.py 가 처음 쓸 때 컴파일해서 부른다.
 *
 * 지형마다 쓸기 하나. 계산 순서는 sand_sim._push 와 같고, 결과가 같은지는 test/test_fast.py 에서 본다.
 * 모델을 바꾸면 sand_sim._push 와 여기를 같이 고친다.
 */
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define CELL 2.0
#define STEP 1.25
#define FAR 25

static double clip(double x, double lo, double hi) { return x < lo ? lo : x > hi ? hi : x; }

/* z: [B, R, W] (그 자리에서 바꿈), start, end, t, height: [B, 2], slope, tanm: [B], peak: [B] (mL) */
void push(int B, int R, int W, double *z, const double *start, const double *end, const double *t0, const double *height, const double *slope0,
          const double *tanm, double blade, double slip, double spread, double *peak)
{
    double *carry = malloc(sizeof(double) * W), *q = malloc(sizeof(double) * W), *x = malloc(sizeof(double) * W), *y = malloc(sizeof(double) * W);
    int *row = malloc(sizeof(int) * W);
    for (int b = 0; b < B; b++) {
        double *out = z + (size_t)b * R * W;
        double s0 = start[2 * b], s1 = start[2 * b + 1], m0 = end[2 * b] - s0, m1 = end[2 * b + 1] - s1;
        double dist = sqrt(m0 * m0 + m1 * m1);
        double sign = t0[2 * b + 1] < 0 ? -1.0 : 1.0;
        double t_0 = t0[2 * b] * sign, t_1 = t0[2 * b + 1] * sign, slope = slope0[b] * sign;
        double den = dist > 1e-9 ? dist : 1e-9, d0 = m0 / den, d1 = m1 / den;
        double n0 = t_1, n1 = -t_0, pu = n0 * d0 + n1 * d1;
        if (pu < 0) { n0 = -n0; n1 = -n1; }
        pu = fabs(pu);
        double side = (slip * pu * n1 + (1 - slip) * d1) * STEP / CELL;
        double var = 2 * spread * STEP * t_1 * t_1 / (CELL * CELL) + side * side;
        double right = fmax(var + side, 0) / 2, left = fmax(var - side, 0) / 2;
        int steps = (int)ceil(dist / STEP);
        double h0 = height[2 * b], h1 = height[2 * b + 1], best = 0;
        for (int j = 0; j < W; j++) { carry[j] = 0; row[j] = 0; }
        for (int k = 0; k <= steps; k++) {
            double f = (double)k / (steps > 1 ? steps : 1), sum = 0;
            for (int j = 0; j < W; j++) {
                double pos = (j + 0.5) * CELL;
                double s = (pos - s1 - f * m1) / t_1;
                int i = (int)clip(floor((s0 + f * m0 + s * t_0) / CELL), 0, R - 1);
                double h = h0 + f * (h1 - h0) + s * slope;
                double old = out[(size_t)i * W + j], total = old + carry[j];
                double cov = clip((blade / 2 - fabs(s)) * t_1 / CELL + 0.5, 0, 1);
                double rest = cov > 0 ? cov * fmin(total, h) + (1 - cov) * old : total;
                out[(size_t)i * W + j] = rest;
                row[j] = i;
                q[j] = total - rest;
                sum += q[j];
            }
            if (sum > best) best = sum;
            for (int j = 0; j < W; j++) { x[j] = q[j] * right; y[j] = q[j] * left; }
            x[W - 1] = 0; y[0] = 0;
            for (int j = 0; j < W; j++) carry[j] = q[j] - (x[j] + y[j]) + (j > 0 ? x[j - 1] : 0) + (j < W - 1 ? y[j + 1] : 0);
        }
        /* 날 앞에 남은 모래를 비탈 tanm 의 쐐기로 내려놓는다 */
        double tn = tanm[b];
        for (int j = 0; j < W; j++) {
            double c = fmax(carry[j], 0), top = sqrt(2 * c * CELL * t_1 * tn), w[FAR], ws = 0;
            for (int m = 0; m < FAR; m++) {
                double far = (m + 1) * CELL;
                w[m] = fmax(top - far * tn, 0) + (m == 0 ? 1e-9 : 0);
                ws += w[m];
            }
            for (int m = 0; m < FAR; m++) {
                double far = (m + 1) * CELL, wm = w[m] * (c / ws);
                double xx = row[j] + far * n0 / CELL, yy = j + far * n1 / CELL;
                for (int di = 0; di < 2; di++)
                    for (int dj = 0; dj < 2; dj++) {
                        double x0 = floor(xx) + di, y0 = floor(yy) + dj;
                        double part = wm * (1 - fabs(xx - x0)) * (1 - fabs(yy - y0));
                        int ci = (int)clip(x0, 0, R - 1), cj = (int)clip(y0, 0, W - 1);
                        out[(size_t)ci * W + cj] += part;
                    }
            }
        }
        peak[b] = best * CELL * CELL / 1000;
    }
    free(carry); free(q); free(x); free(y); free(row);
}

/* repair.Score + miss × max(task.worst - stop, 0) (route.Planner.rate). z: [B, R, W], out: [B].
 * todo [R, W], full [R-N+1, W-N+1], side0 [R-RIM+1, W-N+1], side1 [R-N+1, W-RIM+1] 은 0/1.
 * w0..w3: 둘레 평균 두 크기의 위·아래 줄, 왼·오른 칸 번호 [2, R] 또는 [2, W], count: [2, R, W]. */
void rate(int B, int R, int W, const double *z, const unsigned char *todo, const unsigned char *full, const unsigned char *side0, const unsigned char *side1,
          int N, int RIM, double level, double target, double n, double sides, const int *w0, const int *w1, const int *w2, const int *w3, const double *count,
          double stop, double miss, double *out)
{
    int P = W + 1;
    double *S = malloc(sizeof(double) * (R + 1) * P), *Q = malloc(sizeof(double) * (R + 1) * P);
    for (int b = 0; b < B; b++) {
        const double *g = z + (size_t)b * R * W;
        double c = 0;
        for (int j = 0; j <= W; j++) { S[j] = 0; Q[j] = 0; }
        for (int i = 0; i < R; i++) {
            double rs = 0, rq = 0;
            S[(i + 1) * P] = 0; Q[(i + 1) * P] = 0;
            for (int j = 0; j < W; j++) {
                double e = todo[i * W + j] ? g[i * W + j] - level : 0;
                c += e * e;
                rs += e; rq += g[i * W + j] - target;
                S[(i + 1) * P + j + 1] = S[i * P + j + 1] + rs;
                Q[(i + 1) * P + j + 1] = Q[i * P + j + 1] + rq;
            }
        }
        c = sqrt(c / n);
        for (int k = 0; k < 2; k++) {
            const int *a0 = w0 + k * R, *a1 = w1 + k * R, *b0 = w2 + k * W, *b1 = w3 + k * W;
            double s = 0;
            for (int i = 0; i < R; i++)
                for (int j = 0; j < W; j++) {
                    if (!todo[i * W + j]) continue;
                    double v = (S[a0[i] * P + b0[j]] - S[a1[i] * P + b0[j]] - S[a0[i] * P + b1[j]] + S[a1[i] * P + b1[j]]) / count[(size_t)k * R * W + i * W + j];
                    s += v * v;
                }
            c += 3 * sqrt(s / n);
        }
        double worst = 0, side = 0, off = target - level;
        const unsigned char *ok[3] = {full, side0, side1};
        int ha[3] = {N, RIM, N}, hb[3] = {N, N, RIM};
        for (int m = 0; m < 3; m++) {
            int a = ha[m], bb = hb[m], H = R - a + 1, V = W - bb + 1;
            for (int i = 0; i < H; i++)
                for (int j = 0; j < V; j++) {
                    if (!ok[m][i * V + j]) continue;
                    double v = (Q[(i + a) * P + j + bb] - Q[i * P + j + bb] - Q[(i + a) * P + j] + Q[i * P + j]) / (a * bb);
                    if (fabs(v) > worst) worst = fabs(v);
                    if (m) side += (v + off) * (v + off);
                }
        }
        c += 3 * sqrt(side / sides);
        out[b] = c + worst + miss * fmax(worst - stop, 0);
    }
    free(S); free(Q);
}
