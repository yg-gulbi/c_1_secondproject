// sand_sim.py 의 sweep, relax 를 그대로 옮긴 계산. 칸 2 mm, 지형 152 x 40, 높이는 목표(14)를 뺀 값.
const NU = 152, NV = 40, CELL = 2, STEP = 1.25, BLADE = 75, THICK = 5, TAN = Math.tan(32 * Math.PI / 180), SLIP = 0.5, SPREAD = 0.8;
const rad = d => d * Math.PI / 180, clamp = (x, a, b) => Math.min(b, Math.max(a, x));

// 쓸기 a 를 전체의 part(0~1)만큼 진행한 지형. a = [시작u, 시작v, 끝u, 끝v, yaw, 시작높이, 끝높이, tilt] (높이는 목표 기준)
function sweep(z0, a, part = 1) {
  const z = Float64Array.from(z0), y = rad(a[4]), alongV = Math.abs(Math.cos(y)) >= Math.abs(Math.sin(y));
  const R = alongV ? NU : NV, W = alongV ? NV : NU, at = alongV ? (r, c) => r * NV + c : (r, c) => c * NV + r;
  const [s0, s1, e0, e1] = alongV ? [a[0], a[1], a[2], a[3]] : [a[1], a[0], a[3], a[2]];
  let tr = alongV ? Math.sin(y) : Math.cos(y), tc = alongV ? Math.cos(y) : Math.sin(y), slope = Math.tan(rad(a[7]));
  if (tc < 0) { tr = -tr; tc = -tc; slope = -slope; }
  const m0 = e0 - s0, m1 = e1 - s1, dist = Math.hypot(m0, m1), d0 = m0 / Math.max(dist, 1e-9), d1 = m1 / Math.max(dist, 1e-9);
  let n0 = tc, n1 = -tr, push = n0 * d0 + n1 * d1;
  if (push < 0) { n0 = -n0; n1 = -n1; push = -push; }
  const side = (SLIP * push * n1 + (1 - SLIP) * d1) * STEP / CELL, vari = 2 * SPREAD * STEP * tc * tc / CELL ** 2 + side * side;
  const right = Math.max(vari + side, 0) / 2, left = Math.max(vari - side, 0) / 2;
  const steps = Math.ceil(dist / STEP), last = Math.round(steps * part), row = new Int32Array(W);
  let carry = new Float64Array(W), peak = 0;
  for (let k = 0; k <= last; k++) {
    const f = k / Math.max(steps, 1), q = new Float64Array(W), h0 = a[5] + f * (a[6] - a[5]);
    let sum = 0;
    for (let j = 0; j < W; j++) {
      const s = ((j + 0.5) * CELL - s1 - f * m1) / tc, i = clamp(Math.floor((s0 + f * m0 + s * tr) / CELL), 0, R - 1), c = at(i, j);
      const old = z[c], total = old + carry[j], cov = clamp((BLADE / 2 - Math.abs(s)) * tc / CELL + 0.5, 0, 1);
      const rest = cov > 0 ? cov * Math.min(total, h0 + s * slope) + (1 - cov) * old : total;
      z[c] = rest; row[j] = i; q[j] = total - rest; sum += q[j];
    }
    peak = Math.max(peak, sum);
    const next = new Float64Array(W);
    for (let j = 0; j < W; j++) {
      const x = j < W - 1 ? q[j] * right : 0, l = j > 0 ? q[j] * left : 0;
      next[j] += q[j] - x - l;
      if (x) next[j + 1] += x;
      if (l) next[j - 1] += l;
    }
    carry = next;
  }
  // 날 앞에 남은 모래를 안식각 쐐기로 놓는다
  for (let j = 0; j < W; j++) {
    const v = Math.max(carry[j], 0);
    if (!v) continue;
    const top = Math.sqrt(2 * v * CELL * tc * TAN), w = [];
    let sum = 0;
    for (let k = 1; k <= 25; k++) { const x = Math.max(top - k * CELL * TAN, 0) + (k === 1 ? 1e-9 : 0); w.push(x); sum += x; }
    for (let k = 1; k <= 25; k++) {
      const g = w[k - 1] * v / sum;
      if (!g) continue;
      const x = row[j] + k * n0, y1 = j + k * n1, fx = Math.floor(x), fy = Math.floor(y1);
      for (const i of [0, 1]) for (const l of [0, 1])
        z[at(clamp(fx + i, 0, R - 1), clamp(fy + l, 0, W - 1))] += g * (1 - Math.abs(x - fx - i)) * (1 - Math.abs(y1 - fy - l));
    }
  }
  const load = carry.reduce((x, y) => x + y, 0);
  return { z, peak: peak * CELL * CELL / 1000, load: load * CELL * CELL / 1000 };
}

// 안식각보다 가파른 곳을 무너뜨린다. pose = [u, v, yaw] 를 주면 그 자리의 날을 모래가 넘지 못하는 벽으로 본다.
function relax(z0, pose, iters = 300, tol = 0.01) {
  const z = Float64Array.from(z0), lim = TAN * CELL, N = NU * NV;
  let block = null;
  if (pose) {
    const c = Math.cos(rad(pose[2])), s = Math.sin(rad(pose[2])), front = new Uint8Array(N), near = new Uint8Array(N);
    for (let i = 0; i < NU; i++) for (let j = 0; j < NV; j++) {
      const u = (i + 0.5) * CELL - pose[0], v = (j + 0.5) * CELL - pose[1];
      front[i * NV + j] = u * c - v * s > 0; near[i * NV + j] = Math.abs(u * s + v * c) <= BLADE / 2 + 1;
    }
    block = (p, q) => front[p] !== front[q] && (near[p] || near[q]);
  }
  const pairs = [[], []];
  for (let i = 0; i < NU; i++) for (let j = 0; j < NV; j++) {
    const p = i * NV + j;
    if (i < NU - 1 && !(block && block(p, p + NV))) pairs[0].push(p);
    if (j < NV - 1 && !(block && block(p, p + 1))) pairs[1].push(p);
  }
  const list = pairs.map(x => Int32Array.from(x)), flow = new Float64Array(N);
  for (let t = 0; t < iters; t++) {
    let worst = 0;
    for (const ax of [0, 1]) {
      const l = list[ax], o = ax ? 1 : NV;
      for (let k = 0; k < l.length; k++) {
        const d = z[l[k] + o] - z[l[k]], x = Math.abs(d) - lim;
        flow[k] = x > 0 ? (d > 0 ? x : -x) / 4 : 0;
        if (x > 4 * worst) worst = x / 4;
      }
      for (let k = 0; k < l.length; k++) if (flow[k]) { z[l[k]] += flow[k]; z[l[k] + o] -= flow[k]; }
    }
    if (worst < tol) break;
  }
  return z;
}

// 벽 옆 한 칸을 뺀 칸 가운데 목표 ±1.5 mm 안인 비율
function passRate(z) {
  let n = 0;
  for (let i = 1; i < NU - 1; i++) for (let j = 1; j < NV - 1; j++) if (Math.abs(z[i * NV + j]) <= 1.5) n++;
  return n / ((NU - 2) * (NV - 2));
}
