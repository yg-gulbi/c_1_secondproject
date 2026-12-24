// 화면에 넣은 계산이 파이썬 결과와 같은지, 한 장면을 그리는 데 얼마나 걸리는지
const fs = require('fs'); eval(fs.readFileSync('sim.js', 'utf8') + ';Object.assign(globalThis,{sweep,relax,passRate})');
JSON.parse(fs.readFileSync('runs.json')).forEach((r, k) => {
  const last = JSON.parse(fs.readFileSync(['final_full.json', 'final_straight.json'][k])); let z = Float64Array.from(r.z, x => x / 100), t = [], dp = 0, dq = 0;
  r.acts.forEach((b, i) => { const a = b.map((x, j) => j === 5 || j === 6 ? x - r.target : x);
    for (const x of [0.1, 0.3, 0.5, 0.7, 0.9, 1]) { const s = performance.now(), o = sweep(z, a, x); relax(o.z, [a[0] + x * (a[2] - a[0]), a[1] + x * (a[3] - a[1]), a[4]], 200, 0.03); t.push(performance.now() - s); }
    const o = sweep(z, a); dq = Math.max(dq, Math.abs(o.peak - r.push[i])); z = relax(o.z); dp = Math.max(dp, Math.abs(passRate(z) - r.ok[i + 1])); });
  const e = z.map((x, i) => x - last[i]); t.sort((p, q) => p - q);
  console.log(r.name, '| 마지막 지형 차이 rms', Math.sqrt(e.reduce((s, x) => s + x * x, 0) / e.length).toFixed(4), 'mm | 합격 칸 차이', (dp * 100).toFixed(2), '%p | 민 양 차이', dq.toFixed(3), 'mL | 장면 계산 중앙', t[t.length >> 1].toFixed(0), '최대', t.at(-1).toFixed(0), 'ms');
});
