// 화면용 계산이 파이썬 시뮬레이션과 같은지 확인한다
const fs = require('fs'), V = process.env.V; eval(fs.readFileSync(V + '/sim.js', 'utf8') + ';Object.assign(globalThis,{sweep,relax,passRate})');
let bad = 0;
for (const r of JSON.parse(fs.readFileSync(V + '/runs.json'))) {
  const t = performance.now(); let z = Float64Array.from(r.z, x => x / 100), dp = 0, dq = 0;
  r.acts.forEach((a, i) => { const b = a.slice(); b[5] -= 14; b[6] -= 14; const o = sweep(z, b); z = relax(o.z); dp = Math.max(dp, Math.abs(passRate(z) - r.ok[i + 1])); dq = Math.max(dq, Math.abs(o.peak - r.push[i])); });
  const ref = JSON.parse(fs.readFileSync(`${V}/final_${r.mode}_${r.seed}.json`)); let s = 0, m = 0;
  ref.forEach((x, k) => { const e = Math.abs(x - 14 - z[k]); s += e * e; m = Math.max(m, e); });
  const rms = Math.sqrt(s / ref.length), ok = rms < 0.05 && dp < 0.005; if (!ok) bad++;
  console.log(r.name, ok ? '일치' : '불일치', '| 마지막 지형 차이 rms', rms.toFixed(4), '최대', m.toFixed(3), 'mm | 합격 칸 차이 최대', (dp * 100).toFixed(2), '%p | 민 양 차이 최대', dq.toFixed(3), 'mL |', (performance.now() - t).toFixed(0), 'ms');
}
process.exit(bad ? 1 : 0);
