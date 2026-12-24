// 쓸기마다 4 mm 간격 장면을 미리 계산한다. node gen.js <지형> <쓸기>  → frames_<지형>_<쓸기>.bin
const fs = require('fs'); eval(fs.readFileSync('sim.js', 'utf8') + ';Object.assign(globalThis,{sweep,relax,passRate})');
const [k, i] = process.argv.slice(2).map(Number), r = JSON.parse(fs.readFileSync('runs.json'))[k], rel = b => b.map((x, j) => j === 5 || j === 6 ? x - r.target : x);
let z = Float64Array.from(r.z, x => x / 100); for (let s = 0; s < i; s++) z = relax(sweep(z, rel(r.acts[s])).z);
const q = m => Uint8Array.from(m, h => Math.max(0, Math.min(255, Math.round((h + 15) * 8)))), out = [q(z)], load = [];
if (i < r.acts.length) { const a = rel(r.acts[i]), n = Math.max(12, Math.ceil(Math.hypot(a[2] - a[0], a[3] - a[1]) / 4)) + 1;
  for (let f = 0; f < n; f++) { const x = f / (n - 1), o = sweep(z, a, x); out.push(q(relax(o.z, [a[0] + x * (a[2] - a[0]), a[1] + x * (a[3] - a[1]), a[4]], 200, 0.03))); load.push(+o.load.toFixed(1)); } }
fs.writeFileSync(`frames_${k}_${i}.bin`, Buffer.concat(out)); fs.writeFileSync(`frames_${k}_${i}.json`, JSON.stringify(load));
