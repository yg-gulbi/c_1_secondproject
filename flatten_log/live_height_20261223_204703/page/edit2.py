"""화면에서 시뮬레이션 계산을 빼고 미리 계산한 장면을 재생한다."""
s = open('page.html').read()
def r(a, b, n=1):
    global s
    assert s.count(a) == n, (s.count(a), a[:90]); s = s.replace(a, b)
r('<script>/*SIM*/</script>\n', '')
r("ZX = 3;", "ZX = 3, NU = 152, NV = 40;\nconst clamp = (x, a, b) => Math.min(Math.max(x, a), b), rad = d => d * Math.PI / 180;\nconst passRate = z => { let n = 0; for (let i = 1; i < NU - 1; i++) for (let j = 1; j < NV - 1; j++) n += Math.abs(z[i * NV + j]) <= 1.5; return n / ((NU - 2) * (NV - 2)); };")
i = s.index("  if (!run.maps) {"); j = s.index("  maps = run.maps; segs =")
s = s[:i] + s[j:]
r("function load(k) {", """// 장면은 앞 장면과의 차이로 압축해 두었다. 한 칸 = (높이 + 15 mm) x 8
async function unpack(run) {
  const raw = Uint8Array.from(atob(run.frames), c => c.charCodeAt(0)), N = NU * NV;
  const b = new Uint8Array(await new Response(new Blob([raw]).stream().pipeThrough(new DecompressionStream('deflate'))).arrayBuffer());
  for (let i = N; i < b.length; i++) b[i] += b[i - N];
  const at = i => Float32Array.from(b.subarray(i * N, i * N + N), x => x / 8 - 15);
  let p = 0; run.a = run.acts.map(a => a.map((x, i) => i === 5 || i === 6 ? x - run.target : x)); run.maps = [at(p++)]; run.film = [];
  for (const l of run.load) { run.film.push(l.map(() => at(p++))); run.maps.push(at(p++)); }
}
const mix = (a, b, m) => m <= 0 ? a : m >= 1 ? b : a.map((x, i) => x + m * (b[i] - x));
function load(k) {""")
i = s.index("  if (s.type === 'push') {"); j = s.index("  p.lift = 26 * smooth(x / 0.3);")
s = s[:i] + """  const film = run.film[s.i], g = x * (film.length - 1), k = Math.min(Math.floor(g), film.length - 2);
  if (s.type === 'push') return { i: s.i, z: mix(film[k], film[k + 1], g - k), p: pose(a, x), f: x, load: run.load[s.i][Math.round(g)], on: true };
  const p = pose(a, 1), next = run.a[s.i + 1], m = smooth(x / 0.25), z = mix(film.at(-1), maps[s.i + 1], m);
""" + s[j:]
r("if (s.type === 'in') { const p = pose(run.a[0], 0); p.lift = 26 * (1 - smooth(x)); return { i: 0, z: maps[0], p, f: 0, load: 0 }; }", "if (s.type === 'in') { const p = pose(run.a[0], 0); p.lift = 26 * (1 - smooth(x)); return { i: 0, z: maps[0], p, f: 0, load: 0, ok: run.ok[0] }; }")
r("return { i: s.i, z, p, f: 1, load: 0, gone: !next && x > 0.98, after: true };", "return { i: s.i, z, p, f: 1, load: 0, gone: !next && x > 0.98, after: true, ok: m >= 1 ? run.ok[s.i + 1] : undefined };")
r("pc(passRate(s.z)).toFixed(0)", "pc(s.ok ?? passRate(s.z)).toFixed(0)")
r("밀고 있는 모래", "밀고 있는 자갈"); r("<th>민 모래</th>", "<th>민 자갈</th>")
r("colors(); cut(); load(0); document.fonts?.ready.then(cut);\nlet last = performance.now();", "colors(); cut(); document.fonts?.ready.then(cut);\nlet last;")
r("requestAnimationFrame(tick);\n}</script>", "Promise.all(runs.map(unpack)).then(() => { load(0); last = performance.now(); requestAnimationFrame(tick); });\n}</script>")
r("ro = new ResizeObserver(() => { cut(); thumbs(); shown = null; });", "ro = new ResizeObserver(() => { cut(); if (maps) { thumbs(); shown = null; } });")
r("const theme = () => { colors(); cut(); thumbs(); shown = null; };", "const theme = () => { colors(); cut(); if (maps) thumbs(); shown = null; };")
r("3.2~6.0 mL가 벽을 넘었습니다. 위의 ‘모든 방향’은 그중 적게 넘친 계획(3.3 mL)입니다.", "3.2~6.0 mL가 벽을 넘었습니다. 위의 ‘모든 방향’은 그중 가장 적게 넘친 계획(3.2 mL)입니다.")
open('page.html', 'w').write(s)
b = open('build.py').read(); a = "    assert page.count(k) == 1, k; page = page.replace(k, v)\n"
i = b.index("im = cv2.imread"); b = b[:i] + """import zlib
for k, r in enumerate(runs):
    f = [np.fromfile(f'frames_{k}_{i}.bin', np.uint8).reshape(-1, 6080) for i in range(len(r['acts']) + 1)]; r['load'] = [json.load(open(f'frames_{k}_{i}.json')) for i in range(len(r['acts']))]
    x = np.concatenate(f); assert len(x) == 1 + sum(len(l) + 1 for l in r['load']); z = zlib.compress(np.diff(x, axis=0, prepend=np.zeros((1, 6080), np.uint8)).tobytes(), 9); r['frames'] = base64.b64encode(z).decode(); print(r['name'], len(x), '장면', len(z), 'bytes')
json.dump(runs, open('page_runs.json', 'w'), ensure_ascii=False, separators=(',', ':'))
""" + b[i:]
b = b.replace("open('runs.json').read()), ('/*SIM*/', '\\n' + open('sim.js').read()), ", "open('page_runs.json').read()), "); assert '/*SIM*/' not in b; open('build.py', 'w').write(b)
