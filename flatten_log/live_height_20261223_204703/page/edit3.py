"""page.html 을 벽까지 넣은 계산에 맞춘다: 장면 형식, 벽 위 자갈, 폭 방향 단면, 설명 문장."""
import os
H = os.path.dirname(os.path.abspath(__file__)); s = open(H + '/old_20261223_2058/page.html').read()
def r(a, b, n=1):
    global s
    assert s.count(a) == n, (s.count(a), a[:90]); s = s.replace(a, b)
# 장면 읽기: 벽 윗면까지 168 x 56칸
r("// 장면은 앞 장면과의 차이로 압축해 두었다. 한 칸 = (높이 + 15 mm) x 8\n", "// 장면은 앞 장면과의 차이로 압축해 두었다. 벽 윗면까지 168 x 56칸. 인도 안 = (높이 + 15 mm) x 5, 벽 위 = 얹힌 두께 x 25\n")
r("const raw = Uint8Array.from(atob(run.frames), c => c.charCodeAt(0)), N = NU * NV;", "const raw = Uint8Array.from(atob(run.frames), c => c.charCodeAt(0)), N = MU * MV;")
r("  const at = i => Float32Array.from(b.subarray(i * N, i * N + N), x => x / 8 - 15);\n", """  const at = i => { const f = b.subarray(i * N, i * N + N), z = new Float32Array(NU * NV); for (let i = 0; i < NU; i++) for (let j = 0; j < NV; j++) z[i * NV + j] = f[(i + RIM) * MV + j + RIM] / 5 - 15; return { z, rim: Float32Array.from(RIMS, c => f[c] / 25) }; };\n""")
r("for (const l of run.load) { run.film.push(l.map(() => at(p++))); run.maps.push(at(p++)); }", "for (const n of run.shots) { run.film.push(Array.from({ length: n }, () => at(p++))); run.maps.push(at(p++)); }")
r("const mix = (a, b, m) => m <= 0 ? a : m >= 1 ? b : a.map((x, i) => x + m * (b[i] - x));", "const mix = (a, b, m) => m <= 0 ? a : m >= 1 ? b : { z: a.z.map((x, i) => x + m * (b.z[i] - x)), rim: a.rim.map((x, i) => x + m * (b.rim[i] - x)) };")
r("ZX = 3, NU = 152, NV = 40;", "ZX = 3, NU = 152, NV = 40, RIM = 8, MU = NU + 2 * RIM, MV = NV + 2 * RIM;\nconst RIMS = Array.from({ length: MU * MV }, (_, c) => c).filter(c => { const i = Math.floor(c / MV), j = c % MV; return i < RIM || i >= MU - RIM || j < RIM || j >= MV - RIM; });      // 벽 윗면 칸")
r("return { i: 0, z: maps[0], p, f: 0, load: 0, ok: run.ok[0] };", "return { i: 0, ...maps[0], p, f: 0, ok: run.ok[0] };")
r("return { i: s.i, z: mix(film[k], film[k + 1], g - k), p: pose(a, x), f: x, load: run.load[s.i][Math.round(g)], on: true };", "return { i: s.i, ...mix(film[k], film[k + 1], g - k), p: pose(a, x), f: x };")
r("const p = pose(a, 1), next = run.a[s.i + 1], m = smooth(x / 0.25), z = mix(film.at(-1), maps[s.i + 1], m);", "const p = pose(a, 1), next = run.a[s.i + 1], m = smooth(x / 0.25), now = mix(film.at(-1), maps[s.i + 1], m);")
r("return { i: s.i, z, p, f: 1, load: 0, gone:", "return { i: s.i, ...now, p, f: 1, gone:")
r("plan(c, maps[i], i && run.a[i - 1], 1)", "plan(c, maps[i].z, i && run.a[i - 1], 1)")
# 3차원 그림에 벽 위 자갈
r("    if (!s.gone) {\n      const p = s.p, tu", "    const lying = []; RIMS.forEach((c, k) => { if (s.rim[k] > 0.15) { const i = Math.floor(c / MV) - RIM, j = c % MV - RIM, h = wallTop(i, j), q = e => rect(i * 2, i * 2 + 2, j * 2, j * 2 + 2, h + e); lying.push(...box(q(0), q(s.rim[k]))); } }); tris(lying, [...rgb(pal.grav), 1]);\n    if (!s.gone) {\n      const p = s.p, tu")
r("// 3차원 그림\nconst cv", """const wallTop = (i, j) => Math.max(j < 0 ? WALL.outer : j >= NV ? WALL.road : -99, i < 0 ? WALL.robot : i >= NU ? WALL.far : -99);
const onWall = s => s.rim.reduce((a, x) => a + x, 0) * 4 / 1000;                       // 벽 위 자갈 mL
// 폭 방향 단면. 가로와 세로의 비율이 같다
function side(s) {
  const cv = $('side'), w = cv.clientWidth, k = w / 112, h = Math.round(k * 33), r = Math.min(devicePixelRatio || 1, 2), c = cv.getContext('2d'); if (!w) return;
  if (cv.width !== Math.round(w * r) || cv.height !== Math.round(h * r)) { cv.width = Math.round(w * r); cv.height = Math.round(h * r); cv.style.height = h + 'px'; }
  c.setTransform(r, 0, 0, r, 0, 0); c.clearRect(0, 0, w, h);
  const p = s.p, a = run.a[s.i], yaw = ((p.yaw + 90) % 180 + 180) % 180 - 90, flat = Math.abs(yaw) < 45, i = Math.floor(clamp(p.u + (flat ? Math.sign(a[2] - a[0]) * 5 : 0), 1, 303) / 2);
  const X = v => (v + 16) * k, Y = z => h - (z + 8) * k, css = n => `rgb(${pal[n]})`, row = Array.from({ length: NV }, (_, j) => s.z[i * NV + j]);
  c.fillStyle = css('grav'); c.beginPath(); c.moveTo(X(0), h); row.forEach((z, j) => { if (!j) c.lineTo(X(0), Y(z)); c.lineTo(X(j * 2 + 1), Y(z)); if (j === NV - 1) c.lineTo(X(80), Y(z)); }); c.lineTo(X(80), h); c.closePath(); c.fill();
  RIMS.forEach((q, n) => { if (Math.floor(q / MV) - RIM === i && s.rim[n] > 0.1) { const j = q % MV - RIM, t = wallTop(i, j); c.fillRect(X(j * 2), Y(t + s.rim[n]), 2 * k + 0.5, s.rim[n] * k); } });
  c.fillStyle = css('wall'); c.fillRect(X(-16), Y(WALL.outer), 16 * k, h); c.fillRect(X(80), Y(WALL.road), 16 * k, h);
  c.strokeStyle = css('ink'); c.lineWidth = 1; c.setLineDash([6, 4]); c.beginPath(); c.moveTo(X(-16), Y(WALL.outer)); c.lineTo(X(96), Y(WALL.road)); c.stroke(); c.setLineDash([]);
  if (!s.gone) { const t = rad(yaw), half = flat ? 37.5 * Math.cos(t) : Math.min(2.5 / Math.sin(Math.abs(t)), 6), z = p.h + p.lift, m = flat ? Math.tan(rad(p.tilt)) * half : 0; c.fillStyle = css('ink'); c.globalAlpha = flat ? 0.55 : 1; c.beginPath(); c.moveTo(X(p.v - half), Y(z - m)); c.lineTo(X(p.v + half), Y(z + m)); c.lineTo(X(p.v + half), Y(z + m + (flat ? 2 : 14))); c.lineTo(X(p.v - half), Y(z - m + (flat ? 2 : 14))); c.closePath(); c.fill(); c.globalAlpha = 1; }
  const high = Math.max(...row) - Math.min(WALL.outer, WALL.road);
  $('sidetext').textContent = high > 0.3 ? `벽보다 ${high.toFixed(1)} mm 높은 자갈이 안쪽에 있습니다.` : '이 자리의 자갈은 벽보다 낮습니다.';
}

// 3차원 그림
const cv""")
r("  draw3(s); plan($('top'), s.z, a, s.f, s.gone ? null : s.p);\n", "  draw3(s); side(s); plan($('top'), s.z, a, s.f, s.gone ? null : s.p);\n")
r("; $('i4').textContent = s.on ? `${s.load.toFixed(1)} mL` : '없음';\n", "; $('i4').textContent = `${onWall(s).toFixed(1)} mL`; $('i5').textContent = `${run.lost[s.after ? s.i + 1 : s.i].toFixed(1)} mL`;\n")
r("  $('i5').textContent = m > 0.3 ? `${name} 벽보다 ${m.toFixed(1)} mm 높음` : '벽보다 낮음'; $('i5').className = m > 0.3 ? 'over' : '';\n", "")
r(", w = words(a), [m, name] = over(s.z);", ", w = words(a);")
i, j = s.index("function over(z) {"), s.index("function paint() {"); s = s[:i] + s[j:]
r("<small${run.spill[i] > 0.1 ? ' class=\"over\"' : ''}>${run.spill[i] > 0.1 ? `벽 넘침 ${run.spill[i].toFixed(1)} mL` : ''}</small>", "<small>${run.rim[i + 1] > 0.05 ? `벽 위 자갈 ${run.rim[i + 1].toFixed(1)} mL` : ''}</small>")
r("<th>민 자갈</th><th>합격 칸</th>", "<th>민 자갈</th><th>벽 위 자갈</th><th>합격 칸</th>")
r("<td>${run.push[i].toFixed(1)} mL</td>", "<td>${run.push[i].toFixed(1)} mL</td><td>${run.rim[i + 1].toFixed(1)} mL</td>")
r("<dt>밀고 있는 자갈</dt>", "<dt>벽 위에 얹힌 자갈</dt>"); r("<dt>벽과 비교</dt>", "<dt>밖으로 떨어진 자갈</dt>")
r('<div class="plan"><div class="mid">도로 쪽</div>', '<div class="plan"><p class="cap"><b>날 바로 앞을 폭 방향으로 자른 모습</b> <span id="sidetext"></span></p><canvas id="side" role="img" aria-label="인도를 폭 방향으로 자른 단면. 양쪽 회색이 벽, 점선이 벽 높이"></canvas><div class="edge half"><span>바깥쪽 벽</span><span>점선: 벽 높이</span><span>도로 쪽 벽</span></div></div>\n<div class="plan"><p class="cap"><b>위에서 본 높이</b></p><div class="mid">도로 쪽</div>')
r(".plan canvas,.shot canvas{", ".cap{margin:0 0 6px;font-size:14px;max-width:none}.cap span{color:var(--sub)}#side{display:block;width:100%;max-width:700px}.half{max-width:700px}#top,.shot canvas{")
r("${p >= 0.95 ? '합격' : '불합격'}", "${r.flat ? '합격' : '불합격'}")
r('<h2>자갈을 이렇게 밀면 평평해집니다</h2>\n', '<h2>자갈을 이렇게 밀면 평평해집니다</h2>\n<p>합격 기준(임시): 칸의 95%가 목표 ±1.5 mm 안이고, 블록 폭 24 mm로 평균 내도 모든 자리가 ±1.5 mm 안이어야 합니다.</p>\n')
i, j = s.index('<section class="band wide"><h2>아직'), s.index('<details><summary>이 지형의 쓸기'); s = s[:i] + '<section class="band wide">/*WALLTEXT*/\n' + s[j:]
open(H + '/page.html', 'w').write(s); print(len(s))
