"""무작위 지형용 재생 화면을 오늘 찍은 아래쪽 인도용으로 바꾼다."""
s = open('page.html').read()
def r(a, b, n=1):
    global s
    assert s.count(a) == n, (s.count(a), a[:90]); s = s.replace(a, b)
r('<title>스크래퍼 쓸기 재생</title>', '<title>인도 높이와 쓸기</title>')
i = s.index('<meta name="claude:search"'); j = s.index('>', i)
s = s[:i] + '<meta name="claude:search" content="2026년 12월 23일 카메라로 잰 아래쪽 인도 모형의 높이(벽, 블록, 자갈, 바닥 돌기)와, 그 자갈을 스크래퍼로 평평하게 미는 시뮬레이션을 보여 주는 화면. 높이 단면 그림, 3차원 재생, 쓸기 순서별 지도와 합격 비율이 있다. 자갈 목표 높이를 정하거나 평탄화 동작을 확인할 때 쓴다."' + s[j:]
r('header{padding-bottom:0}', 'header.band{padding-bottom:0}')
r('.shot small{display:block;margin:0 2px;font-size:13px;color:var(--sub);min-height:1.5em}', '.shot small{display:block;margin:0 2px;font-size:13px}.shot small:empty{display:none}')
r('.tag{position:absolute;left:0;top:0;font-size:13px;color:var(--sub);white-space:nowrap;pointer-events:none}', '.tag{position:absolute;left:0;top:0;font-size:13px;line-height:1.5;padding:0 6px;border-radius:4px;background:var(--panel);color:var(--ink);white-space:nowrap;pointer-events:none}')
r('.stage{display:grid;grid-template-columns:minmax(0,1fr) 300px;', '.stage{display:grid;grid-template:"view info" auto "view key" 1fr / minmax(0,1fr) 300px;')
r('#info{border-inline-start:1px solid var(--line);padding:18px 20px}', '.view{grid-area:view}#info{grid-area:info;border-inline-start:1px solid var(--line);padding:18px 20px 8px}.key{grid-area:key;border-inline-start:1px solid var(--line);padding:0 20px 16px;font-size:14px}.key p{margin:6px 0 0}.ends{display:flex;justify-content:space-between}')
r('.key{display:flex;flex-wrap:wrap;gap:6px 14px;align-items:center;font-size:14px;margin-top:10px}.bar{flex:1 1 200px;max-width:340px;height:14px;border-radius:3px}', '.bar{height:14px;border-radius:3px}\n.look{display:grid;grid-template-columns:minmax(0,1fr) minmax(0,1.15fr);gap:14px;align-items:start}figure{margin:0;background:var(--panel);border-radius:8px;overflow:hidden}figure img{display:block;width:100%;height:auto}figcaption{padding:10px 16px 12px;font-size:14px;color:var(--sub)}#cut{display:block;width:100%;height:270px}')
r('@media(max-width:860px){.stage{grid-template-columns:minmax(0,1fr)}#info{border-inline-start:0;border-top:1px solid var(--line);', '@media(max-width:860px){.look{grid-template-columns:minmax(0,1fr)}.stage{grid-template:"view" auto "key" auto "info" auto / minmax(0,1fr)}.key{border-inline-start:0;padding:0 16px 14px}#info{border-inline-start:0;border-top:1px solid var(--line);')
r('#runs{display:grid;grid-template-columns:repeat(3,minmax(0,1fr))', '#runs{display:grid;grid-template-columns:repeat(2,minmax(0,1fr))')
i = s.index('<header'); j = s.index('<div id="runs"')
s = s[:i] + '''<header class="band"><h1>아래쪽 인도 높이와 쓸기</h1><p>12월 23일 20시 47분에 카메라로 찍은 실제 자갈입니다. 높이는 잰 값이고, 쓸기는 <b>시뮬레이션</b>입니다. 로봇은 움직이지 않았습니다.</p></header>
<main>
<section class="band"><h2>지금 자갈로는 블록이 벽보다 8 mm 튀어나옵니다</h2>
<div class="look"><figure><img src="/*PHOTO*/" width="810" height="300" alt="위에서 찍은 아래쪽 인도. 가운데 자갈을 양옆으로 치워 초록 돌기가 보인다."><figcaption>가운데 자갈을 양옆으로 치워 바닥 돌기가 보입니다. 양 끝은 블록이 놓여 있던 면 그대로입니다.</figcaption></figure>
<figure><canvas id="cut" role="img" aria-label="인도를 길이 방향으로 자른 단면. 블록 윗면 38.4, 벽 윗면 30.3, 자갈을 평평하게 편 높이 22.5, 바닥 돌기 윗면 약 16 mm"></canvas><figcaption>길이 방향으로 자른 모습(폭 평균, 높이는 크게 키워 그림). 숫자는 로봇 바닥에서 잰 mm이며, 책상은 10.4입니다. 돌기 윗면은 벽돌 규격으로 계산했습니다.</figcaption></figure></div></section>
<section class="band" style="padding-top:0"><h2>자갈을 이렇게 밀면 평평해집니다</h2>
''' + s[j:]
r('<div class="stage">\n<div>\n', '<div class="stage">\n<div class="view">\n')
r('<div class="mid">바깥 벽</div><canvas id="top"', '<div class="mid">도로 쪽</div><canvas id="top"')
i = s.index('<div class="edge"><span>로봇 쪽</span>'); j = s.index('<aside id="info">')
s = s[:i] + '''<div class="edge"><span>로봇 쪽</span><span>바깥쪽</span><span>먼 쪽</span></div></div>
</div>
<div class="key"><div class="bar" id="bar"></div><div class="ends"><span>6 mm 이상 낮음</span><span>6 mm 이상 높음</span></div><p>가운데 회색이 합격(목표 ±1.5 mm)입니다.</p><output id="probe">지도를 가리키면 그 자리의 높이가 나옵니다. 위 그림은 끌어서 돌릴 수 있고, 높이를 3배로 키워 그렸습니다.</output></div>
''' + s[j:]
i = s.index('</main>'); j = s.index('<section class="band wide">')
s = s[:i] + '</section>\n<section class="band" style="padding-top:0"><h2>쓸기 순서</h2><div id="shots"></div></section>\n' + s[j:]
i = s.index('<section class="band wide">'); j = s.index('<details>')
s = s[:i] + '''<section class="band wide"><h2>아직 자갈이 벽을 조금 넘습니다</h2>
<p>치워 둔 자갈이 이미 벽 높이까지 쌓여 있습니다. 24가지 방법으로 계산해도 모두 3.2~6.0 mL가 벽을 넘었습니다. 위의 ‘모든 방향’은 그중 적게 넘친 계획(3.3 mL)입니다.</p>
<p>시뮬레이션은 넘친 자갈을 빼지 않고 계산했습니다. 벽을 넘지 않는 쓸기만 고르도록 고친 뒤 다시 확인해야 합니다.</p>
''' + s[j:]
r('</table></div></details></section>\n', '</table></div></details></section>\n</main>\n')
# 계산 쪽
r("const WALL = { robot: 6.6, far: 8.3, road: 7.4, outer: 24.6 };                    // 목표보다 높은 정도 (mm)", "const WALL = { robot: 29.9, far: 31.7, outer: 30.1, road: 30.4 }, GOAL = runs[0].target;      // BASE 높이 (mm)\nfor (const k in WALL) WALL[k] -= GOAL;")
r("V = dv > 0 ? '바깥 벽 쪽' : '도로 쪽'", "V = dv > 0 ? '도로 쪽' : '바깥쪽'")
r("blade: t < 4 ? '폭 방향으로 똑바로' : t > 78 ? '길이 방향으로 돌림' : `${t}° 비스듬히` };", "blade: t < 4 ? '폭 방향과 나란히' : t > 86 ? '길이 방향과 나란히' : `폭 방향에서 ${t}° 돌림` };")
r("i === 5 || i === 6 ? x - 14 : x", "i === 5 || i === 6 ? x - run.target : x")
r("antialias: true })", "antialias: true, alpha: false })")
r("const rect = (u0, u1, v0, v1, h) =>", "const rect = (u0, u1, v0, v1, h) =>")
r("BASE = -12;", "BASE = -15;")
i = s.index("  const walls = [["); j = s.index("  const wallTris =")
s = s[:i] + "  const walls = [[-32, 320, 80, 96, WALL.road, 0, -1], [-32, 0, 0, 80, WALL.robot, -1, 0], [304, 320, 0, 80, WALL.far, 1, 0], [-32, 320, -16, 0, WALL.outer, 0, 1]].map(([a, b, c, d, h, x, z]) => [rect(a, b, c, d, BASE), rect(a, b, c, d, h), x, z]);\n" + s[j:]
r("road = quad(rect(-32, 336, -62, -16, -1.4)), dash = Array.from({ length: 9 }, (_, i) => quad(rect(i * 42 - 24, i * 42, -47, -44, -1.2))).flat();", "road = quad(rect(-32, 320, 96, 140, -0.1)), dash = Array.from({ length: 11 }, (_, i) => quad(rect(i * 30 - 20, i * 30 - 6, 121, 124, 0.2))).flat();\n  const reach = [...[[-32, 140], [320, 140]].map(([a, b]) => W(a, b, 0)), ...[[-32, -16], [320, -16]].flatMap(([a, b]) => [W(a, b, 8), W(a, b, BASE)])];")
i = s.index("    const asp = w / h"); j = s.index("    gl.uniformMatrix4fv(loc.m, false, M);")
s = s[:i] + """    const asp = w / h, tan = Math.tan(0.23), P = new Float32Array(16), ca = Math.cos(az), sa = Math.sin(az), ce = Math.cos(el), se = Math.sin(el);
    P[0] = 1 / (tan * asp); P[5] = 1 / tan; P[10] = -1.0067; P[11] = -1; P[14] = -20.07;
    const R = [[ca, 0, sa], [se * sa, ce, -se * ca], [-ce * sa, se, ce * ca]], dot = (q, p) => q[0] * p[0] + q[1] * p[1] + q[2] * p[2], c0 = [-8, 0, -20];
    const seen = reach.map(p => R.map(q => dot(q, p.map((x, k) => x - c0[k])))), ys = seen.map(p => p[1]), mid = (Math.min(...ys) + Math.max(...ys)) / 2;
    const dist = Math.max(...seen.map(p => Math.max(Math.abs(p[0]) / (tan * asp * 0.96), (Math.abs(p[1] - mid) + 8) / (tan * 0.96)) + p[2]));
    const M = mul(P, new Float32Array([R[0][0], R[1][0], R[2][0], 0, R[0][1], R[1][1], R[2][1], 0, R[0][2], R[1][2], R[2][2], 0, -dot(R[0], c0), -dot(R[1], c0) - mid, -dot(R[2], c0) - dist, 1]));
""" + s[j:]
r("wallTris.forEach((t, i) => tris(t, [...rgb(pal.wall), i ? 0.3 : 0.16])); tris(wallEdge,", "wallTris.forEach((t, i) => { if (!back(i)) tris(t, [...rgb(pal.wall), 0.22]); }); tris(wallEdge,")
r("    gl.enable(gl.BLEND); gl.depthMask(false);", "    const back = i => walls[i][2] * -sa + walls[i][3] * ca < 0.02;                    // 뒤쪽 벽은 불투명하게, 앞쪽 벽은 비치게\n    wallTris.forEach((t, i) => { if (back(i)) tris(t, [...rgb(pal.wall), 1]); });\n    gl.enable(gl.BLEND); gl.depthMask(false);")
r("[[-196, 0, 0], [196, 0, 0], [0, 0, 80], [0, WALL.outer * ZX + 8, -56]].forEach", "[[-168, WALL.robot * ZX, 0], [160, WALL.far * ZX, 0], [0, 0, -92], [0, WALL.outer * ZX, 48]].forEach")
r("; e.style.color = i === 2 ? '#fff' : '';", ";")
r("see(z[i * NV], WALL.road, '도로 쪽'); see(z[i * NV + NV - 1], WALL.outer, '바깥');", "see(z[i * NV], WALL.outer, '바깥쪽'); see(z[i * NV + NV - 1], WALL.road, '도로 쪽');")
r("도로 쪽 벽에서 ${v.toFixed(0)} mm: 목표보다", "바깥쪽 벽에서 ${v.toFixed(0)} mm: 목표보다")
r('<span class="tag">도로</span><span class="tag">바깥 벽</span>', '<span class="tag">도로</span><span class="tag">바깥쪽</span>')
# 단면 그림
r("// 3차원 그림\n", """// 길이 방향 단면
function cut() {
  const cv = $('cut'), w = cv.clientWidth, h = cv.clientHeight, r = Math.min(devicePixelRatio || 1, 2), c = cv.getContext('2d'); if (!w) return;
  cv.width = Math.round(w * r); cv.height = Math.round(h * r); c.setTransform(r, 0, 0, r, 0, 0); c.clearRect(0, 0, w, h);
  const right = 142, k = (w - right - 12) / 336, X = u => 12 + (u + 16) * k, Y = z => h - 14 - (z - 9) * (h - 34) / 31, css = n => `rgb(${pal[n]})`, z = runs[0].z;
  const box = (u0, u1, z0, z1) => c.rect(X(u0), Y(z1), X(u1) - X(u0), Y(z0) - Y(z1));
  c.fillStyle = css('stud'); c.beginPath(); box(-16, 320, 9.6, 11.5); for (let i = 0; i < 19; i++) box(i * 16 + 3.3, i * 16 + 12.7, 11.4, 16); c.fill();
  c.beginPath(); c.moveTo(X(0), Y(11.5)); for (let i = 0; i < NU; i++) { let m = 0; for (let j = 5; j < 35; j++) m += z[i * NV + j] / 100; c.lineTo(X((i + 0.5) * 2), Y(Math.max(m / 30 + GOAL, 11.5))); } c.lineTo(X(304), Y(11.5)); c.closePath(); c.globalAlpha = 0.88; c.fillStyle = css('grav'); c.fill(); c.globalAlpha = 1;
  c.fillStyle = css('wall'); c.beginPath(); box(-16, 0, 11.5, 29.9); box(304, 320, 11.5, 31.7); c.fill();
  c.strokeStyle = css('ink'); c.lineWidth = 1.5; c.setLineDash([3, 3]); c.beginPath(); box(276, 300, 23.4, 38.4); c.stroke();
  c.font = '13px "IBM Plex Sans KR","Noto Sans KR","Noto Sans CJK KR",sans-serif'; c.textBaseline = 'middle';
  for (const [y, name, from, bold] of [[38.4, '블록 윗면 38.4', 300], [30.3, '벽 윗면 30.3', 0], [22.5, '평평하게 펴면 22.5', 0], [16, '돌기 윗면 약 16', 304]]) {
    c.setLineDash([6, 4]); c.lineWidth = 1; c.strokeStyle = css('ink'); c.beginPath(); c.moveTo(X(from), Y(y)); c.lineTo(w - right + 4, Y(y)); c.stroke(); c.fillStyle = css('ink'); c.fillText(name, w - right + 10, Y(y));
  }
  c.setLineDash([]);
}

// 3차원 그림
""")
r("for (const k of ['lo', 'mid', 'hi', 'ink', 'road', 'wall', 'panel'])", "for (const k of ['lo', 'mid', 'hi', 'ink', 'road', 'wall', 'panel', 'stud', 'grav'])")
r("--warn:light-dark(#a3281b,#ff9a8c)}", "--warn:light-dark(#a3281b,#ff9a8c);--stud:light-dark(#2f7d5b,#3f9470);--grav:light-dark(#e2a92f,#b98a26)}")
r("const theme = () => { colors(); thumbs(); shown = null; };", "const theme = () => { colors(); cut(); thumbs(); shown = null; };")
r("ro = new ResizeObserver(() => { thumbs(); shown = null; });", "ro = new ResizeObserver(() => { cut(); thumbs(); shown = null; });")
r("colors(); load(0);", "colors(); cut(); load(0); document.fonts?.ready.then(cut);")
r("ro.observe($('shots'));", "ro.observe($('shots')); ro.observe($('cut'));")
open('page.html', 'w').write(s); print('바꿈', len(s))
