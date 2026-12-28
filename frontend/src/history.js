// 12-28 chan (2차): 시공 상세에 2차 DB 표(재고 측정·평탄화 높이 지도·검사 회차·음성 안내·남은 시간·중단 지점·블록 불량) 추가
// 작업 이력 화면 (2026-12-14, chan). /api/runs, /api/runs/<번호> 를 읽어 그린다. 명령 경로 없음 (읽기 전용)
const $=id=>document.getElementById(id);
const esc=t=>String(t??"").replace(/[&<>"]/g,c=>({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;"}[c]));
const AREA={upper:"위 인도",lower:"아래 인도",both:"두 인도"};
const dt=t=>t?t.replace("T"," ").slice(0,19):"-";
const dur=s=>s==null?"진행 중":`${Math.floor(s/60)}분 ${Math.round(s%60)}초`;
const plan=p=>p?`${AREA[p.area]||p.area} ${p.rows}x${p.cols} · 평탄화 ${p.passes}회 · 허용 ${p.tol} mm`:"-";
const resCls=r=>!r?"WARN":r=="완료"?"":"WARN";
let cur=null;

function loadRuns(){
 fetch("/api/runs").then(r=>r.json().then(j=>[r.ok,j])).then(([ok,rows])=>{
  if(!ok){$("err").textContent=rows.error;$("runs").innerHTML="";$("cnt").textContent="0";return;}
  $("err").textContent=""; $("cnt").textContent=rows.length;
  $("runs").innerHTML=rows.length?rows.map(r=>`<tr data-id="${r.id}" class="${r.id==cur?"sel":""}">
   <td>${r.id}</td><td>${dt(r.started_at)}</td><td>${dur(r.duration_s)}</td><td>${esc(plan(r.plan))}</td>
   <td class="${resCls(r.result)}">${esc(r.result||"진행 중")}</td><td>${r.ok??"-"}${r.skip?` (건너뜀 ${r.skip})`:""}</td>
   <td>${r.pass_n} / <span class="${r.fail_n?"ERROR":""}">${r.fail_n}</span></td><td class="${r.alarms?"WARN":""}">${r.alarms}</td></tr>`).join("")
   :`<tr><td colspan="8">기록된 시공이 없습니다</td></tr>`;
  document.querySelectorAll("#runs tr[data-id]").forEach(tr=>tr.onclick=()=>show(+tr.dataset.id));
  if(cur==null&&rows.length)show(rows[0].id);
 }).catch(e=>{$("err").textContent="웹 서버 연결 실패: "+e;});
}

function show(id){
 cur=id; document.querySelectorAll("#runs tr").forEach(tr=>tr.classList.toggle("sel",+tr.dataset.id==id));
 fetch(`/api/runs/${id}`).then(r=>r.json()).then(d=>{
  if(d.error){$("detail").innerHTML=`<h2>시공 #${id}</h2><p class="hint">${esc(d.error)}</p>`;return;}
  const r=d.run, s=d.samples||{}, f=v=>v==null?"-":(+v).toFixed(1);
  $("detail").innerHTML=`<h2>시공 #${r.id} · ${esc(r.result||"진행 중")}</h2>
   <div class="kv"><span>시작</span><b>${dt(r.started_at)}</b><span>끝</span><b>${dt(r.ended_at)}</b>
    <span>걸린 시간</span><b>${dur(r.duration_s)}</b><span>계획</span><b>${esc(plan(r.plan))}</b>
    <span>기준 보정</span><b>${r.calib?`바닥 Z ${r.calib.floor_z} mm · 블록 두께 ${r.calib.block_t} mm`:"-"}</b>
    <span>로봇 데이터</span><b>${s.n||0}개 · J3 ${f(s.j3_min)}~${f(s.j3_max)}° · |J6| 최대 ${f(s.j6_abs_max)}° · 접촉 힘 최대 ${f(s.force_max)} N${s.force_rel_max!=null?` · 툴 힘 최대 ${f(s.force_rel_max)} N · 관절 외력 최대 ${f(s.tq_max)} Nm`:""}</b></div>
   <p><a class="btn" href="/api/runs/${r.id}/blocks.csv" download>칸별 결과 CSV</a> <a class="btn" href="/api/runs/${r.id}/samples.csv" download>로봇 데이터 CSV</a></p>
   <h2>칸별 결과</h2><table><thead><tr><th>칸</th><th>설치</th><th>단차 dz (mm)</th><th>판정</th><th>시각</th></tr></thead><tbody>
   ${d.blocks.map(b=>`<tr><td>${b.install_no??"-"}</td><td>${esc(b.state)}</td><td>${b.dz_mm==null?"-":(+b.dz_mm).toFixed(2)}</td>
    <td class="${b.judge=="불합격"?"ERROR":b.judge=="합격"?"":"WARN"}">${esc(b.judge||"-")}</td><td>${dt(b.updated_at).slice(11)}</td></tr>`).join("")||`<tr><td colspan="5">없음</td></tr>`}</tbody></table>
   ${cycleHtml(d.cycles||[])}
   ${extrasHtml(d.extras||{})}
   <h2 style="margin-top:12px">알람과 작업자 선택</h2><table><thead><tr><th>발생</th><th>단계</th><th>코드</th><th>내용</th><th>선택</th><th>해제</th></tr></thead><tbody>
   ${d.alarms.map(a=>`<tr><td>${dt(a.raised_at).slice(11)}</td><td>${esc(a.stage)}</td><td class="ERROR">${esc(a.code)}</td>
    <td style="text-align:left">${esc(a.message)}</td><td>${esc(a.action||"-")}</td><td>${dt(a.cleared_at).slice(11)}</td></tr>`).join("")||`<tr><td colspan="6">알람 없음</td></tr>`}</tbody></table>
   <h2 style="margin-top:12px">주요 이벤트 (${d.events.length})</h2>
   <div id="events" style="max-height:320px">${d.events.map(e=>`<div class="${e.level}">${dt(e.ts).slice(11)} ${esc(e.message)}</div>`).join("")}</div>`;
 }).catch(e=>{$("detail").innerHTML=`<h2>시공 #${id}</h2><p class="hint">불러오기 실패: ${esc(e)}</p>`;});
}

// 걸린 시간 (2026-12-14, 성능 지표): 단계별 시간과 칸별 설치 시간 평균·최소·최대
function cycleHtml(cy){
 if(!cy.length)return "";
 const st=cy.filter(c=>c.kind=="stage"), cell=cy.filter(c=>c.kind=="cell"&&c.duration_s!=null), t=v=>v==null?"진행 중":dur(v);
 const ds=cell.map(c=>c.duration_s), avg=ds.length?ds.reduce((a,b)=>a+b,0)/ds.length:null;
 return `<h2 style="margin-top:12px">걸린 시간</h2><table><thead><tr><th>단계</th><th>시작</th><th>걸린 시간</th></tr></thead><tbody>
  ${st.map(c=>`<tr><td>${esc(c.name)}</td><td>${dt(c.started_at).slice(11)}</td><td>${t(c.duration_s)}</td></tr>`).join("")}</tbody></table>
  ${ds.length?`<p class="hint">블록 설치 ${ds.length}칸 · 칸당 평균 ${avg.toFixed(1)} s · 최소 ${Math.min(...ds).toFixed(1)} s · 최대 ${Math.max(...ds).toFixed(1)} s</p>`:""}`;
}

// 12-28 chan: 2차 DB 표. 비어 있으면 그 표는 안 그림
function tbl(title,heads,rows,f){
 if(!rows||!rows.length)return "";
 return `<h2 style="margin-top:12px">${title} (${rows.length})</h2><table><thead><tr>${heads.map(h=>`<th>${h}</th>`).join("")}</tr></thead><tbody>
  ${rows.map(r=>`<tr>${f(r).map(v=>`<td>${esc(v??"-")}</td>`).join("")}</tr>`).join("")}</tbody></table>`;
}
function extrasHtml(x){
 const n=(v,k=1)=>v==null?"-":(+v).toFixed(k), yn=v=>v?"예":"아니오", T={before:"전",after:"후"};
 return tbl("적재대 재고 측정",["회차","칸","개수","높이 mm","실패"],x.stock,r=>[r.meas,r.slot,r.count,n(r.height_mm),r.failed?"실패":""])+
  tbl("블록 불량",["시각","칸","층","판정","방법","점수","조치"],x.defects,r=>[dt(r.ts).slice(11),r.slot,r.layer,r.judge,r.method,n(r.score,2),r.action])+
  tbl("평탄화 높이 지도",["시각","전후","상태","점","잰 점","z 범위","표준편차"],x.flat,r=>[dt(r.ts).slice(11),T[r.tag]||r.tag,r.state,r.n_pts,r.n_ok,`${n(r.z_min,2)}~${n(r.z_max,2)}`,n(r.z_sd,2)])+
  tbl("단차 검사 회차 (재검사 전후)",["회차","칸","단차 mm","판정","사유"],x.rounds,r=>[r.round,r.install_no??r.cell,n(r.dz_mm,2),r.judge,r.reason])+
  tbl("남은 시간 결과",["시각","처음 예측 s","실제 s","칸 오차 s","배운 단계","모델 저장"],x.eta,r=>[dt(r.ts).slice(11),n(r.first_s,0),n(r.took_s,0),n(r.mae_s),r.learned,yn(r.saved)])+
  tbl("중단 지점",["시각","상태","공정","칸"],x.resume,r=>[dt(r.ts).slice(11),r.state,r.stage,r.cell])+
  tbl("음성 안내",["시각","문장","재생","못 한 이유"],x.tts,r=>[dt(r.ts).slice(11),r.text,yn(r.played),r.why])+
  tbl("CCTV 접근 (12-28)",["시각","사건","사람 수","작업 상태"],x.cctv,r=>[dt(r.ts).slice(11),r.event=="in"?"들어옴":"나감",r.n,r.state]);
}

$("reload").onclick=e=>{e.preventDefault();loadRuns();if(cur!=null)show(cur);};
loadRuns();
