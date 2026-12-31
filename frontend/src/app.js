// C-1 관제 웹 (읽기 전용)
// 12-28 chan (2차): 남은 시간(ETA)·음성 안내·음성 명령·블록 불량·중단 지점·로그인 사용자 표시 (snapshot.extra). 명령 경로는 여전히 없음
// 백엔드(backend/app/main.py)의 /api/snapshot, /events(SSE), /api/results 를 받아 화면을 그린다.
// 명령을 보내는 경로는 없다. 주소 끝에 ?poll=1 이면 SSE 대신 0.5초마다 다시 받아온다.
// 변경 (2026-12-13, chan): 칸 번호 3 2 1 / 6 5 4 / 9 8 7 (HMI 와 같음), 힘 "정지" → "위험",
//   단차 검사 노드 결과(insp_meas)를 칸 맵에 덮어 표시, 검사 노드 질문(ask)을 알람 칸에 표시, repress = "두드려 넣기"
const SC={IDLE:["#d5d8dc","#17202a"],READY:["#2e86c1","#fff"],CALIB:["#8e44ad","#fff"],RUNNING:["#28b463","#fff"],
PAUSED:["#d4ac0d","#fff"],ALARM:["#e67e22","#fff"],STOPPED:["#7f8c8d","#fff"],ESTOP:["#c0392b","#fff"],DONE:["#1e8449","#fff"]};
const ST={IDLE:"대기",READY:"준비 완료",CALIB:"기준 측정 중",RUNNING:"자동 운전 중",PAUSED:"일시정지",ALARM:"알람",STOPPED:"정지",ESTOP:"비상정지",DONE:"완료"};
const STAGES=["적재대 확인","바닥 평탄화","블록 설치","단차 검사"];
const STG=[["#eaecee","#5d6d7e"],["#28b463","#fff"],["#abebc6","#1e8449"],["#e67e22","#fff"]];
const CELLC=["#eaecee","#f9e79f","#58d68d","#ec7063","#aab7b8"], CELLT=["대기","작업 중","완료","실패","건너뜀"];
const JC={1:"#58d68d",2:"#ec7063",3:"#d2b4de",4:"#f5cba7",5:"#566573"};
const AREAS={upper:"위쪽 인도",lower:"아래쪽 인도",both:"양쪽 인도"};
const ACT={retry:"재시도",skip:"건너뛰기",stop:"정지",remeasure:"보충 후 재측정",repress:"두드려 넣기",replace:"재설치",accept:"그대로 통과",redo:"재측정",use:"그대로 사용",partial:"있는 만큼 진행",refill:"보충 후 재개"};
const $=id=>document.getElementById(id), esc=t=>String(t??"").replace(/[&<>]/g,c=>({"&":"&amp;","<":"&lt;",">":"&gt;"})[c]);
let live=false,lastMsg=0,lastRes="";
// 칸 번호 = 설치 순서 (protocol.install_order 와 같게): 가까운 줄부터, 줄마다 왼쪽(로봇 +Y)→오른쪽. 화면은 아래가 로봇 쪽 (… / 4 5 6 / 1 2 3)
function order(rows,cols,na){const o=[];for(let a=0;a<na;a++)for(let r=0;r<rows;r++)for(let c=cols-1;c>=0;c--)o.push(a*rows*cols+r*cols+c);return o;}
function led(id,on){$(id).style.background=on?"#28b463":"#c0392b";}
function render(d){
 lastMsg=Date.now(); $("upd").textContent=d.time; led("l_hmi",d.hmi_ok); led("l_task",d.task_ok); led("l_robot",d.robot_ok);
 const s=d.status;
 if(!s||!d.task_ok){$("state").textContent="작업 노드 연결 없음";$("state").style.background="#7f8c8d";}
 load_depth(d.depth_seq||0);          // 12-28 chan: ④ 깊이 높이 지도 (HMI 가 보낸 /paving/depth_view, 바뀔 때만 받음). 작업 노드가 없어도 보임
 cctv((d.extra||{}).cctv);           // 12-29 chan (버그 22): 작업 노드가 없어도 CCTV 는 갱신
 if(!s)return;
 // 12-29 chan (버그 22): 작업 노드가 끊기면 상태 글자 뒤에 '연결 없음'을 붙여 둠 (예전엔 다음 줄이 덮어써 지워짐)
 const [bg,fg]=SC[s.state]||["#7f8c8d","#fff"]; $("state").textContent=(ST[s.state]||s.state)+(d.task_ok?"":" (작업 노드 연결 없음 · 마지막 상태)"); $("state").style.background=d.task_ok?bg:"#7f8c8d"; $("state").style.color=d.task_ok?fg:"#fff";
 $("action").textContent=s.action||"-"; $("hint").textContent=d.hint||"";
 $("stages").innerHTML=STAGES.map((n,i)=>{const[b,f]=STG[s.stage_st[i]];return `<div style="background:${b};color:${f}">${"①②③④"[i]} ${n} <span class="pct">${(d.stage_pct||[])[i]??0}%</span><i class="sbar" style="width:${(d.stage_pct||[])[i]??0}%"></i></div>`}).join("")   // 공정별 진행도 (2026-12-14)
  +`<div style="background:${s.state=="DONE"?"#1e8449":"#eaecee"};color:${s.state=="DONE"?"#fff":"#5d6d7e"}">완료</div>`;
 const p=s.plan, n=p?s.place.cells.length:0, done=s.ok+s.skip;
 $("bar").style.width=(n?100*done/n:0)+"%";
 $("prog").textContent=p?`${done} / ${n} 칸 · 완료 ${s.ok} · 실패 시도 ${s.fail} · 건너뜀 ${s.skip}`+(s.resume?` · 이어서: ${STAGES[s.resume.stage]}${s.resume.cell?" "+s.resume.cell+"번 칸":""}`:""):"시공 계획 없음";
 // 칸 맵 (단차 검사 노드 결과가 있고 크기가 같으면 첫 인도에 그 값을 덮어 보여 줌)
 const im=d.insp_meas, IST={idle:"요청 대기",measuring:"측정 중",deciding:"작업자 선택 대기",done:"검사 끝"};
 $("inspinfo").textContent=im?`[단차 검사 노드 · ${IST[im.state]||im.state}${d.insp_ok?"":" · 연결 끊김"}] ${im.msg||""}`:(d.insp_ok?"단차 검사 노드 대기 중":"");
 if(!p&&im){render_map({rows:im.rows,cols:im.cols,area:im.area||"upper",pattern:"grid"},null,im);}   // 12-29 chan: 계획 없으면 검사한 인도로
 // 12-30 chan (2차 점검 21): 검사 노드 연결이 끊긴 뒤의 지난 결과가 작업 노드의 최신 판정을 덮었음 → 연결된 동안만 덮음
 else if(p)render_map(p,s,d.insp_ok&&im&&im.rows==p.rows&&im.cols==p.cols?im:null);
 else{$("map").innerHTML='<p class="hint">시공 계획 없음</p>';$("legend").innerHTML="";}
 stock(d,s);
 extra(d.extra||{},s);                 // 12-28 chan
 if(d.cell2d){const v=(d.cell2d.flat||{}).v2;   // 12-30 chan: v2·PPO 지도가 오면 높이 지도, 아니면 예전 단면 (v1 잰 점)
  if(v&&Object.values(v).some(r=>r.map||r.expect))draw_flatmap(d.cell2d);else draw_sec(d.cell2d,s);}
}
// ---------------------------------------------------------------- CCTV (12-28 chan)
let cctvRetry=0;
function cctv(c){
 const sec=document.querySelector("section.cctv"), st=$("cctvst");
 if(!c){$("cctvinfo").textContent="꺼짐";st.textContent="CCTV 없음 (웹을 ~/.venvs/yolo 파이썬으로 켜야 사람 감지)";return;}
 $("cctvinfo").textContent=c.ok?`${c.fps??0} fps · 사람 ${c.n_all??0}명`:"감지 안 됨";
 sec.classList.toggle("alert",!!c.intrude); st.classList.toggle("alert",!!c.intrude);
 st.textContent=c.intrude?`⚠ 민간인이 작업구역 근처로 들어왔습니다 (${c.n_zone}명) → HMI 에 알림 (일시정지·알람창·안내)`
  :(c.ok?"작업구역 근처 사람 없음":(c.msg||"카메라 확인"))+((c.hist||[]).length?` · 최근: ${c.hist.map(h=>`${h.t} ${h.in?"들어옴":"나감"}`).join(", ")}`:"");
 if(Date.now()-cctvRetry>5000&&$("cctv").naturalWidth===0){cctvRetry=Date.now();$("cctv").src="/cctv.mjpg?"+cctvRetry;}  // 끊기면 다시 연결
}
// ---------------------------------------------------------------- 2차 추가 기능 (12-28 chan)
function extra(x,s){
 $("user").innerHTML=x.user?`👤 <b>${esc(x.user)}</b>`:"";
 const e=x.eta; $("eta").innerHTML=e?`${esc(e.top||e.text)}${e.top&&e.text?`<br><small>${esc(e.text)}</small>`:""}`:"";
 const rs=s.resume, df=x.defects||{n:{}}, n=df.n||{}, tts=x.tts||[], vo=x.voice||[];
 const k=x.stock||{}, cnt=(k.counts||[]).map((c,i)=>(k.failed||[])[i]?"실패":c==null?"-":c);
 const row=(a,b)=>`<div class="row"><span>${a}</span><b>${b}</b></div>`;
 $("extra").innerHTML=
  `<h3>남은 시간 (ETA)</h3>`+row("지금",esc(e?e.text:"-"))+(x.eta_last&&(!e||x.eta_last.text!=e.text)?row("지난 설치",esc(x.eta_last.text)):"")+
  `<h3>적재대 재고 (깊이 측정)</h3>`+row("칸별",cnt.length?cnt.map((c,i)=>`${i+1}번 ${c}`).join(" · "):"측정 전")+
   row("필요",k.need??"-")+
  `<h3>블록 불량 (YOLO·RGB)</h3>`+row("판정",`불량 ${n.defect||0} · 정상 ${n.ok||0} · 재확인 ${n.unknown||0}`+(df.rate!=null?` · 불량률 ${df.rate}%`:""))+
   (df.last||[]).slice(0,3).map(d=>`<div class="${d.judge=="defect"?"WARN":""}">${d.t} ${esc(d.text)}</div>`).join("")+
  `<h3>중단 지점</h3>`+row("이어서",rs?`${STAGES[rs.stage]??rs.stage}${rs.cell!=null?` · ${rs.cell}번 칸부터`:""}`:"없음")+
  `<h3>음성 안내 (TTS)</h3>`+(tts.length?tts.slice(0,5).map(t=>`<div class="${t.played?"":"no"}">${t.t} ${esc(t.text)}${t.played?"":` (못 함: ${esc(t.why)})`}</div>`).join(""):`<div class="hint">아직 없음</div>`)+
  `<h3>음성 명령 (STT)</h3>`+(vo.length?vo.slice(0,4).map(v=>`<div class="${v.level}">${v.t} ${esc(v.text)}</div>`).join(""):`<div class="hint">아직 없음</div>`);
}
// ---------------------------------------------------------------- ④ 깊이 단차 높이 지도 (12-28 chan, 사용자 "웹UI에도 반영")
// HMI paving_hmi/depth_view.py DepthMap2D 와 같은 그림. 값은 HMI 가 /paving/depth_view 로 보낸 것 (/api/depth).
//   왼쪽 = 로봇 쪽, 오른쪽 = +X, 위 = +Y, 양쪽 인도는 위아래. 높이 색 -4(파랑)~+4(빨강) mm, 줄눈 초록 합격 · 빨강 넘음 · 노랑 애매 · 회색 못 잼.
//   넘음·애매 줄눈은 0.4 s 마다 깜빡임. 예전 롤러 단면(12-16)은 지움: ④ 는 깊이로 잼, 롤러 검사는 v1 에서 뺌.
const DJC={OK:"#27a844",OVER:"#d9342b",UNCERTAIN:"#e8a800",MISSING:"#8a8a8a"}, DBL={OVER:1,UNCERTAIN:1};
let depth=null, depthSeq=-1, depthOn=true, depthImg=[];
function heat(v){const t=Math.max(-1,Math.min(1,v/4)), m=[245,245,245], hi=[215,60,50], lo=[40,110,200], e=t>=0?hi:lo, k=Math.abs(t);
 return [0,1,2].map(i=>Math.round(m[i]+(e[i]-m[i])*k));}
function depthGrid(a){const gd=a.grid, raw=atob(gd.b64), c=document.createElement("canvas"); c.width=gd.w; c.height=gd.h;
 const x=c.getContext("2d"), im=x.createImageData(gd.w,gd.h);
 for(let i=0;i<raw.length;i++){let q=raw.charCodeAt(i); if(q>127)q-=256; const rgb=q==-128?[200,203,207]:heat(q/20);
  im.data[4*i]=rgb[0]; im.data[4*i+1]=rgb[1]; im.data[4*i+2]=rgb[2]; im.data[4*i+3]=255;}
 x.putImageData(im,0,0); return c;}
// 12-30 chan (2차 점검 36): 1·2 를 잇달아 받고 응답이 2→1 로 오면 1 이 화면에 남았음 → 보낸 번호가 지금도 마지막일 때만 그림
function load_depth(seq){if(seq===depthSeq)return; depthSeq=seq; const want=seq;
 fetch("/api/depth").then(r=>r.json()).then(d=>{if(want!==depthSeq)return; depth=d; depthImg=(d.areas||[]).map(a=>a?depthGrid(a):null); draw_insp();})
  .catch(()=>{if(want===depthSeq)depthSeq=-1;});}
setInterval(()=>{depthOn=!depthOn; if(depth&&(depth.areas||[]).some(a=>a&&a.joints.some(j=>DBL[j.status])))draw_insp();},400);
function draw_insp(){
 const cv=$("cv_insp"), g=cv.getContext("2d"), W=cv.width, H=cv.height, areas=(depth&&depth.areas)||[];
 g.clearRect(0,0,W,H); g.font="12px sans-serif";
 if(!areas.some(a=>a)){g.fillStyle="#7f8c8d";g.textAlign="center";g.fillText("깊이 단차 높이 지도: 검사가 끝나면 보입니다 (HMI 가 작업 노드와 같은 PC 일 때)",W/2,H/2);$("inspsecinfo").textContent="";return;}
 $("inspsecinfo").textContent="줄눈 글자: 단차 mm · H = 높은 블록 · T = 기울어짐";
 const foot=22, band=16, gap=8, n=areas.length, ah=(H-foot-n*band-(n-1)*gap-4)/n, shown=areas.filter(a=>a);
 const sx_=Math.max(...shown.map(a=>a.bbox[2]-a.bbox[0])), sy_=Math.max(...shown.map(a=>a.bbox[3]-a.bbox[1]));
 const s=Math.min((W-30)/sx_,ah/sy_), left=24+(W-30-sx_*s)/2, small=s<2.2;
 areas.forEach((a,k)=>{const ay=2+k*(ah+band+gap); g.fillStyle="#5d6d7e"; g.textAlign="left"; g.font="bold 12px sans-serif";
  if(!a){g.fillText("결과 없음",left,ay+12);return;}
  const [x0,y0,x1,y1]=a.bbox, top=ay+band+(ah-(y1-y0)*s)/2, X=x=>left+(x-x0)*s, Y=y=>top+(y1-y)*s;
  g.fillText(a.name+" 높이 지도"+(a.real?"":" · 깊이 원본 없음 → 칸 높이로"),left,ay+12);
  g.imageSmoothingEnabled=true; g.drawImage(depthImg[k],X(a.grid.x0),Y(a.grid.y1),a.grid.w*a.grid.step*s,a.grid.h*a.grid.step*s);
  a.boxes.forEach(([no,pts,dev])=>{g.strokeStyle="#4d5656"; g.lineWidth=1; g.beginPath(); pts.forEach((q,i)=>i?g.lineTo(X(q[0]),Y(q[1])):g.moveTo(X(q[0]),Y(q[1]))); g.closePath(); g.stroke();
   const cx=pts.reduce((t,q)=>t+q[0],0)/4, cy=pts.reduce((t,q)=>t+q[1],0)/4; g.fillStyle="#17202a"; g.textAlign="center"; g.font="bold 11px sans-serif";
   g.fillText(small||dev==null?`${no}`:`${no} ${dev>0?"+":""}${dev.toFixed(1)}`,X(cx),Y(cy)+4);});
  const js=[...a.joints].sort((p,q)=>(DBL[p.status]?1:0)-(DBL[q.status]?1:0));
  js.forEach(j=>{const off=DBL[j.status]&&!depthOn; g.globalAlpha=off?0.25:1; g.strokeStyle=DJC[j.status]||"#8a8a8a"; g.lineWidth=3.2; g.lineCap="round";
   g.beginPath(); g.moveTo(X(j.p0[0]),Y(j.p0[1])); g.lineTo(X(j.p1[0]),Y(j.p1[1])); g.stroke();
   if(!(small&&j.status=="OK")){g.font="bold 10px sans-serif"; const w=g.measureText(j.text).width+6, mx=X(j.mid[0]), my=Y(j.mid[1]);
    g.fillStyle=DJC[j.status]||"#8a8a8a"; g.fillRect(mx-w/2,my-7,w,14); g.fillStyle="#fff"; g.textAlign="center"; g.fillText(j.text,mx,my+4);}
   g.globalAlpha=1;});});
 g.fillStyle="#5d6d7e"; g.font="11px sans-serif"; g.textAlign="center"; g.fillText("◀",12,(H-foot)/2-34);   // 화살표는 안 돌림 (HMI 와 같음)
 g.save(); g.translate(16,(H-foot)/2+6); g.rotate(-Math.PI/2); g.fillText("로봇 쪽",0,0); g.restore();
 const fy=H-foot+6; for(let i=0;i<100;i++){const c=heat(-4+8*i/99); g.fillStyle=`rgb(${c})`; g.fillRect(30+i,fy,1,10);}
 g.fillStyle="#424949"; g.font="11px sans-serif"; g.textAlign="right"; g.fillText("-4",27,fy+9); g.textAlign="left"; g.fillText("+4 mm",133,fy+9);
 let lx=190; [["OK","합격"],["OVER","넘음"],["UNCERTAIN","애매(재측정)"],["MISSING","못 잼"]].forEach(([k,t])=>{g.fillStyle=DJC[k]; g.fillRect(lx,fy,12,10); g.fillStyle="#424949"; g.fillText(t,lx+15,fy+9); lx+=24+g.measureText(t).width;});
}
// 칸 맵: p = 계획(없으면 검사 노드 격자), s = 작업 상태(없을 수 있음), im = 단차 검사 노드 결과(크기가 같을 때만)
function render_map(p,s,im){
  const areas=p.area=="both"?["upper","lower"]:[p.area||"upper"], rc=p.rows*p.cols, no={};
  order(p.rows,p.cols,areas.length).forEach((idx,k)=>no[idx]=k+1);
  // 2026-12-16: 검사 중인 인도 자리에 덮음 (전엔 아래쪽을 검사해도 첫 인도에 덮었음). 번호는 1~24
  // 12-29 chan (버그 21): 검사한 인도가 이 계획에 없으면(-1) 첫 인도에 덮지 않고 버림
  const ai=im?areas.indexOf(im.area||"upper"):-1; if(im&&ai<0)im=null;
  const i0=im?ai*rc:0, has=i=>im&&i>=i0&&i<i0+rc;
  const J=i=>has(i)?im.judge[i-i0]:s?s.inspect.judge[i]:0, DZ=i=>has(i)?im.dz[i-i0]:s?s.inspect.dz[i]:null;
  const insp=!s||im&&im.seq>0||s.stage>=3||s.state=="DONE"||s.inspect.judge.some(j=>j>0);
  // 2026-12-15 사용자 "칸맵 넘버가 이상함": HMI GridView 와 같게 — 가까운 줄(r=0)이 맨 아래, 줄 안에서 c 큰 칸(먼저 놓는 칸, 로봇 +Y)이 왼쪽,
  //   양쪽 인도면 위쪽 인도(로봇 +Y) 왼쪽 · 아래쪽 인도 오른쪽 나란히. 예전엔 1 2 3 줄이 맨 위·3 2 1 순서로 반대였음
  let h=`<div class="areas" style="display:grid;grid-template-columns:repeat(${areas.length},1fr);gap:14px">`;
  areas.forEach((a,ai)=>{h+=`<div><div class="area">${AREAS[a]}</div>`;
   for(let r=p.rows-1;r>=0;r--){h+=`<div class="grid ${p.pattern=="running"&&r%2?"shift":""}" style="--cols:${p.cols};grid-template-columns:repeat(${p.cols},1fr);margin-bottom:5px">`;
    for(let c=p.cols-1;c>=0;c--){const i=ai*rc+r*p.cols+c, st=s?s.place.cells[i]:0, j=J(i), dz=DZ(i);
     let col=CELLC[st], txt=`${no[i]}<br><small>${CELLT[st]}</small>`;
     if(insp&&j>0){col=JC[j]; txt=`${no[i]}<br><small>${j==5?"미설치":j==4?"측정 실패":(dz==null?"-":(dz>0?"+":"")+dz.toFixed(2))+(j==3?" 통과":"")}</small>`;}
     const cur=s&&i==s.place.current||(has(i)?i-i0==im.current:s&&i==s.inspect.current);
     h+=`<div class="cell ${cur?"cur":""}" style="background:${col};${j==5&&insp?"color:#fff":""}">${txt}</div>`;}
    h+="</div>";}
   h+="</div>";});
  $("map").innerHTML=h+`</div><div class="robot">▼ 로봇 쪽</div>`;
  $("legend").innerHTML=(insp?[["#58d68d","합격"],["#ec7063","불합격"],["#d2b4de","통과(작업자)"],["#f5cba7","측정 실패"],["#566573","미설치"]]
   :CELLC.map((c,i)=>[c,CELLT[i]])).map(([c,t])=>`<span style="background:${c};${c=="#566573"?"color:#fff":""}">${t}</span>`).join("");
}
// 적재 기둥 · 알람 · 로봇 · 이벤트 · 결과 (작업 상태 s 가 있을 때)
function stock(d,s){
 // 적재 기둥
 const m=d.stock_meas, k=m?{counts:m.counts,heights:m.heights,failed:m.failed,current:m.current,next:null,
   need:s.plan?s.stock.need:m.need}:Object.assign({},s.stock); let ph="";
 // 12-13: 설치 중에는 '필요' = 아직 놓을 칸(대기 0 + 실패 3). 처음 개수와 비교해 설치 중 '부족'이 잘못 뜨던 문제
 const pc=(s.place&&s.place.cells)||[]; if(pc.some(c=>c!=0)) k.need=pc.filter(c=>c==0||c==3||(c==1&&s.place.phase=="집기")).length;  // 집기 전 작업 중 칸도 필요
 const piles=(s.stock||{}).piles; $("stockh").textContent=piles&&piles.length?"적재대 (3장씩 쌓기)":"적재 기둥";
 if(piles&&piles.length){$("pillars").innerHTML=pile_html(piles,k.current>=0);$("stockinfo").textContent=pile_text(piles)+(k.need?` · 필요 ${k.need}개`:"");}
 else{
 k.counts.forEach((c,i)=>{const f=(k.failed||[])[i];
  ph+=`<div class="pillar ${i==k.current?"cur":""}"><b>기둥 ${i+1}${i===k.next?" ◀ 다음":""}</b><div class="stack">${"<span></span>".repeat(c||0)}</div>
  <div style="color:${f?"#c0392b":c==null?"#7f8c8d":"#17202a"}">${f?"측정 실패":c==null?"측정 전":c+"개 · "+k.heights[i].toFixed(1)+" mm"}</div></div>`;});
 $("pillars").innerHTML=ph;
 const have=k.counts.reduce((a,c)=>a+(c||0),0), meas=k.counts.some(c=>c!=null);
 $("stockinfo").textContent=(m?"[재고 측정] ":"")+(meas?(k.need?`적재 ${have}개 / 필요 ${k.need}개${have<k.need?" ⚠ 부족":""}`:`적재 ${have}개`):`필요 ${k.need}개 (측정 전)`)
  +(m&&m.state=="measuring"?" · 측정 중…":"")+(m&&m.failed.some(x=>x)?" (측정 실패 기둥은 세지 않음)":"");
 }
 // 알람
 const ia=d.insp_meas&&d.insp_ok&&d.insp_meas.ask?{...d.insp_meas.ask,msg:"[단차 검사] "+d.insp_meas.ask.msg,unit:d.insp_meas.ask.unit||""}:null;
 const a=s.alarm||ia||(s.config_error?{code:"CONFIG_INVALID",msg:s.config_error+" → 파일을 고친 뒤 작업 노드를 다시 실행",actions:[]}:null);
 if(a){const e=d.alarm_e[a.code]; let t=`[${e?e+" ":""}${a.code}]`+(a.cell?` ${a.cell}번 칸`:"");
  if(a.value!=null&&a.limit!=null)t+=a.unit=="개"?` · 보유 ${a.value}개 / 필요 ${a.limit}개`:a.unit=="mm"?` · ${a.value>0?"+":""}${a.value} mm (허용 ±${a.limit} mm)`:` · ${a.value} ${a.unit} (한계 ${a.limit} ${a.unit})`;
  $("alarm").className="bad"; $("alarm").innerHTML=`<b>${esc(t)}</b><br>${esc(a.msg)}<br><small>선택지 (HMI 에서 처리): ${(a.actions||[]).map(x=>ACT[x]||x).join(" · ")}</small>`;}
 else{$("alarm").className="ok";$("alarm").textContent="알람 없음";}
 $("robot").innerHTML=`상태 <b>${esc(s.robot_state)}</b><br>그리퍼 <b>${s.gripper_closed?"닫힘":"열림"}</b> · 속도 <b>${s.speed_pct??"-"} %</b><br>`+
  `힘 <b class="${s.force>=d.force_danger?"ERROR":s.force>=d.force_warn?"WARN":""}">${s.force.toFixed(1)} N</b> (경고 ${d.force_warn} / 위험 ${d.force_danger} N) · 툴 높이 ${s.height.toFixed(1)} mm`+   // 힘 표시선 고정 (2026-12-14)
  (s.calib?`<br>바닥 Z ${s.calib.floor_z.toFixed(2)} mm · 블록 두께 ${s.calib.block_t.toFixed(2)} mm`:"<br>기준 미측정");
 $("events").innerHTML=d.events.slice().reverse().map(e=>`<div class="${e.level}">${e.t} ${e.by_user?"[사용자] ":""}${esc(e.text)}</div>`).join("");
 // 결과 (끝났을 때와 처음 한 번만 다시 받음)
 const rk=d.result_time||"live"; if(rk!=lastRes||!d.result_time&&s.state!="IDLE"&&Math.random()<0.1){lastRes=rk;loadResults();}
}
function loadResults(){fetch("/api/results?format=json").then(r=>r.json()).then(r=>{
 $("restime").textContent=r.time?`마지막 완료 작업: ${r.time}`:"아직 끝난 작업 없음 (지금 진행 중인 값)";
 $("res").innerHTML=r.rows.map(x=>`<tr><td>${x.cell}</td><td>${x.area}</td><td>${x.row}</td><td>${x.col}</td><td>${x.install}</td>
 <td>${x.dz_mm==null?"-":x.dz_mm.toFixed(2)}</td><td style="${x.by_user?"font-weight:700;color:#7d3c98":""}">${x.judge}${x.by_user?" ★":""}</td></tr>`).join("");}).catch(()=>{});}
function connect(){const es=new EventSource("/events");
 es.onopen=()=>{live=true};es.onmessage=e=>render(JSON.parse(e.data));es.onerror=()=>{live=false};}
function poll(){fetch("/api/snapshot").then(r=>r.json()).then(d=>{live=true;render(d);}).catch(()=>{live=false;}).finally(()=>setTimeout(poll,500));}
setInterval(()=>led("l_web",live&&Date.now()-lastMsg<2000),500);
// 기본은 SSE(서버가 밀어줌, 끊기면 자동 재연결). 주소 끝에 ?poll=1 이면 0.5초마다 다시 받아오기
if(location.search.includes("poll"))poll();else{fetch("/api/snapshot").then(r=>r.json()).then(render).catch(()=>{});connect();}

// ---------------------------------------------------------------- 2D 작업장 (2026-12-15 chan)
// 평탄화 단면: 인도 x(벽 354.6 → 659.4) vs 날 끝 z. 잰 점 = 재는 동안 날 끝이 가장 낮게 내려간 곳 (HMI 와 같은 근사)
function sd(a){if(a.length<2)return null;const m=a.reduce((x,y)=>x+y,0)/a.length;return Math.sqrt(a.reduce((x,y)=>x+(y-m)**2,0)/a.length);}
function draw_sec(c,s){
 const cv=$("cv_sec"), g=cv.getContext("2d"), W=cv.width, H=cv.height, L=c.layout, fz=L.floor_z;
 // 12-16 사용자 "전부 3배로 통일": 세로 = 가로 mm 당 픽셀 × 고정 배율 (HMI 2D·3D 와 같음). 전엔 높이 24 mm 를 칸에 꽉 채워 9배쯤
 //   12-16 "1배로 줄여달라고 하네": 3 → 1, 12-29 "2배 주고": 1 → 2 (HMI sand_view Z_EX 2 와 같음)
 const ZEX=2, x0=L.flat_x[0]-10, x1=L.flat_x[1]+10, ml=38, mb=22, kx=(W-ml-8)/(x1-x0), zspan=(H-mb-8)/(ZEX*kx), z0=fz-2, z1=z0+zspan;
 const PX=x=>ml+(x1-x)/(x1-x0)*(W-ml-8), PZ=z=>H-mb-(z-z0)/(z1-z0)*(H-mb-8);   // 로봇 쪽 = 오른쪽 (위에서 본 그림과 같게 먼 쪽이 왼쪽)
 g.clearRect(0,0,W,H); g.font="10px sans-serif"; g.fillStyle="#5d6d7e"; g.strokeStyle="#eaecee"; g.lineWidth=1;
 const zst=zspan>120?20:zspan>60?10:zspan>30?5:2;   // 12-16: 1배면 범위가 넓어 눈금 간격도 넓게 for(let z=Math.ceil(z0/zst)*zst;z<=z1;z+=zst){g.beginPath();g.moveTo(ml,PZ(z));g.lineTo(W-8,PZ(z));g.stroke();g.textAlign="right";g.fillText(z.toFixed(0),ml-4,PZ(z)+3);}
 g.textAlign="center"; for(let x=400;x<=650;x+=50)g.fillText(x,PX(x),H-6);
 g.textAlign="left";g.fillText("← 먼 쪽 (x 큼)",ml+2,12);g.textAlign="right";g.fillText("로봇 쪽 →",W-10,12);
 g.fillStyle="#a6acaf"; g.fillRect(ml,PZ(fz),W-ml-8,PZ(z0)-PZ(fz));                              // 바닥
 g.fillStyle="#bdc3c7"; [L.flat_x[0],L.flat_x[1]].forEach(x=>g.fillRect(PX(x)-3,PZ(fz+20),6,PZ(fz)-PZ(fz+20)));   // 벽
 const pr=c.probe||{}, runs=pr.runs||[], st=[];
 const COL={before:"#e67e22",after:"#2e86c1"};
 runs.forEach(r=>{const pts=(r.pts||[]).filter(p=>p.z!=null).sort((a,b)=>a.x-b.x); if(!pts.length)return;
  g.strokeStyle=COL[r.tag]||"#7f8c8d"; g.lineWidth=2; g.beginPath(); pts.forEach((p,i)=>i?g.lineTo(PX(p.x),PZ(p.z)):g.moveTo(PX(p.x),PZ(p.z))); g.stroke();
  g.fillStyle=COL[r.tag]||"#7f8c8d"; pts.forEach(p=>{g.beginPath();g.arc(PX(p.x),PZ(p.z),3,0,7);g.fill();});
  const zs=pts.map(p=>p.z); st.push(`${r.tag=="before"?"전":"후"} σ ${sd(zs)?.toFixed(2)??"-"} mm · 범위 ${(Math.max(...zs)-Math.min(...zs)).toFixed(2)} mm · ${zs.length}점`);});
 if(pr.plan&&pr.plan.sweeps){g.strokeStyle="rgba(39,174,96,.8)";g.lineWidth=1.5;pr.plan.sweeps.forEach(w=>{const y=PZ(w.z);g.beginPath();g.moveTo(PX(w.x0),y);g.lineTo(PX(w.x1),y);g.stroke();
  const d=w.x1>w.x0?1:-1;g.beginPath();g.moveTo(PX(w.x1),y);g.lineTo(PX(w.x1)+6*d,y-3);g.lineTo(PX(w.x1)+6*d,y+3);g.fill();});}
 const t=c.tcp, fy=c.flat&&c.flat.y;
 // 12-16 chan: 다지기 (다짐판). 자리마다 잰 높이: 보라 = 누르기 전, 초록 = 누른 뒤 (↓ 내려앉은 mm), 지금 자리 파란 띠.
 //   다짐판 노드 z 는 판 바닥 → + plate_offset(31.2) 해서 이 단면(TCP·날끝 기준)과 같은 높이로. 손의 판 밑면 = TCP
 const tp=c.tamp; let tinfo="";
 if(tp&&(tp.state!="idle"||(tp.done||[]).length)){
  const off=tp.plate_offset_mm||31.2, dn={}; (tp.done||[]).forEach(d=>dn[d.area+":"+d.spot]=d);
  (tp.xs||[]).forEach((x,i)=>{const d=dn[tp.area+":"+(i+1)], cur=tp.state=="running"&&tp.spot==i+1, a=PX(x+35),b=PX(x-35);
   if(cur){g.fillStyle="rgba(46,134,193,.12)";g.fillRect(a,8,b-a,PZ(z0)-8);}
   g.textAlign="center";
   if(d&&d.z_before!=null){const zb=d.z_before+off, za=d.z_after!=null?d.z_after+off:null;
    g.strokeStyle="#8e44ad";g.lineWidth=2;g.beginPath();g.moveTo(a+2,PZ(zb));g.lineTo(b-2,PZ(zb));g.stroke();
    if(za!=null){g.strokeStyle="#1e8449";g.lineWidth=2.5;g.beginPath();g.moveTo(a+2,PZ(za));g.lineTo(b-2,PZ(za));g.stroke();}
    if(d.settle_mm!=null){g.fillStyle="#1e8449";g.fillText("↓"+d.settle_mm.toFixed(2),(a+b)/2,PZ(za??zb)+12);}}
   else if(d){g.fillStyle="#c0392b";g.fillText("건너뜀",(a+b)/2,PZ(fz)-6);}});
  if(tp.holding&&t&&t[0]>x0-40&&t[0]<x1+40&&t[2]<z1+40){const zz=Math.min(t[2],z1);g.fillStyle="#7d6608";
   g.fillRect(PX(t[0]+35),PZ(zz)-6,PX(t[0]-35)-PX(t[0]+35),6);g.fillRect(PX(t[0])-3,PZ(zz)-30,6,24);
   if(tp.phase=="press"){g.fillStyle="#a04000";g.font="bold 14px sans-serif";g.fillText("↓",PX(t[0])+14,PZ(zz)-10);g.font="10px sans-serif";}}
  tinfo=" · 다지기 "+(tp.state=="running"?`${tp.area=="lower"?"아래쪽":"위쪽"} ${tp.spot||"-"}/${tp.spots||"-"} 자리`+(tp.phase=="press"&&tp.press_n?` 누르기 ${tp.press_k||0}/${tp.press_n}`:""):tp.state=="done"?"끝":(tp.msg||tp.state));
 }
 if(t&&c.scraper&&t[0]>x0-40&&t[0]<x1+40&&t[2]<z1+40){const zz=Math.min(t[2],z1);g.fillStyle="#2c3e50";g.fillRect(PX(t[0])-2,PZ(zz)-26,4,26);g.beginPath();g.arc(PX(t[0]),PZ(zz),4,0,7);g.fill();}
 $("secinfo").textContent=`${fy!=null?(fy>0?"위쪽":"아래쪽")+" 인도 y "+fy.toFixed(1)+" · ":""}${flatv2(c.flat)}${tinfo}`;
 $("seclg").innerHTML=[["#e67e22","쓸기 전 잰 높이"],["#2e86c1","쓸기 후"],["rgba(39,174,96,.8)","쓸기 (날 z)"],["#2c3e50","지금 날"],["#7d6608","다짐판"],["#8e44ad","누르기 전"],["#1e8449","누른 뒤"],["#a6acaf","바닥 "+fz.toFixed(2)]]
  .map(([b,t2])=>`<span style="background:${b};color:#fff">${t2}</span>`).join("");
 $("secstat").textContent=st.length?st.join("  ·  "):"잰 점 없음 (높이 지도·추이는 HMI ② 탭)";
}
// 12-29 chan: ② 평탄화 v2 (빠른·정밀 모드 없음, 인도마다 최대 N번 쓸기). 인도별: 상태 · 쓺/최대 · 최대 차이
function flatv2(f){
 if(!f)return "평탄화";
 const v=f.v2, lim=f.limit;
 if(!v)return "② 평탄화"+(lim?` · 인도마다 최대 ${lim}번`:"")+" · 대기";
 return Object.entries(v).map(([k,r])=>{
  const nm=k=="upper"?"위쪽":"아래쪽", L=r.limit||lim;
  const h={run:r.phase=="sweep"?"쓸기 중":"판정·길 계산",pass:"합격",fail:"불합격",ended:"끝 · 판정은 양쪽 끝나면"}[r.state]||"대기";
  return `② ${nm} ${h} · 쓸기 ${r.strokes??0}${L?"/"+L:""}${r.worst_mm!=null?" · 최대 차이 "+Number(r.worst_mm).toFixed(1)+" mm":""}`;
 }).join("  |  ");
}

// ---------------------------------------------------------------- 3장씩 쌓는 적재대 (12-30 chan, HMI StockView.paint_piles · protocol.piles_summary 와 같은 계산)
function main_pile(ps){let b=null;(ps||[]).forEach(p=>{if((p.layers||0)>1&&(p.where||"rack")=="rack"&&(!b||(p.layers||0)>(b.layers||0)))b=p;});return b;}
function pile_lines(p){const ln=p.lines||[];return ln.length&&ln.every(x=>Number.isInteger(x))?ln:[0,0,0].map(()=>p.layers|0);}
function pile_tops(p){const t=(p.angle||0)*Math.PI/180, vx=-Math.sin(t), vy=Math.cos(t), o={};
 (p.blocks||[]).forEach(b=>{const v=(b.x-p.x)*vx+(b.y-p.y)*vy;o[Math.max(0,Math.min(2,Math.round(v/24.5)+1))]=b.defect===true;});return o;}
function piles_sum(ps){const m=main_pile(ps), lines=m?pile_lines(m):[], stack=m?(m.total|0)||lines.reduce((a,b)=>a+b,0):0, aside=(ps||[]).filter(p=>p!==m);
 const rack=aside.filter(p=>(p.where||"rack")=="rack").reduce((a,p)=>a+(p.total|0),0), road=aside.filter(p=>p.where=="road").reduce((a,p)=>a+(p.total|0),0);
 const bad=(ps||[]).reduce((a,p)=>a+(p.blocks||[]).filter(b=>b.defect===true).length,0);
 return {layers:lines.length?Math.max(...lines):0,lines,stack,rack,road,bad,total:stack+rack+road,m};}
function pile_text(ps){const q=piles_sum(ps);return (q.lines.length?`적재대 ${q.layers}층 (줄별 ${q.lines.join(", ")}장)`:"적재대 더미 없음")
 +(q.rack||q.road?" · 꺼내 둔 블록 "+[q.rack?`판 ${q.rack}장`:"",q.road?`도로 ${q.road}장`:""].filter(x=>x).join(" · "):"")+(q.bad?` · 맨 위 불량 ${q.bad}장`:"")+` · 모두 ${q.total}장`;}
function pile_html(ps,measuring){const q=piles_sum(ps), tops=q.m?pile_tops(q.m):{}, cap=Math.max(q.layers,3);
 let h=`<div class="piles"><div class="pmain"><b>적재대 ${q.layers}층 · ${q.stack}장${measuring?" · 재는 중":""}</b><div class="pcols">`;
 h+=`<div class="pnum">${Array.from({length:cap},(_,k)=>`<i>${cap-k}층</i>`).join("")}</div>`;
 (q.lines.length?q.lines.slice(0,3):[0,0,0]).forEach((n,i)=>{h+=`<div class="pcol"><div class="pst" style="--cap:${cap}">`;
  for(let k=0;k<n;k++)h+=`<span class="${k==n-1&&tops[i]===true?"bad":k%2?"lt":""}"></span>`;
  h+=`</div><small>${i+1}줄 ${n}장${tops[i]===true?" · 불량":""}</small></div>`;});
 h+=`</div></div><div class="paside"><b>꺼내 둔 블록</b>`;
 [["판",q.rack],["도로",q.road]].forEach(([nm,n])=>{h+=`<div>${nm} ${n}장</div><div class="pbox">${"<span></span>".repeat(Math.min(n,9))}</div>`;});
 return h+`<div class="${q.bad?"WARN":""}" style="font-weight:700">모두 ${q.total}장${q.bad?`<br>맨 위 불량 ${q.bad}장`:""}</div></div></div>`;}
// ---------------------------------------------------------------- ② 평탄화 높이 지도 (12-30 chan, 사용자 "웹에 높이 지도 넣고")
// HMI flat_v2.Flat2DV2 와 같은 그림: 색 = 목표와 차이 (파랑 낮음 · 흰 목표 · 주황 높음, ±3 mm), 0.5 mm 등고선, 굵은 선 = 목표 높이,
//   왼쪽 = 로봇 쪽 (u 작음), 위 = 먼 쪽 (v 큼), 보라 화살표 = 다음 쓸기. 쓰는 동안은 예상 지도(expect), 찍으면 그 지도로.
//   아래: 지금 인도의 가운데 줄 단면 (높이 2배, HMI sand_view Z_EX 와 같음) · 최대 차이 추이.
const FV_RANGE=3, FV_STEP=0.5, FV_UP=8, FV_ZEX=2, FV_COL={wait:"#95a5a6",run:"#e67e22",pass:"#28b463",fail:"#c0392b",ended:"#5d6d7e"};
function diff_rgb(d){if(d==null)return [127,140,141];const t=Math.max(-1,Math.min(1,d/FV_RANGE));
 if(t<0){const a=-t;return [255-214*a,255-127*a,255-70*a];}return [255-25*t,255-129*t,255-221*t];}
function fv_local(g,x,y){const r=g.yaw*Math.PI/180, c=Math.cos(r), s_=Math.sin(r), dx=x-g.center[0], dy=y-g.center[1];
 return [c*dx+s_*dy+g.length/2, -s_*dx+c*dy+g.width/2];}
function fv_sample(d,fu,fv){const nu=d.length, nv=d[0].length, u=Math.max(0,Math.min(nu-1,fu)), v=Math.max(0,Math.min(nv-1,fv)), i=Math.min(nu-2,Math.floor(u)), j=Math.min(nv-2,Math.floor(v));
 if(nu<2||nv<2)return d[0][0];const a=u-i, b=v-j, q=(ii,jj)=>d[ii][jj];
 const vs=[q(i,j),q(i+1,j),q(i,j+1),q(i+1,j+1)]; if(vs.some(x=>x==null)){const k=vs.filter(x=>x!=null);return k.length?k.reduce((x,y)=>x+y,0)/k.length:null;}
 return (1-a)*(1-b)*vs[0]+a*(1-b)*vs[1]+(1-a)*b*vs[2]+a*b*vs[3];}
const fvCache=new WeakMap();
function fv_image(m){if(fvCache.has(m))return fvCache.get(m);
 const d=m.d, nu=d.length, nv=nu?d[0].length:0; if(!nu||!nv)return null;
 const W=nu*FV_UP, H=nv*FV_UP, z=new Float32Array(W*H), c=document.createElement("canvas"); c.width=W; c.height=H;
 for(let y=0;y<H;y++)for(let x=0;x<W;x++){const v=fv_sample(d,(x+.5)/FV_UP-.5,(H-1-y+.5)/FV_UP-.5);z[y*W+x]=v==null?NaN:v;}
 const g=c.getContext("2d"), im=g.createImageData(W,H);
 for(let y=0;y<H;y++)for(let x=0;x<W;x++){const k=y*W+x, v=z[k], lv=Math.floor(v/FV_STEP);
  let rgb=diff_rgb(isNaN(v)?null:v);
  const nb=[x>0?z[k-1]:v,y>0?z[k-W]:v];
  if(!isNaN(v)&&nb.some(n=>!isNaN(n)&&(n>=0)!=(v>=0)))rgb=[60,60,60];                       // 목표 높이 선 (굵게)
  else if(!isNaN(v)&&nb.some(n=>!isNaN(n)&&Math.floor(n/FV_STEP)!=lv))rgb=rgb.map(q=>q*0.72); // 0.5 mm 등고선
  im.data.set([rgb[0],rgb[1],rgb[2],255],4*k);}
 g.putImageData(im,0,0); fvCache.set(m,c); return c;}
function fv_arrow(g,a,b,col){const dx=b[0]-a[0], dy=b[1]-a[1], L=Math.hypot(dx,dy)||1, ux=dx/L, uy=dy/L;
 g.strokeStyle=col; g.fillStyle=col; g.lineWidth=3; g.beginPath(); g.moveTo(a[0],a[1]); g.lineTo(b[0]-ux*8,b[1]-uy*8); g.stroke();
 g.beginPath(); g.moveTo(b[0],b[1]); g.lineTo(b[0]-ux*12-uy*6,b[1]-uy*12+ux*6); g.lineTo(b[0]-ux*12+uy*6,b[1]-uy*12-ux*6); g.closePath(); g.fill();}
function draw_flatmap(c){
 const cv=$("cv_sec"), g=cv.getContext("2d"), W=cv.width, H=cv.height, f=c.flat||{}, v=f.v2||{}, lim=f.limit;
 const names=["upper","lower"].filter(k=>v[k]), NM={upper:"위쪽 인도",lower:"아래쪽 인도"};
 const cur=names.find(k=>v[k].state=="run")||names.find(k=>v[k].map)||names[0];
 g.clearRect(0,0,W,H); g.font="11px sans-serif";
 const secH=118, top=4, mapH=(H-secH-top-10)/Math.max(names.length,1), ml=34;
 names.forEach((k,idx)=>{const r=v[k], m=r.expect||r.map, y0=top+idx*mapH, L=r.limit||lim;
  g.fillStyle=FV_COL[r.state]||"#5d6d7e"; g.font="bold 12px sans-serif"; g.textAlign="left";
  const st={run:r.phase=="sweep"?"쓸기 중":"찍은 지도 판정·길 계산",pass:"합격",fail:"불합격",ended:"끝"}[r.state]||"대기";
  g.fillText(`${NM[k]} · ${st} · 쓸기 ${r.strokes??0}${L?"/"+L:""}${r.worst_mm!=null?" · 최대 차이 "+Number(r.worst_mm).toFixed(1)+" mm":""}${r.expect?" · 예상 (찍으면 실제 값)":""}`,ml,y0+12);
  const bx=ml, by=y0+18, bw=W-ml-8, bh=mapH-24;
  if(!m||!m.d||!m.d.length){g.fillStyle="#d5d8dc";g.fillRect(bx,by,bw,bh);g.fillStyle="#566573";g.textAlign="center";g.fillText("아직 찍은 지도 없음",bx+bw/2,by+bh/2);return;}
  const gm=m.geom, sc=Math.min(bw/gm.length,bh/gm.width), rw=gm.length*sc, rh=gm.width*sc, rx=bx+(bw-rw)/2, ry=by+(bh-rh)/2;
  const img=fv_image(m), nu=m.d.length, nv=m.d[0].length;
  if(img){g.imageSmoothingEnabled=true;g.drawImage(img,rx,ry+rh-nv*m.cell*sc,nu*m.cell*sc,nv*m.cell*sc);}
  g.strokeStyle="#2c3e50";g.lineWidth=1.5;g.strokeRect(rx,ry,rw,rh);
  const P=(x,y)=>{const [u,w]=fv_local(gm,x,y);return [rx+u*sc,ry+rh-w*sc];};
  if(k==cur){g.strokeStyle="rgba(27,79,114,.35)";g.setLineDash([4,3]);g.beginPath();g.moveTo(rx,ry+rh/2);g.lineTo(rx+rw,ry+rh/2);g.stroke();g.setLineDash([]);}
  if(r.next){const a=P(r.next[0],r.next[1]), b=P(r.next[2],r.next[3]); fv_arrow(g,a,b,"#8e44ad");
   g.fillStyle="#6c3483";g.font="bold 11px sans-serif";g.textAlign="center";g.fillText("다음 쓸기",(a[0]+b[0])/2,(a[1]+b[1])/2-8);}
  const t=c.tcp; if(t&&c.scraper){const q=P(t[0],t[1]); if(q[0]>=rx-6&&q[0]<=rx+rw+6&&q[1]>=ry-6&&q[1]<=ry+rh+6){g.fillStyle="#f1c40f";g.strokeStyle="#7d6608";g.lineWidth=1.5;g.beginPath();g.arc(q[0],q[1],6,0,7);g.fill();g.stroke();}}
  g.save();g.fillStyle="#5d6d7e";g.font="10px sans-serif";g.translate(bx-6,ry+rh/2);g.rotate(-Math.PI/2);g.textAlign="center";g.fillText("◀ 로봇 쪽 = 왼쪽",0,0);g.restore();});
 // 가운데 줄 단면 (높이 2배)
 const r=v[cur]||{}, m=r.expect||r.map, sy=H-secH, sx0=ml, sw=W-ml-8;
 g.fillStyle="#5d6d7e";g.font="bold 11px sans-serif";g.textAlign="left";g.fillText(`${NM[cur]||""} 가운데 줄 단면 (높이 ${FV_ZEX}배)`,sx0,sy+10);
 if(m&&m.d&&m.d.length){const nu=m.d.length, j=Math.floor(m.d[0].length/2), kx=sw/(nu*m.cell), kz=kx*FV_ZEX, zc=sy+16+(secH-46)/2;
  const lim_=(secH-46)/2/kz;
  g.strokeStyle="#eaecee";g.lineWidth=1;[-1,1].forEach(q=>{const yy=zc-q*Math.min(lim_,2)*kz;g.beginPath();g.moveTo(sx0,yy);g.lineTo(sx0+sw,yy);g.stroke();});
  g.strokeStyle="#1b4f72";g.setLineDash([5,3]);g.beginPath();g.moveTo(sx0,zc);g.lineTo(sx0+sw,zc);g.stroke();g.setLineDash([]);
  g.fillStyle="#7f8c8d";g.font="10px sans-serif";g.textAlign="right";g.fillText("목표",sx0-3,zc+3);
  g.fillStyle="rgba(214,137,16,.25)";g.strokeStyle="#b9770e";g.lineWidth=2;g.beginPath();let st=false;
  for(let i=0;i<nu;i++){const d=m.d[i][j]; if(d==null)continue; const x=sx0+(i+.5)*m.cell*kx, y=zc-Math.max(-lim_,Math.min(lim_,d))*kz; st?g.lineTo(x,y):(g.moveTo(x,y),st=true);}
  g.stroke();
  g.fillStyle="#5d6d7e";g.textAlign="left";g.fillText("◀ 로봇 쪽",sx0,sy+secH-18);g.textAlign="right";g.fillText("먼 쪽 ▶",sx0+sw,sy+secH-18);}
 const tr=r.trend||[]; g.fillStyle="#17202a";g.font="11px sans-serif";g.textAlign="left";
 g.fillText(tr.length?"최대 차이 추이: "+tr.slice(-8).map(([n,w])=>`${n}회 ${w.toFixed(1)}`).join(" → ")+" mm":"최대 차이 추이: 찍은 지도가 오면",sx0,H-4);
 $("secinfo").textContent=flatv2(f)+(c.tamp&&c.tamp.state=="running"?` · 다지기 ${c.tamp.area=="lower"?"아래쪽":"위쪽"} ${c.tamp.spot||"-"}/${c.tamp.spots||"-"} 자리`:"");
 $("seclg").innerHTML=`<span style="background:linear-gradient(90deg,rgb(41,128,185),#fff,rgb(230,126,34));color:#17202a">-${FV_RANGE} · 목표 · +${FV_RANGE} mm</span>`
  +[["#3c3c3c","목표 높이 선"],["#8e44ad","다음 쓸기"],["#f1c40f","날 (스크래퍼)"],["#b9770e","단면"]].map(([b,t2])=>`<span style="background:${b};color:${b=="#f1c40f"?"#17202a":"#fff"}">${t2}</span>`).join("")
  +`<span style="background:#eaecee;color:#17202a">등고선 ${FV_STEP} mm</span>`;
 $("secstat").textContent="";
}
