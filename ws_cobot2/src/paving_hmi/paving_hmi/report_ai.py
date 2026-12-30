"""DB 기록으로 시공 보고서 쓰기 (12-28 chan, 사용자 "제미나이 api로 보고서 작성하게 하자 db에 저장한걸로 기반해서").

흐름: DB(읽기 전용) → db_view 의 파트별 지표·최근 줄을 '사실 목록' 글로 → Gemini 가 그 사실만으로 보고서 본문(Markdown)
      → 끝에 코드가 만든 '부록: DB 지표 원본'을 붙여 저장 (~/c1_logs/reports). 숫자는 부록과 맞춰 볼 수 있음.
키: GEMINI_API_KEY (환경 변수 또는 .env, tts 와 같은 .env 위치). 키가 없거나 호출이 실패하면 규칙 보고서(지표 요약만)로.
모델: PAVING_GEMINI_MODEL (기본 gemini-3.8-flash). 3.5 이후 모델은 temperature 를 무시하므로 넣지 않음.
SDK: gemini.py (generate_content). 12-28 실측: interactions.create 는 20 s 안에 답 없음, generate_content 는
     gemini-3.8-flash 504 시간 초과 · gemini-3.5-flash-lite 1.15 s → REPORT 모델이 실패하면 FAST 로 한 번 더.
"""
import datetime
import os
import re
import sqlite3
import time

from paving_hmi import db_view as DV

from paving_hmi import gemini as _G

MODEL = _G.REPORT
TIMEOUT_S = 60.0        # 모델 한 번 기다리는 시간 (12-29: 30 s 에서 504 시간 초과)
RETRY = 3               # 서버 혼잡(503·429)이면 같은 모델로 최대 3번
BACKOFF_S = 2.0         # 다시 보내기 전 기다림 2 s, 4 s


def busy(e):
    """서버가 잠깐 바쁜 오류 (다시 보내면 될 수 있음). 시간 초과(504)·키 오류는 아님 → 다음 모델로."""
    t = f"{type(e).__name__} {e}"
    return any(k in t for k in ("503", "UNAVAILABLE", "overloaded", "429", "RESOURCE_EXHAUSTED"))
REPORT_DIR = os.path.expanduser(os.environ.get("PAVING_REPORT_DIR", "~/c1_logs/reports"))
ROWS_PER_PART = 15
CELL_MAX = 80

SYSTEM = """너는 도로 블록 포설 로봇(두산 M0609 협동로봇) 시공 현장의 기록 담당이다.
아래 '사실 목록'은 로봇 작업 DB 에서 뽑은 것이다. 이것만 근거로 한국어 시공 보고서를 Markdown 으로 써라.
규칙:
- 사실 목록에 없는 숫자·원인·이름을 지어내지 마라. 모르면 "기록 없음"이라고 써라.
- 숫자는 사실 목록의 값을 그대로 옮겨라 (반올림·환산 금지).
- 원인을 추정할 때는 "~로 보임(추정)"이라고 표시하고 근거가 된 기록을 함께 적어라.
- 제목·공사 정보 표·자재 표는 이미 앞에 있으니 쓰지 마라. 아래 구성만 (# 제목 없이 ## 부터):
  ## 1. 작업 개요 (기간·결과 한두 줄) / ## 2. 공정별 결과 (평탄화·다짐·설치·검사·재고) /
  ## 3. 품질 (블록 불량률·단차 검사 합격률·문제 칸) / ## 4. 알람·정지·안전 (알람, CCTV 접근) /
  ## 5. 시간 (걸린 시간·남은 시간 예측 오차) / ## 6. 특이사항·개선할 점 (기록에 근거한 것만, 3개 이내)
- 표는 꼭 필요한 곳에만, 짧게. 전체 2쪽 이내.
"""


api_key = _G.api_key
mask = _G.mask


def plain(s):
    return re.sub(r"<[^>]+>", "", str(s))


def _cell(v):
    if v is None:
        return ""
    s = f"{v:.3g}" if isinstance(v, float) else str(v)
    s = s.replace("\n", " ").replace("|", "/")
    return s if len(s) <= CELL_MAX else s[:CELL_MAX] + "…"


def summaries(con, rid=None):
    """[(파트 이름, 지표 글)] — 코드가 계산한 값 (부록·규칙 보고서에 씀)."""
    return [(name, plain(fn(con, rid, 1)[0])) for name, fn in DV.PARTS]


def facts(con, rid=None, rows=ROWS_PER_PART):
    """Gemini 에 보낼 사실 목록. 파트마다 지표 한 줄 + 최근 rows 줄 (긴 칸은 자름)."""
    out = [f"대상: {'작업 ' + str(rid) if rid is not None else '전체 작업'} · 만든 시각 {datetime.datetime.now():%Y-%m-%d %H:%M}"]
    for name, fn in DV.PARTS:
        summ, cols, data = fn(con, rid, rows)
        out.append(f"\n[{name}] {plain(summ)}")
        if data:
            out.append(" | ".join(cols))
            out.extend(" | ".join(_cell(v) for v in r) for r in data[:rows])
    return "\n".join(out)


def rule_report(summ, rid=None, why=""):
    lines = ["# 시공 보고서 (자동 요약)", "",
             f"- 대상: {'작업 ' + str(rid) if rid is not None else '전체 작업'}",
             f"- 자동 요약: AI 문장 없이 DB 지표만 정리함{(' — ' + why) if why else ''}", ""]
    lines += [f"## {name}\n{s}\n" for name, s in summ]
    return "\n".join(lines)


def appendix(summ):
    return "\n".join(["", "---", "## 부록: DB 지표 원본 (코드 계산)", ""] + [f"- **{n}**: {s}" for n, s in summ])


class Reporter:
    """write(facts_text) → (본문 Markdown | None, how). 12-28 chan: gemini.Gemini 로 (REPORT 모델, 실패하면 FAST 로 한 번 더).
    client 를 넘기면 그걸 씀 (시험용 가짜: models.generate_content)."""

    sleep = staticmethod(time.sleep)

    def __init__(self, key=None, client=None):
        from paving_hmi import gemini as G
        self.key = key
        self.g = G.Gemini(key, client, timeout_s=TIMEOUT_S)   # 12-29: 30 → 60 s (보고서 모델 504 시간 초과)

    def ready(self):
        return self.g.ready()

    def write(self, facts_text):
        from paving_hmi import gemini as G
        if not self.ready():
            return None, "GEMINI_API_KEY 없음"
        why = ""
        for model in dict.fromkeys((MODEL, G.FAST)):      # 같은 모델이면 한 번만
            for k in range(RETRY):
                try:
                    text = self.g.ask("사실 목록:\n" + facts_text, system=SYSTEM, model=model)
                    if text:
                        return text, f"gemini ({model})"
                    why = "Gemini 빈 답"
                    break
                except Exception as e:      # 네트워크·키·시간 초과 → 다음 모델, 끝나면 규칙 보고서
                    why = f"Gemini 실패: {mask(e, self.key)[:200]}"
                    if not busy(e) or k == RETRY - 1:
                        break
                    self.sleep(BACKOFF_S * 2 ** k)   # 12-29: 503·429 (서버 혼잡) 은 2 s → 4 s 뒤 같은 모델로 다시
        return None, why


# ---------------------------------------------------------------- 작업완료보고서 서식 머리 (12-28 chan)
# 사용자 "작업완료보고서(서식).hwp 이건 됨?" → "그냥 .md로 만들자... 저거는 참고자료로", "사진도 넣지마".
#   12-30 사용자 "보고서에 넣고" → 공정 사진(stage_photos)만 '붙임 3' 으로 넣음 (form_photos).
#   한글 서식의 칸 순서만 따름 (회사·사람 이름·주소는 안 넣음, 공사명은 PAVING_REPORT_TITLE, 보고자는 빈칸). 숫자는 모두 DB 에서 코드가.
BLOCK_M2 = 0.075 * 0.024          # 블록 윗면 75 × 24 mm (pattern.BLOCK_L·BLOCK_W, 모형)
TITLE = os.environ.get("PAVING_REPORT_TITLE", "보도블록 포설 로봇 시공")


def _patterns(plan_json):
    import json
    try:
        pl = json.loads(plan_json or "null") or {}
    except ValueError:
        return "-"
    p = pl.get("patterns") or {}
    if p:
        return ", ".join(f"{'위쪽' if k == 'upper' else '아래쪽'} 인도 {v.get('id')}번" for k, v in p.items())
    return str(pl.get("pattern") or "-")


def _cell(v):
    return "" if v is None else str(v).replace("|", "/").replace("\n", " ")


def form_head(con, rid=None):
    """서식 앞부분 Markdown: 제목 · 보고 문장 · 공사 정보 표 · 사용자재 표 · 붙임(칸별 결과·알람). rid 없으면 가장 최근 작업."""
    q = "SELECT id, started_at, ended_at, result, plan, ok, fail, skip, duration_s FROM runs "
    r = con.execute(q + "WHERE id = ?", (rid,)).fetchone() if rid is not None else \
        con.execute(q + "ORDER BY id DESC LIMIT 1").fetchone()
    out = ["# 작 업 완 료 보 고 서", "", f"{TITLE} 작업완료 현황을 아래와 같이 보고합니다.", "",
           f"{datetime.date.today():%Y년 %m월 %d일} · 보고자: ____________ (인)", ""]
    if r is None:
        return "\n".join(out + ["(작업 기록 없음)", ""])
    rid, ok = r[0], r[5] or 0
    total = con.execute("SELECT COALESCE(SUM(ok), 0) FROM runs WHERE id <= ?", (rid,)).fetchone()[0]
    bad = drop = 0
    if DV.has_table(con, "block_defects"):
        bad, drop = con.execute("SELECT COALESCE(SUM(judge='불량'),0), COALESCE(SUM(action='버림'),0) FROM block_defects "
                                "WHERE run_id = ?", (rid,)).fetchone()
    st, en = (r[1] or "")[:19], (r[2] or "")[:19]
    out += ["| 공사지시일 (문서번호) | 공사착수일 | 공사완료일 | 작업면적 (㎡) | 작업누계 (㎡) |",
            "|---|---|---|---|---|",
            f"| {st[:10]} (RUN-{rid}) | {st} | {en or '진행 중'} | {ok * BLOCK_M2:.4f} | {total * BLOCK_M2:.4f} |", "",
            "**사용자재 현황**", "",
            "| 자재명 | 규격 | 수량 (장) | 불량 / 버림 (장) |", "|---|---|---|---|",
            f"| 보도블록 | 75 × 24 mm · {_patterns(r[4])} | {ok} | {bad or 0} / {drop or 0} |", "",
            f"결과: {r[3] or '-'} · 완료 {ok} · 실패 {r[6] or 0} · 건너뜀 {r[7] or 0} · 걸린 시간 "
            f"{'-' if r[8] is None else f'{r[8] / 60:.1f}'}분", "",
            "붙임 1. 칸별 시공 결과 · 2. 알람 · 3. 공정 사진 (보고서 끝)", ""]
    return "\n".join(out)


def form_attach(con, rid=None):
    """붙임: 칸별 설치·단차, 알람 (Markdown 표)."""
    r = con.execute("SELECT id FROM runs WHERE id = ?", (rid,)).fetchone() if rid is not None else \
        con.execute("SELECT id FROM runs ORDER BY id DESC LIMIT 1").fetchone()
    if r is None:
        return ""
    rid = r[0]
    out = ["", "---", "## 붙임 1. 칸별 시공 결과", "", "| 설치 순서 | 칸 | 상태 | 단차 (mm) | 판정 |", "|---|---|---|---|---|"]
    rows = con.execute("SELECT install_no, cell, state, dz_mm, judge FROM block_results WHERE run_id = ? "
                       "ORDER BY install_no, cell", (rid,)).fetchall()
    out += [f"| {_cell(a)} | {_cell(b)} | {_cell(c)} | {'' if d is None else f'{d:+.2f}'} | {_cell(e)} |" for a, b, c, d, e in rows] \
        or ["| - | - | 기록 없음 | | |"]
    out += ["", "## 붙임 2. 알람", "", "| 시각 | 코드 | 내용 | 공정 |", "|---|---|---|---|"]
    al = con.execute("SELECT raised_at, code, message, stage FROM alarms WHERE run_id = ? ORDER BY id", (rid,)).fetchall()
    out += [f"| {_cell((a or '')[11:19])} | {_cell(b)} | {_cell(c)} | {_cell(d)} |" for a, b, c, d in al] or ["| - | - | 알람 없음 | |"]
    return "\n".join(out)


MOMENT_ORDER = (("start", "시작"), ("mid", "하는 중"), ("done", "완료"))
PHOTO_W = 240           # 보고서 사진 폭 [px] (한 줄에 시작·하는 중·완료 세 장)
STAGE_NAMES = ("적재대 확인", "바닥 평탄화", "블록 설치", "단차 검사")


def form_photos(con, rid, photo_dir):
    """12-30 chan (사용자 "보고서에 넣을 사진", "보고서에 넣고"): 붙임 3. 공정 사진 (①~④ 시작·하는 중·완료, 손목 카메라).
    사진은 보고서 옆 폴더 photo_dir 에 복사하고 그 폴더 이름으로 가리킴 → 폴더째 옮겨도 보임.
    그 시공 뒤(다음 시공 전)에 따로 한 ④ 단차 검사 사진(run_id 없음)도 같이. 반환 Markdown ('' 이면 표가 없음)."""
    import shutil
    if not DV.has_table(con, "stage_photos"):
        return ""
    q = "SELECT id, started_at FROM runs "
    r = con.execute(q + "WHERE id = ?", (rid,)).fetchone() if rid is not None else \
        con.execute(q + "ORDER BY id DESC LIMIT 1").fetchone()
    if r is None:
        return ""
    rid, t0 = r
    nxt = con.execute("SELECT started_at FROM runs WHERE id > ? ORDER BY id LIMIT 1", (rid,)).fetchone()
    rows = con.execute("SELECT stage, moment, path, msg, substr(ts, 12, 8), progress FROM stage_photos "
                       "WHERE run_id = ? OR (run_id IS NULL AND ts >= ? AND (? IS NULL OR ts < ?)) ORDER BY id",
                       (rid, t0 or "", nxt[0] if nxt else None, nxt[0] if nxt else None)).fetchall()
    out = ["", "## 붙임 3. 공정 사진", "", "손목 카메라로 공정마다 시작 · 하는 중(진행도 50 % 또는 시작 60초 뒤) · 완료 때 찍은 사진.", ""]
    if not rows:
        return "\n".join(out + ["(공정 사진 기록 없음)", ""])
    folder = os.path.basename(photo_dir)
    out += ["| 공정 | 차례 | " + " | ".join(k for _, k in MOMENT_ORDER) + " |", "|---|---|---|---|---|"]
    rounds = {}                                   # 공정마다 시작이 올 때 새 차례 (④ 양쪽이면 인도마다)
    for stage, moment, path, msg, hms, pct in rows:
        lst = rounds.setdefault(stage, [])
        if moment == "start" or not lst:
            lst.append({})
        lst[-1].setdefault(moment, (path, msg, hms, pct))
    copied = 0
    for stage in sorted(k for k in rounds if k):
        for n, shot in enumerate(rounds[stage], 1):
            cells = []
            for key, ko in MOMENT_ORDER:
                path, msg, hms, pct = shot.get(key, (None, None, None, None))
                if path and os.path.isfile(path):
                    try:
                        os.makedirs(photo_dir, exist_ok=True)
                        name = os.path.basename(path)
                        shutil.copy2(path, os.path.join(photo_dir, name))
                        copied += 1
                        # 원본(640×480)이 그대로 나오면 한 줄에 세 장이 안 들어감 → 폭만 정한 img (MD 보기·HMI 보고서 창 모두 읽음)
                        cells.append(f'<img src="{folder}/{name}" width="{PHOTO_W}" alt="{"①②③④"[stage - 1]} {ko}"><br>{hms}'
                                     + (f" · {pct}%" if pct is not None else ""))
                        continue
                    except OSError as e:
                        msg = f"사진 복사 실패: {e}"
                elif path:
                    msg = "사진 파일 없음 (지워졌거나 다른 PC)"
                cells.append(_cell(msg) if msg else ("-" if key not in shot else "사진 없음"))
            name = f"{'①②③④'[stage - 1]} {STAGE_NAMES[stage - 1]}" if 1 <= stage <= 4 else str(stage)
            out.append(f"| {name} | {n} | " + " | ".join(cells) + " |")
    out += ["", f"사진 {copied}장 · 폴더 {folder}/ (보고서 파일과 같은 곳)", ""]
    return "\n".join(out)


def _strip_h1(text):
    lines = (text or "").splitlines()
    return "\n".join(lines[1:] if lines and lines[0].startswith("# ") else lines).strip()


def make_report(db_path, rid=None, reporter=None, out_dir=REPORT_DIR):
    """보고서를 만들어 저장. 반환: (경로, Markdown, how)."""
    tag = f"run{rid}" if rid is not None else "all"
    stamp = f"{datetime.datetime.now():%Y%m%d_%H%M%S}"
    path = os.path.join(out_dir, f"report_{tag}_{stamp}.md")
    con = sqlite3.connect(f"file:{db_path}?mode=ro", uri=True, timeout=2.0)
    try:
        summ = summaries(con, rid)
        ftxt = facts(con, rid)
        head, attach = form_head(con, rid), form_attach(con, rid)
        photos = form_photos(con, rid, os.path.join(out_dir, f"report_{tag}_{stamp}_사진"))     # 12-30 chan
    finally:
        con.close()
    reporter = reporter or Reporter(api_key())
    body, how = reporter.write(ftxt)
    main = _strip_h1(body) if body else _strip_h1(rule_report(summ, rid, how))
    md = head + "\n---\n" + main + "\n" + attach + "\n" + photos + "\n" + appendix(summ) + \
        f"\n\n_작성: {how if body else '규칙 요약'} · {datetime.datetime.now():%Y-%m-%d %H:%M:%S}_\n"
    os.makedirs(out_dir, exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write(md)
    return path, md, (how if body else f"규칙 요약 ({how})")
