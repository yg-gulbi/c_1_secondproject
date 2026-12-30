"""DB 열람 창 (12-23 chan, 사용자 "DB 열람 버튼 하나 만들어놔라, HMI에도").

12-24 chan (사용자 "DB 저렇게 만들지 말고 파트별로 각각 표시, 불량률까지 같이 / 버튼으로 전체 기록 확인, 부분 csv"):
  탭 = 파트별 (실행 요약 · 자재·블록 불량 · 평탄화 · 다짐 · 설치 · 검사 · 알람·명령). 탭 위에 그 파트 지표(불량률·성공률·합격률 등).
  [전체 기록] 버튼 = DB 표 그대로 보기. [이 표 CSV] = 지금 보는 탭만, [전체 CSV] = 모든 탭을 폴더에 파일 하나씩.
  작업(run) 번호로 거르기. 읽기 전용 (기록 중인 DB 를 막지 않게 mode=ro).
12-28 chan (사용자 "db에 추가하고 hmi db 열람에도"): 탭 더함 — 재고 측정 · 평탄화 높이 지도 · 검사 회차(재검사 이력) ·
  음성 안내 · 남은 시간·중단 지점. 예전 DB 처럼 표가 없으면 "아직 없음"만 보여 줌.
지표 계산은 Qt 없이 part_* 함수 (시험: test/test_db_view.py).
"""
import csv
import os
import re
import sqlite3

import threading

from PyQt5.QtCore import Qt, pyqtSignal
from PyQt5.QtWidgets import (QComboBox, QDialog, QFileDialog, QHBoxLayout, QHeaderView, QLabel, QPushButton, QSpinBox,
                             QTableWidget, QTableWidgetItem, QTabWidget, QTextBrowser, QVBoxLayout, QWidget)

DEFAULT_DB = os.path.expanduser("~/ws_cobot_pjt/paving_logs/paving.db")
TABLES = [("runs", "작업(run)"), ("alarms", "알람"), ("events", "이벤트·로그"), ("block_results", "블록 결과"),
          ("cycle_times", "공정 시간"), ("block_defects", "블록 불량"), ("robot_samples", "로봇 값 (10 Hz)"),
          ("stock_counts", "재고 측정"), ("flat_maps", "평탄화 높이 지도"), ("inspect_rounds", "검사 회차"),
          ("announcements", "음성 안내"), ("eta_results", "남은 시간 결과"), ("resume_points", "중단 지점"),
          ("cctv_events", "CCTV 접근"), ("repairs", "부분 보수"), ("stock_photos", "재고 사진"), ("stage_photos", "공정 사진"),   # 12-28 chan, 12-30 공정 사진
          ("flat_runs", "평탄화 인도별 결과"), ("flat_measures", "평탄화 찍기마다"), ("flat_strokes", "평탄화 쓸기마다"),
          ("tamp_spots", "다지기 자리마다"), ("inspect_joints", "단차 줄눈마다"), ("task_actions", "작업 동작·재시도"),
          ("user_sessions", "로그인 세션")]                                                         # 12-29 chan
FLAT_NODES = ("paving_flat", "paving_scraper", "scraper_pick", "scraper_sweep")


def pct(a, b):
    return f"{100.0 * a / b:.1f}%" if b else "-"


def has_table(con, t):
    return bool(con.execute("SELECT 1 FROM sqlite_master WHERE type='table' AND name=?", (t,)).fetchone())


def _run(rid, col="run_id"):
    return (f" AND {col} = ?", [rid]) if rid is not None else ("", [])


# ---------------------------------------------------------------- 파트별 (반환: 지표 문구, 칸 이름, 줄)
def part_runs(con, rid=None, lim=500):
    """실행마다 한 줄: 패턴·설치 성공률·블록 불량률·검사 합격률·알람 수."""
    import json
    w, a = _run(rid, "id")
    rows = []
    for r in con.execute(f"SELECT id, started_at, ended_at, result, duration_s, plan, ok, fail, skip FROM runs "
                         f"WHERE 1=1{w} ORDER BY id DESC LIMIT ?", a + [lim]).fetchall():
        try:
            pl = json.loads(r[5] or "null") or {}
        except ValueError:
            pl = {}
        pats = ", ".join(f"{'위' if k == 'upper' else '아래'} {v.get('id')}" for k, v in (pl.get("patterns") or {}).items()) \
            or str(pl.get("pattern") or "")
        d = defect_counts(con, r[0])
        j = judge_counts(con, r[0])
        n_al = con.execute("SELECT COUNT(*) FROM alarms WHERE run_id = ?", (r[0],)).fetchone()[0]
        done = (r[6] or 0) + (r[7] or 0) + (r[8] or 0)
        rows.append((r[0], (r[1] or "")[:19], r[3] or "", None if r[4] is None else round(r[4] / 60, 1), pats,
                     r[6], r[7], r[8], pct(r[6] or 0, done), pct(d["불량"], d["불량"] + d["정상"]),
                     pct(j["pass"], j["judged"]), n_al))
    n = len(rows)
    tot = con.execute(f"SELECT COUNT(*), SUM(ok), SUM(fail), SUM(skip), AVG(duration_s) FROM runs WHERE 1=1{w}", a).fetchone()
    d, j = defect_counts(con, rid), judge_counts(con, rid)
    allp = (tot[1] or 0) + (tot[2] or 0) + (tot[3] or 0)
    summ = (f"실행 {tot[0]}회 · 평균 {((tot[4] or 0) / 60):.1f}분 · 설치 성공률 {pct(tot[1] or 0, allp)} · "
            f"블록 불량률 {pct(d['불량'], d['불량'] + d['정상'])} · 검사 합격률 {pct(j['pass'], j['judged'])}")
    cols = ["실행", "시작", "결과", "걸린 분", "패턴", "완료", "실패", "건너뜀", "설치 성공률", "블록 불량률", "검사 합격률", "알람"]
    return summ + ("" if n else " (기록 없음)"), cols, rows


def defect_counts(con, rid=None):
    out = {"불량": 0, "정상": 0, "재확인": 0, "버림": 0}
    if not has_table(con, "block_defects"):
        return out
    w, a = _run(rid)
    for judge, act, n in con.execute(f"SELECT judge, action, COUNT(*) FROM block_defects WHERE 1=1{w} GROUP BY judge, action", a):
        out[judge] = out.get(judge, 0) + n
        if act == "버림":
            out["버림"] += n
    return out


def part_defects(con, rid=None, lim=500):
    """자재·블록 불량: 불량률 = 불량 / (불량 + 정상), 재확인은 따로. 칸별 불량률."""
    cols = ["시각", "실행", "칸", "층", "판정", "방법", "점수", "조치", "사진", "메모"]
    if not has_table(con, "block_defects"):
        return "블록 불량 기록 표가 아직 없음 (불량 판정 노드가 /paving/block_defect 를 보내면 생김)", cols, []
    w, a = _run(rid)
    d = defect_counts(con, rid)
    per = []
    for slot, bad, n in con.execute(f"SELECT slot, SUM(judge='불량'), SUM(judge IN ('불량','정상')) FROM block_defects "
                                    f"WHERE slot IS NOT NULL{w} GROUP BY slot ORDER BY slot", a):
        per.append(f"{slot}번 {pct(bad or 0, n or 0)}")
    stock = con.execute(f"SELECT COUNT(*) FROM events WHERE kind='node' AND message LIKE '[%paving_task] 적재대:%'{w}", a).fetchone()[0]
    summ = (f"판정 {d['불량'] + d['정상'] + d['재확인']}개 · 불량 {d['불량']} · 정상 {d['정상']} · 재확인 {d['재확인']} · "
            f"<b>불량률 {pct(d['불량'], d['불량'] + d['정상'])}</b> · 버림 {d['버림']}"
            + (f" · 칸별 불량률 {', '.join(per)}" if per else "") + f" · 적재대 측정 {stock}회")
    rows = con.execute(f"SELECT ts, run_id, slot, layer, judge, method, score, action, image, msg FROM block_defects "
                       f"WHERE 1=1{w} ORDER BY id DESC LIMIT ?", a + [lim]).fetchall()
    return summ, cols, rows


def _events(con, rid, lim, cond, args=()):
    w, a = _run(rid)
    return con.execute(f"SELECT ts, run_id, level, kind, message FROM events WHERE ({cond}){w} ORDER BY id DESC LIMIT ?",
                       list(args) + a + [lim]).fetchall()


def _count(con, rid, cond, args=()):
    w, a = _run(rid)
    return con.execute(f"SELECT COUNT(*) FROM events WHERE ({cond}){w}", list(args) + a).fetchone()[0]


def _stage_time(con, rid, name):
    w, a = _run(rid)
    r = con.execute(f"SELECT COUNT(*), AVG(duration_s) FROM cycle_times WHERE kind='stage' AND name=? "
                    f"AND duration_s IS NOT NULL{w}", [name] + a).fetchone()
    return r[0], r[1]


def part_flat(con, rid=None, lim=500):
    node = " OR ".join(f"message LIKE '[%{n}]%'" for n in FLAT_NODES)
    cond = f"kind='flat' OR (kind='node' AND ({node}))"
    n, avg = _stage_time(con, rid, "바닥 평탄화")
    warn = _count(con, rid, f"({cond}) AND level IN ('WARN','ERROR')")
    summ = f"평탄화 {n}번 · 평균 {(avg or 0) / 60:.1f}분 · 경고·오류 {warn}건"
    if not has_table(con, "flat_runs"):
        return summ, ["시각", "실행", "수준", "종류", "내용"], _events(con, rid, lim, cond)
    # 12-29 chan: v2 인도별 결과 (flat_runs) 를 위에, 로그는 아래
    w, a = _run(rid)
    k, ok, st, wst, tk = con.execute(f"SELECT COUNT(*), COALESCE(SUM(passed), 0), AVG(strokes), AVG(worst_mm), AVG(took_s) "
                                     f"FROM flat_runs WHERE 1=1{w}", a).fetchone()
    if has_table(con, "flat_strokes"):
        ns = con.execute(f"SELECT COUNT(*) FROM flat_strokes WHERE 1=1{w}", a).fetchone()[0]
        nm = con.execute(f"SELECT COUNT(*) FROM flat_measures WHERE 1=1{w}", a).fetchone()[0]
        summ = f"쓸기 {ns}번 · 찍기 {nm}번 · " + summ
        rows_s = con.execute(f"SELECT substr(ts, 1, 19), run_id, 'INFO', '② 쓸기', "
                             f"CASE area WHEN 'lower' THEN '아래쪽 ' ELSE '위쪽 ' END || no || '번째 · (' || ROUND(x0) || ', ' || "
                             f"ROUND(y0) || ') → (' || ROUND(x1) || ', ' || ROUND(y1) || ') · 최대 차이 ' || COALESCE(worst_mm, '-') || "
                             f"' → 예상 ' || COALESCE(expect_mm, '-') || ' mm' FROM flat_strokes WHERE 1=1{w}", a).fetchall()
        rows_m = con.execute(f"SELECT substr(ts, 1, 19), run_id, 'INFO', '② 찍기', "
                             f"CASE area WHEN 'lower' THEN '아래쪽' ELSE '위쪽' END || ' · 쓸기 ' || COALESCE(strokes, 0) || "
                             f"'번 뒤 · 최대 차이 ' || COALESCE(worst_mm, '-') || ' mm' || CASE WHEN map IS NULL THEN '' ELSE ' (지도 저장)' END "
                             f"FROM flat_measures WHERE 1=1{w}", a).fetchall()
    else:
        rows_s = rows_m = []
    if k:
        summ = (f"인도 {k}번 · <b>합격률 {pct(ok, k)}</b> · 평균 쓸기 {st or 0:.1f}번 · 마지막 최대 차이 평균 {wst or 0:.2f} mm"
                f" · 인도 하나 평균 {(tk or 0) / 60:.1f}분 · " + summ)
    rows = con.execute(f"SELECT substr(ts, 1, 19), run_id, CASE passed WHEN 1 THEN 'INFO' ELSE 'WARN' END, "
                       f"CASE area WHEN 'lower' THEN '② 아래쪽' WHEN 'upper' THEN '② 위쪽' ELSE '② ' || COALESCE(area, '') END, "
                       f"CASE WHEN passed = 1 THEN '합격' WHEN worst_mm IS NOT NULL AND holding = 0 THEN '쓸기 끝(다지기 전)' ELSE '불합격' END || ' · 쓸기 ' || COALESCE(strokes, '-') || '/' || "
                       f"COALESCE(limit_n, '-') || ' · 최대 차이 ' || COALESCE(first_mm, '-') || ' → ' || COALESCE(worst_mm, '-') || "
                       f"' mm · ' || COALESCE(measures, 0) || '번 찍음 · ' || COALESCE(CAST(ROUND(took_s) AS INTEGER), '-') || '초'"
                       f" || CASE WHEN reason <> '' THEN ' · ' || reason ELSE '' END FROM flat_runs WHERE 1=1{w}", a).fetchall()
    rows = sorted(rows + rows_s + rows_m, key=lambda r: r[0], reverse=True)
    return summ, ["시각", "실행", "수준", "종류", "내용"], rows + _events(con, rid, lim, cond)


def part_tamp(con, rid=None, lim=500):
    cond = "message LIKE '%다짐%' OR message LIKE '%tamp%'"
    warn = _count(con, rid, f"({cond}) AND level IN ('WARN','ERROR')")
    if has_table(con, "tamp_spots"):                  # 12-29 chan: 자리마다 누르기 전·후
        w, a = _run(rid)
        n, sk, st, fz = con.execute(f"SELECT COUNT(*), COALESCE(SUM(z_after IS NULL), 0), AVG(settle_mm), MAX(peak_force_n) "
                                    f"FROM tamp_spots WHERE 1=1{w}", a).fetchone()
        if n:
            summ = (f"다지기 자리 {n}곳 · 건너뜀 {sk} · <b>평균 내려앉음 {st or 0:.2f} mm</b> · 최대 힘 {fz or 0:.0f} N"
                    f" · 경고·오류 {warn}건")
            rows = con.execute(f"SELECT substr(ts, 1, 19), run_id, CASE WHEN z_after IS NULL THEN 'WARN' ELSE 'INFO' END, "
                               f"'다지기 ' || CASE area WHEN 'lower' THEN '아래쪽' ELSE '위쪽' END || ' ' || spot, "
                               f"'누르기 전 ' || COALESCE(ROUND(z_before, 2), '-') || ' → 뒤 ' || COALESCE(ROUND(z_after, 2), '-') || "
                               f"' · 내려앉음 ' || COALESCE(ROUND(settle_mm, 2), '-') || ' mm · 힘 ' || COALESCE(ROUND(peak_force_n), '-') || ' N'"
                               f" || CASE WHEN COALESCE(reason, '') <> '' THEN ' · ' || reason ELSE '' END "
                               f"FROM tamp_spots WHERE 1=1{w} ORDER BY id DESC", a).fetchall()
            return summ, ["시각", "실행", "수준", "종류", "내용"], rows + _events(con, rid, lim, cond)
    summ = f"다짐 기록 {_count(con, rid, cond)}줄 · 경고·오류 {warn}건 (다짐은 전용 표가 없어 로그로만 남음)"
    return summ, ["시각", "실행", "수준", "종류", "내용"], _events(con, rid, lim, cond)


def part_install(con, rid=None, lim=500):
    """설치: 칸별 결과 + 칸마다 걸린 시간. 성공률 = 완료 / (완료 + 실패 + 건너뜀)."""
    w, a = _run(rid, "b.run_id")
    st = dict(con.execute(f"SELECT state, COUNT(*) FROM block_results b WHERE 1=1{w} GROUP BY state", a).fetchall())
    ok, fail, skip = st.get("완료", 0), st.get("실패", 0), st.get("건너뜀", 0)
    w2, a2 = _run(rid)
    cell = con.execute(f"SELECT COUNT(*), AVG(duration_s), MIN(duration_s), MAX(duration_s) FROM cycle_times "
                       f"WHERE kind='cell' AND duration_s IS NOT NULL{w2}", a2).fetchone()
    summ = (f"완료 {ok} · 실패 {fail} · 건너뜀 {skip} · <b>설치 성공률 {pct(ok, ok + fail + skip)}</b> · "
            f"칸 시간 평균 {cell[1] or 0:.1f}초 (최소 {cell[2] or 0:.1f} · 최대 {cell[3] or 0:.1f}, {cell[0]}칸)")
    rows = con.execute(
        f"SELECT b.run_id, b.install_no, b.state, "
        f"(SELECT ROUND(c.duration_s, 1) FROM cycle_times c WHERE c.run_id = b.run_id AND c.kind = 'cell' "
        f" AND c.name = b.install_no || '번 칸' ORDER BY c.id DESC LIMIT 1), b.updated_at "
        f"FROM block_results b WHERE 1=1{w} ORDER BY b.run_id DESC, b.install_no LIMIT ?", a + [lim]).fetchall()
    return summ, ["실행", "칸 번호", "상태", "걸린 초", "갱신"], rows


def judge_counts(con, rid=None):
    w, a = _run(rid)
    c = dict(con.execute(f"SELECT judge, COUNT(*) FROM block_results WHERE 1=1{w} GROUP BY judge", a).fetchall())
    p, f, acc, mf = c.get("합격", 0), c.get("불합격", 0), c.get("통과(작업자)", 0), c.get("측정 실패", 0)
    return {"pass": p + acc, "fail": f, "accept": acc, "meas_fail": mf, "judged": p + f + acc + mf}


def part_inspect(con, rid=None, lim=500):
    """검사: 합격률 = (합격 + 작업자 통과) / 판정한 칸 (측정 실패 포함). 불합격률 따로."""
    j = judge_counts(con, rid)
    w, a = _run(rid)
    dz = con.execute(f"SELECT COUNT(dz_mm), AVG(ABS(dz_mm)), MAX(ABS(dz_mm)) FROM block_results WHERE dz_mm IS NOT NULL{w}", a).fetchone()
    summ = (f"판정 {j['judged']}칸 · <b>합격률 {pct(j['pass'], j['judged'])}</b> · 불합격률 {pct(j['fail'], j['judged'])} · "
            f"작업자 통과 {j['accept']} · 측정 실패 {j['meas_fail']} · 단차 평균 {dz[1] or 0:.2f} mm (최대 {dz[2] or 0:.2f})")
    rows = con.execute(f"SELECT run_id, install_no, ROUND(dz_mm, 2), judge, updated_at FROM block_results "
                       f"WHERE judge IS NOT NULL AND judge != ''{w} ORDER BY run_id DESC, install_no LIMIT ?", a + [lim]).fetchall()
    return summ, ["실행", "칸 번호", "단차 mm", "판정", "갱신"], rows


def part_alarms(con, rid=None, lim=500):
    w, a = _run(rid)
    by = con.execute(f"SELECT code, COUNT(*) FROM alarms WHERE 1=1{w} GROUP BY code ORDER BY COUNT(*) DESC", a).fetchall()
    cmds = _count(con, rid, "kind='command'")
    summ = f"알람 {sum(n for _, n in by)}건" + (f" ({', '.join(f'{c} {n}' for c, n in by[:6])})" if by else "") + f" · 작업자 명령 {cmds}건"
    rows = con.execute(
        f"SELECT * FROM (SELECT raised_at, run_id, '알람' AS t, code || ' ' || COALESCE(message, '') || "
        f"CASE WHEN action IS NOT NULL THEN ' → ' || action ELSE '' END FROM alarms WHERE 1=1{w} "
        f"UNION ALL SELECT ts, run_id, '명령', message FROM events WHERE kind='command'{w}) ORDER BY 1 DESC LIMIT ?",
        a + a + [lim]).fetchall()
    return summ, ["시각", "실행", "종류", "내용"], rows


def _missing(t, cols, why=""):
    return f"{t} 표가 아직 없음 (12-28 추가된 표: DB 기록 노드를 새 버전으로 켜면 생김{why})", cols, []


def part_stock(con, rid=None, lim=500):
    """12-28 chan: 재고 측정 회차별 칸 개수·높이. 성공률 = 측정 성공 칸 / 측정한 칸."""
    cols = ["시각", "실행", "측정 회차", "칸", "개수", "높이 mm", "측정됨", "실패"]
    if not has_table(con, "stock_counts"):
        return _missing("stock_counts", cols)
    w, a = _run(rid)
    # 12-30 chan (2차 점검 26): 성공률 분모 = 실제로 잰 칸(측정됨 또는 실패). 안 잰 칸은 빼서 측정 없이 100% 가 안 나오게
    r = con.execute(f"SELECT COUNT(DISTINCT ts), COUNT(*), SUM(failed), SUM(count), "
                    f"SUM(CASE WHEN measured = 1 OR failed = 1 THEN 1 ELSE 0 END) FROM stock_counts WHERE 1=1{w}", a).fetchone()
    last = con.execute(f"SELECT ts, SUM(count) FROM stock_counts WHERE 1=1{w} GROUP BY ts ORDER BY ts DESC LIMIT 1", a).fetchone()
    summ = (f"측정 {r[0]}회 · 칸 {r[1]}개 기록 · 실패 칸 {r[2] or 0} · <b>칸 측정 성공률 {pct((r[4] or 0) - (r[2] or 0), r[4] or 0)}</b>"
            + (f" · 마지막 측정 블록 {last[1] or 0}장 ({(last[0] or '')[:19]})" if last else ""))
    rows = con.execute(f"SELECT substr(ts, 1, 19), run_id, meas, slot, count, ROUND(height_mm, 1), "
                       f"CASE measured WHEN 1 THEN '예' WHEN 0 THEN '아니오' END, CASE failed WHEN 1 THEN '실패' ELSE '' END "
                       f"FROM stock_counts WHERE 1=1{w} ORDER BY id DESC LIMIT ?", a + [lim]).fetchall()
    return summ, cols, rows


def part_flatmap(con, rid=None, lim=500):
    """12-28 chan: 평탄화 높이 지도 (줄마다). 점 전체 JSON 은 [전체 기록] → flat_maps 의 pts 칸·CSV 로."""
    cols = ["시각", "실행", "전후", "상태", "y mm", "바닥 z", "점 수", "잰 점", "z 최소", "z 최대", "z 표준편차", "로그 폴더"]
    if not has_table(con, "flat_maps"):
        return _missing("flat_maps", cols)
    w, a = _run(rid)
    r = con.execute(f"SELECT COUNT(*), AVG(z_sd), SUM(n_ok), SUM(n_pts) FROM flat_maps WHERE 1=1{w}", a).fetchone()
    by = dict(con.execute(f"SELECT tag, AVG(z_sd) FROM flat_maps WHERE z_sd IS NOT NULL{w} GROUP BY tag", a).fetchall())
    ba = " · ".join(f"{ {'before': '전', 'after': '후'}.get(k, k or '-') } 표준편차 {v:.2f} mm" for k, v in by.items())
    summ = (f"높이 지도 {r[0]}줄 · 점 측정 성공률 {pct(r[2] or 0, r[3] or 0)}" + (f" · {ba}" if ba else "")
            + " (점 전체는 [전체 기록] flat_maps.pts)")
    rows = con.execute(f"SELECT substr(ts, 1, 19), run_id, CASE tag WHEN 'before' THEN '전' WHEN 'after' THEN '후' ELSE tag END, "
                       f"state, ROUND(y_mm, 1), ROUND(floor_z, 2), n_pts, n_ok, ROUND(z_min, 2), ROUND(z_max, 2), z_sd, log_dir "
                       f"FROM flat_maps WHERE 1=1{w} ORDER BY id DESC LIMIT ?", a + [lim]).fetchall()
    return summ, cols, rows


def part_rounds(con, rid=None, lim=500):
    """12-28 chan: 검사 회차별 칸 결과. 같은 칸이 여러 회차면 재검사 (보수 전후)."""
    cols = ["시각", "실행", "회차", "칸 번호", "단차 mm", "판정", "상태", "사유"]
    if not has_table(con, "inspect_rounds"):
        return _missing("inspect_rounds", cols)
    w, a = _run(rid)
    r = con.execute(f"SELECT COUNT(DISTINCT run_id || '-' || round), COUNT(*) FROM inspect_rounds WHERE 1=1{w}", a).fetchone()
    re = con.execute(f"SELECT COUNT(*) FROM (SELECT run_id, cell FROM inspect_rounds WHERE 1=1{w} "
                     f"GROUP BY run_id, cell HAVING COUNT(*) > 1)", a).fetchone()[0]
    summ = f"검사 {r[0]}회 · 칸 결과 {r[1]}줄 · <b>재검사한 칸 {re}</b>"
    rows = con.execute(f"SELECT substr(ts, 1, 19), run_id, round, COALESCE(install_no, cell), ROUND(dz_mm, 2), judge, status, reason "
                       f"FROM inspect_rounds WHERE 1=1{w} ORDER BY id DESC LIMIT ?", a + [lim]).fetchall()
    return summ, cols, rows


def part_tts(con, rid=None, lim=500):
    """12-28 chan: 음성 안내. 재생률 = 재생됨 / 전체."""
    cols = ["시각", "실행", "문장", "재생", "실패 이유"]
    if not has_table(con, "announcements"):
        return _missing("announcements", cols)
    w, a = _run(rid)
    r = con.execute(f"SELECT COUNT(*), SUM(played) FROM announcements WHERE 1=1{w}", a).fetchone()
    why = con.execute(f"SELECT why, COUNT(*) FROM announcements WHERE played = 0 AND why != ''{w} GROUP BY why "
                      f"ORDER BY COUNT(*) DESC LIMIT 3", a).fetchall()
    summ = (f"안내 {r[0]}건 · <b>재생률 {pct(r[1] or 0, r[0])}</b>"
            + (f" · 못 한 이유 {', '.join(f'{k} {n}' for k, n in why)}" if why else ""))
    rows = con.execute(f"SELECT substr(ts, 1, 19), run_id, text, CASE played WHEN 1 THEN '예' ELSE '아니오' END, why "
                       f"FROM announcements WHERE 1=1{w} ORDER BY id DESC LIMIT ?", a + [lim]).fetchall()
    return summ, cols, rows


def part_eta(con, rid=None, lim=500):
    """12-28 chan: 설치 남은 시간 결과 (처음 예측 대비 실제) + 정지 후 이어서 할 곳."""
    cols = ["시각", "실행", "종류", "내용"]
    have_e, have_r = has_table(con, "eta_results"), has_table(con, "resume_points")
    if not have_e and not have_r:
        return _missing("eta_results·resume_points", cols)
    w, a = _run(rid)
    parts, q, args = [], [], []
    if have_e:
        e = con.execute(f"SELECT COUNT(*), AVG(ABS(took_s - first_s)), AVG(mae_s) FROM eta_results "
                        f"WHERE took_s IS NOT NULL AND first_s IS NOT NULL{w}", a).fetchone()
        parts.append(f"설치 {e[0]}회 · 처음 예측 오차 평균 {e[1] or 0:.0f}초 · 칸 평균 오차 {e[2] or 0:.1f}초")
        q.append(f"SELECT substr(ts, 1, 19), run_id, '남은 시간', COALESCE(msg, '') || "
                 f"CASE saved WHEN 1 THEN ' (모델 저장)' ELSE '' END FROM eta_results WHERE 1=1{w}")
        args += a
    if have_r:
        n = con.execute(f"SELECT COUNT(*) FROM resume_points WHERE 1=1{w}", a).fetchone()[0]
        parts.append(f"중단 지점 {n}건")
        q.append(f"SELECT substr(ts, 1, 19), run_id, '중단 지점', COALESCE(stage, '') || ' · ' || "
                 f"COALESCE(cell, '-') || '번 칸부터 (' || COALESCE(state, '') || ')' FROM resume_points WHERE 1=1{w}")
        args += a
    rows = con.execute(f"SELECT * FROM ({' UNION ALL '.join(q)}) ORDER BY 1 DESC LIMIT ?", args + [lim]).fetchall()
    return " · ".join(parts), cols, rows


def part_photos(con, rid=None, lim=500):
    """12-29 chan: 재고 측정 사진 (측정이 끝난 순간 손목 카메라 한 장, ~/c1_logs/stock_photos)."""
    cols = ["시각", "실행", "측정 회차", "사진 파일", "영상 나이 s", "메시지"]
    if not has_table(con, "stock_photos"):
        return _missing("stock_photos", cols)
    w, a = _run(rid)
    n, ok = con.execute(f"SELECT COUNT(*), COALESCE(SUM(path IS NOT NULL), 0) FROM stock_photos WHERE 1=1{w}", a).fetchone()
    summ = f"<b>재고 사진 {ok}장</b> · 측정 {n}번" + (f" · 사진 남긴 비율 {pct(ok, n)}" if n else "")
    rows = con.execute(f"SELECT substr(ts, 1, 19), run_id, meas, COALESCE(path, ''), img_age_s, msg "
                       f"FROM stock_photos WHERE 1=1{w} ORDER BY id DESC LIMIT ?", a + [lim]).fetchall()
    return summ, cols, rows


def part_stage_photos(con, rid=None, lim=500):
    """12-30 chan: 공정별 사진 (①~④ 시작·하는 중·완료 때 손목 카메라 한 장, ~/c1_logs/stage_photos)."""
    cols = ["시각", "실행", "공정", "때", "진행도 %", "사진 파일", "영상 나이 s", "동작", "메시지"]
    if not has_table(con, "stage_photos"):
        return _missing("stage_photos", cols)
    w, a = _run(rid)
    n, ok = con.execute(f"SELECT COUNT(*), COALESCE(SUM(path IS NOT NULL), 0) FROM stage_photos WHERE 1=1{w}", a).fetchone()
    by = con.execute(f"SELECT stage, COALESCE(SUM(path IS NOT NULL), 0) FROM stage_photos WHERE 1=1{w} GROUP BY stage ORDER BY stage",
                     a).fetchall()
    summ = (f"<b>공정 사진 {ok}장</b> · 찍을 때 {n}번" + (f" · 남긴 비율 {pct(ok, n)}" if n else "")
            + "".join(f" · {'①②③④'[g - 1]} {k}장" for g, k in by if g and 1 <= g <= 4))
    moment = {"start": "시작", "mid": "하는 중", "done": "완료"}
    rows = con.execute(f"SELECT substr(ts, 1, 19), run_id, stage, moment, progress, COALESCE(path, ''), img_age_s, action, msg "
                       f"FROM stage_photos WHERE 1=1{w} ORDER BY id DESC LIMIT ?", a + [lim]).fetchall()
    rows = [(r[0], r[1], f"{'①②③④'[r[2] - 1]} {P_STAGES[r[2] - 1]}" if r[2] and 1 <= r[2] <= 4 else r[2],
             moment.get(r[3], r[3]), *r[4:]) for r in rows]
    return summ, cols, rows


P_STAGES = ("적재대 확인", "바닥 평탄화", "블록 설치", "단차 검사")      # protocol.STAGES 와 같음 (db_view 는 protocol 을 안 읽음)


def part_cctv(con, rid=None, lim=500):
    """12-28 chan: CCTV 접근 (관제 웹이 사람을 찾으면 HMI 가 일시정지·알람창·안내)."""
    cols = ["시각", "실행", "사건", "사람 수", "작업 상태"]
    if not has_table(con, "cctv_events"):
        return _missing("cctv_events", cols)
    w, a = _run(rid)
    n_in = con.execute(f"SELECT COUNT(*) FROM cctv_events WHERE event = 'in'{w}", a).fetchone()[0]
    n_run = con.execute(f"SELECT COUNT(*) FROM cctv_events WHERE event = 'in' AND state IN ('RUNNING', 'CALIB'){w}",
                        a).fetchone()[0]
    summ = f"<b>접근 {n_in}번</b> · 그중 작업 중이라 일시정지 {n_run}번"
    rows = con.execute(f"SELECT substr(ts, 1, 19), run_id, CASE event WHEN 'in' THEN '들어옴' ELSE '나감' END, n, state "
                       f"FROM cctv_events WHERE 1=1{w} ORDER BY id DESC LIMIT ?", a + [lim]).fetchall()
    return summ, cols, rows


def part_repairs(con, rid=None, lim=500):
    """12-28 chan: 07 부분 보수 1회마다. 성공률 = 끝까지 + 다시 깐 칸 합격 / 전체."""
    import json
    cols = ["시작", "실행", "인도", "요청 칸", "뺀 칸", "단계", "밀기", "마지막 판정", "결과", "합격", "쥔 채 멈춤", "걸린 s", "메시지"]
    if not has_table(con, "repairs"):
        return _missing("repairs", cols)
    w, a = _run(rid)
    n, ok, stop = con.execute(f"SELECT COUNT(*), COALESCE(SUM(result='끝' AND ok=1),0), COALESCE(SUM(result!='끝' AND result!='진행 중'),0) "
                              f"FROM repairs WHERE 1=1{w}", a).fetchone()
    summ = f"<b>부분 보수 {n}번</b> · 다시 깐 칸 합격 {ok}번 · 멈춤·실패 {stop}번" + (f" · 성공률 {100 * ok / n:.0f} %" if n else "")
    names = {"lift": "빼기", "push": "밀기", "tamp": "다지기", "back": "다시 깔기"}
    rows = []
    for r in con.execute(f"SELECT substr(started_at, 1, 19), run_id, area, cell, gone, stages, pushes, judge, result, ok, holding, "
                         f"took_s, msg FROM repairs WHERE 1=1{w} ORDER BY id DESC LIMIT ?", a + [lim]).fetchall():
        try:
            stg = " → ".join(dict.fromkeys(names.get(x[1], x[1]) for x in json.loads(r[5] or "[]")))
        except (ValueError, TypeError, IndexError):
            stg = ""
        rows.append((r[0], r[1], {"upper": "위쪽", "lower": "아래쪽"}.get(r[2], r[2]), r[3], r[4], stg, r[6], r[7], r[8],
                     "" if r[9] is None else ("합격" if r[9] else "단차"), "예" if r[10] else "", r[11], r[12]))
    return summ, cols, rows


def part_joints(con, rid=None, lim=500):
    """12-29 chan: ④ 줄눈별 단차 (깊이 결과 파일의 joints)."""
    cols = ["시각", "실행", "회차", "인도", "줄눈", "판정", "단차 mm", "최대 차이 mm", "원인", "사유"]
    if not has_table(con, "inspect_joints"):
        return _missing("inspect_joints", cols)
    w, a = _run(rid)
    n, over, unc, h, t = con.execute(f"SELECT COUNT(*), COALESCE(SUM(status='OVER'), 0), COALESCE(SUM(status='UNCERTAIN'), 0), "
                                     f"COALESCE(SUM(cause='height'), 0), COALESCE(SUM(cause='tilt'), 0) FROM inspect_joints WHERE 1=1{w}",
                                     a).fetchone()
    summ = (f"줄눈 {n}개 · <b>넘음 {over}</b> ({pct(over, n)}) · 애매 {unc} · 넘음 원인: 높은 블록 {h}, 기울어짐 {t}" if n
            else "줄눈 기록 없음 (깊이 검사가 끝나면 생김, 결과 파일이 이 PC 에 있어야 함)")
    rows = con.execute(f"SELECT substr(ts, 1, 19), run_id, round, CASE area WHEN 'lower' THEN '아래쪽' WHEN 'upper' THEN '위쪽' "
                       f"ELSE COALESCE(area, '') END, cell_a || ' - ' || cell_b, status, step_mm, worst_mm, "
                       f"CASE cause WHEN 'height' THEN '높은 블록' WHEN 'tilt' THEN '기울어짐' ELSE COALESCE(cause, '') END, "
                       f"COALESCE(reason, '') FROM inspect_joints WHERE 1=1{w} ORDER BY id DESC LIMIT ?", a + [lim]).fetchall()
    return summ, cols, rows


ACT_KO = {"pick": "집기", "place": "놓기", "single_check": "한 장 확인", "discard": "불량 버리기", "aside": "꺼내 두기·돌려놓기",
          "tool": "장비 집기·반납", "tamp": "다지기", "flat": "평탄화", "measure": "재기·사진", "fix": "바로잡기", "move": "이동", "other": "기타"}


def part_actions(con, rid=None, lim=500):
    """12-29 chan: 작업 노드 동작 (집기·놓기·재시도). ① 3장 묶음 집기 = 집기 중 칸 3개."""
    cols = ["시작", "실행", "단계", "종류", "칸", "재시도", "걸린 s", "동작"]
    if not has_table(con, "task_actions"):
        return _missing("task_actions", cols)
    w, a = _run(rid)
    pk, p3, pr, pl, plr, t3 = con.execute(
        f"SELECT COALESCE(SUM(kind='pick' AND retry=0), 0), COALESCE(SUM(kind='pick' AND retry=0 AND n_cells=3), 0), "
        f"COALESCE(SUM(kind='pick' AND retry=1), 0), COALESCE(SUM(kind='place' AND retry=0), 0), "
        f"COALESCE(SUM(kind='place' AND retry=1), 0), AVG(CASE WHEN kind='pick' AND retry=0 AND n_cells=3 THEN duration_s END) "
        f"FROM task_actions WHERE 1=1{w}", a).fetchone()
    summ = (f"집기 {pk}번 (3장 묶음 {p3}번{f', 평균 {t3:.1f}초' if t3 else ''}) · <b>집기 재시도 {pr}</b> ({pct(pr, pk)}) · "
            f"놓기 {pl}번 · <b>놓기 재시도 {plr}</b> ({pct(plr, pl)})")
    rows = con.execute(f"SELECT substr(started_at, 1, 19), run_id, stage, kind, cells, CASE retry WHEN 1 THEN '예' ELSE '' END, "
                       f"duration_s, text FROM task_actions WHERE 1=1{w} ORDER BY id DESC LIMIT ?", a + [lim]).fetchall()
    rows = [(r[0], r[1], r[2], ACT_KO.get(r[3], r[3]), r[4], r[5], r[6], r[7]) for r in rows]
    return summ, cols, rows


def part_sessions(con, rid=None, lim=500):
    """12-29 chan: 로그인 세션 (실행과 무관, rid 는 안 씀)."""
    cols = ["사용자", "역할", "로그인", "로그아웃", "시간", "끝난 이유"]
    if not has_table(con, "user_sessions"):
        return _missing("user_sessions", cols)
    n, auto, avg = con.execute("SELECT COUNT(*), COALESCE(SUM(ended_by='auto'), 0), AVG(duration_s) FROM user_sessions").fetchone()
    summ = f"세션 {n}번 · 자동 로그아웃 {auto}번 · 평균 {(avg or 0) / 60:.1f}분"
    why = {"manual": "직접 로그아웃", "auto": "자동 로그아웃", "hmi_exit": "HMI 종료", "relogin": "다른 사용자 로그인"}
    rows = con.execute("SELECT user, role, substr(login_at, 1, 19), COALESCE(substr(logout_at, 1, 19), '(로그인 중)'), "
                       "duration_s, ended_by FROM user_sessions ORDER BY id DESC LIMIT ?", [lim]).fetchall()
    rows = [(r[0], {"admin": "관리자", "operator": "작업자"}.get(r[1], r[1]), r[2], r[3],
             f"{r[4] / 60:.1f}분" if r[4] is not None else "-", why.get(r[5], r[5] or "")) for r in rows]
    return summ, cols, rows


PARTS = [("실행 요약", part_runs), ("자재·블록 불량", part_defects), ("평탄화", part_flat), ("다짐", part_tamp),
         ("설치", part_install), ("검사", part_inspect), ("알람·명령", part_alarms),
         ("재고 측정", part_stock), ("재고 사진", part_photos), ("공정 사진", part_stage_photos), ("평탄화 지도", part_flatmap), ("검사 회차", part_rounds),      # 12-28 chan
         ("음성 안내", part_tts), ("남은 시간·중단", part_eta), ("CCTV 접근", part_cctv),
         ("부분 보수", part_repairs), ("단차 줄눈", part_joints), ("작업 동작·재시도", part_actions),   # 12-29 chan
         ("로그인 세션", part_sessions)]                                                                  # 12-28 chan


def raw_table(con, table, rid=None, lim=500):
    cols = [r[1] for r in con.execute(f"PRAGMA table_info({table})")]
    if not cols:
        return f"{table} 표가 아직 없음", [], []
    key = "id" if table == "runs" else "run_id"
    where, args = (f" WHERE {key} = ?", [rid]) if rid is not None and key in cols else ("", [])
    rows = con.execute(f"SELECT * FROM {table}{where} ORDER BY rowid DESC LIMIT ?", args + [lim]).fetchall()
    total = con.execute(f"SELECT COUNT(*) FROM {table}{where}", args).fetchone()[0]
    return f"{table}: {len(rows)} / {total} 줄 (최근 것부터, DB 표 그대로)", cols, rows


# ---------------------------------------------------------------- 창
class Page(QWidget):
    def __init__(self):
        super().__init__()
        v = QVBoxLayout(self)
        self.lbl = QLabel("")
        self.lbl.setWordWrap(True)
        self.lbl.setTextFormat(Qt.RichText)
        self.lbl.setStyleSheet("font-size: 13px; padding: 4px;")
        self.tbl = QTableWidget()
        self.tbl.setEditTriggers(QTableWidget.NoEditTriggers)
        self.tbl.horizontalHeader().setSectionResizeMode(QHeaderView.Interactive)
        v.addWidget(self.lbl)
        v.addWidget(self.tbl, 1)
        self.cols, self.rows = [], []

    def show_data(self, summ, cols, rows):
        self.lbl.setText(summ)
        self.cols, self.rows = cols, rows
        t = self.tbl
        t.setSortingEnabled(False)
        t.clear()
        t.setColumnCount(len(cols))
        t.setRowCount(len(rows))
        t.setHorizontalHeaderLabels(cols)
        for r, row in enumerate(rows):
            for c, val in enumerate(row):
                it = QTableWidgetItem()
                if isinstance(val, (int, float)):
                    it.setData(Qt.DisplayRole, round(val, 3) if isinstance(val, float) else val)
                else:
                    it.setText("" if val is None else str(val))
                t.setItem(r, c, it)
        t.setSortingEnabled(True)
        t.resizeColumnsToContents()


def write_csv(path, cols, rows):
    with open(path, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(cols)
        w.writerows(rows)


IMG_TAG = re.compile(r'<img src="([^"]+)" width="(\d+)" alt="([^"]*)">')


def show_markdown(tb, md):
    """12-30 chan: Qt 의 Markdown 은 MD 안 HTML <img> 를 못 읽고 뒤까지 깨짐 → ![글](경로) 로 바꿔 넣은 뒤
    보고서가 정한 폭(width)으로 사진 크기를 맞춤 (파일의 MD 는 그대로: VS Code·Typora 는 <img width> 를 읽음)."""
    widths = {m.group(1): int(m.group(2)) for m in IMG_TAG.finditer(md)}
    tb.setMarkdown(IMG_TAG.sub(lambda m: f"![{m.group(3)}]({m.group(1)})", md).replace("<br>", " "))   # <br> 도 못 읽어 뒷줄이 비었음
    if not widths:
        return
    from PyQt5.QtGui import QImage, QTextCursor
    doc = tb.document()
    b = doc.begin()
    while b.isValid():
        it = b.begin()
        while not it.atEnd():
            f = it.fragment()
            fmt = f.charFormat()
            if fmt.isImageFormat():
                im = fmt.toImageFormat()
                w = widths.get(im.name())
                if w:
                    src = QImage(os.path.join(tb.searchPaths()[0], im.name()) if tb.searchPaths() else im.name())
                    im.setWidth(w)
                    if not src.isNull():
                        im.setHeight(w * src.height() / max(1, src.width()))
                    cur = QTextCursor(doc)
                    cur.setPosition(f.position())
                    cur.setPosition(f.position() + f.length(), QTextCursor.KeepAnchor)
                    cur.setCharFormat(im)
            it += 1
        b = b.next()


class ReportView(QDialog):
    """12-28 chan: AI 보고서 보기 (Markdown). 파일은 이미 저장돼 있음."""

    def __init__(self, parent, path, md, how):
        super().__init__(parent)
        self.setWindowTitle("시공 보고서")
        self.resize(860, 720)
        v = QVBoxLayout(self)
        lb = QLabel(f"저장: {path} · {how}")
        lb.setWordWrap(True)
        lb.setTextInteractionFlags(Qt.TextSelectableByMouse)
        tb = QTextBrowser()
        if path:                                       # 12-30 chan: 붙임 3 공정 사진은 보고서 옆 폴더를 가리킴
            tb.setSearchPaths([os.path.dirname(path)])
        show_markdown(tb, md)
        v.addWidget(lb)
        v.addWidget(tb, 1)


class DbViewer(QDialog):
    report_done = pyqtSignal(str, str, str)    # 12-28 chan: (경로, Markdown, how) — 뒤 스레드 → 창

    def __init__(self, parent=None, path=None):
        super().__init__(parent)
        self.path = path or os.environ.get("PAVING_DB", DEFAULT_DB)
        self.setWindowTitle("DB 열람 · 파트별 기록")
        self.resize(1200, 680)
        v = QVBoxLayout(self)
        top = QHBoxLayout()
        self.cb_run = QComboBox()
        self.sp_limit = QSpinBox()
        self.sp_limit.setRange(10, 20000); self.sp_limit.setValue(500); self.sp_limit.setSuffix(" 줄")
        self.btn_raw = QPushButton("전체 기록")
        self.btn_raw.setCheckable(True)
        self.btn_raw.setToolTip("DB 표를 그대로 보기 (파트별 정리 전 원본)")
        self.cb_table = QComboBox()
        for t, name in TABLES:
            self.cb_table.addItem(name, t)
        self.cb_table.setVisible(False)
        b_reload, b_csv, b_all = QPushButton("새로고침"), QPushButton("이 표 CSV"), QPushButton("전체 CSV")
        b_csv.setToolTip("지금 보는 탭(또는 원본 표)만 CSV 로")
        b_all.setToolTip("파트별 탭 전부를 고른 폴더에 파일 하나씩 (작업 번호 거르기 적용)")
        # 12-28 chan (사용자 "제미나이 api로 보고서 작성하게 하자 db에 저장한걸로 기반해서")
        self.btn_report = QPushButton("AI 보고서")
        self.btn_report.setToolTip("고른 작업 번호의 DB 기록으로 Gemini 가 시공 보고서를 씀 (~/c1_logs/reports 에 저장). "
                                   "키(GEMINI_API_KEY)가 없으면 지표 요약만")
        for w in (QLabel("작업 번호"), self.cb_run, QLabel("최근"), self.sp_limit, self.btn_raw, self.cb_table):
            top.addWidget(w)
        top.addStretch(1)
        for w in (b_reload, b_csv, b_all, self.btn_report):
            top.addWidget(w)
        v.addLayout(top)
        self.lbl = QLabel("")
        self.lbl.setStyleSheet("color: #5d6d7e;")
        v.addWidget(self.lbl)
        self.tabs = QTabWidget()
        self.pages = []
        for name, _ in PARTS:
            p = Page()
            self.pages.append(p)
            self.tabs.addTab(p, name)
        self.raw = Page()
        self.raw_idx = self.tabs.addTab(self.raw, "전체 기록 (원본)")
        self.tabs.setTabVisible(self.raw_idx, False)
        v.addWidget(self.tabs, 1)
        self.cb_run.currentIndexChanged.connect(self.load)
        self.sp_limit.editingFinished.connect(self.load)
        self.cb_table.currentIndexChanged.connect(self.load)
        self.tabs.currentChanged.connect(self.load)
        self.btn_raw.toggled.connect(self.toggle_raw)
        b_reload.clicked.connect(self.reload)
        b_csv.clicked.connect(self.save_csv)
        b_all.clicked.connect(self.save_all)
        self.btn_report.clicked.connect(self.make_report)
        self.report_done.connect(self.show_report)
        self.reload()

    def _conn(self):
        if not os.path.exists(self.path):
            return None
        return sqlite3.connect(f"file:{self.path}?mode=ro", uri=True, timeout=2.0)

    def toggle_raw(self, on):
        self.cb_table.setVisible(on)
        self.tabs.setTabVisible(self.raw_idx, on)
        self.tabs.setCurrentIndex(self.raw_idx if on else 0)

    def reload(self):
        keep = self.cb_run.currentData()
        self.cb_run.blockSignals(True)
        self.cb_run.clear()
        self.cb_run.addItem("전체", None)
        try:
            con = self._conn()
            if con:
                with con:
                    for rid, st, res in con.execute("SELECT id, started_at, result FROM runs ORDER BY id DESC LIMIT 200"):
                        self.cb_run.addItem(f"{rid}  ({(st or '')[:19]} {res or ''})", rid)
                con.close()
        except sqlite3.Error:
            pass
        i = self.cb_run.findData(keep)
        self.cb_run.setCurrentIndex(i if i >= 0 else 0)
        self.cb_run.blockSignals(False)
        self.load()

    def current(self):
        i = self.tabs.currentIndex()
        return self.raw if i == self.raw_idx else self.pages[max(0, i)]

    def compute(self, con, i, rid, lim):
        if i == self.raw_idx:
            return raw_table(con, self.cb_table.currentData(), rid, lim)
        return PARTS[i][1](con, rid, lim)

    def load(self):
        i, rid, lim = self.tabs.currentIndex(), self.cb_run.currentData(), self.sp_limit.value()
        page = self.current()
        try:
            con = self._conn()
            if con is None:
                self.lbl.setText(f"DB 파일 없음: {self.path} (DB 기록 노드 paving_db_logger 가 켜져야 쌓임)")
                page.show_data("", [], [])
                return
            with con:
                page.show_data(*self.compute(con, i, rid, lim))
            con.close()
            self.lbl.setText(f"{self.path} · 읽기 전용" + (f" · 작업 {rid}" if rid is not None else " · 전체 작업"))
        except sqlite3.Error as e:
            self.lbl.setText(f"DB 읽기 실패: {e}")
            page.show_data("", [], [])

    def _tag(self):
        rid = self.cb_run.currentData()
        return f"run{rid}" if rid is not None else "all"

    def save_csv(self):
        page = self.current()
        if not page.cols:
            return
        i = self.tabs.currentIndex()
        name = self.cb_table.currentData() if i == self.raw_idx else PARTS[i][0].replace("·", "_").replace(" ", "")
        path, _ = QFileDialog.getSaveFileName(self, "이 표 CSV 저장",
                                              os.path.expanduser(f"~/paving_{name}_{self._tag()}.csv"), "CSV (*.csv)")
        if path:
            write_csv(path, page.cols, page.rows)
            self.lbl.setText(f"저장함: {path} ({len(page.rows)} 줄)")

    def save_all(self):
        folder = QFileDialog.getExistingDirectory(self, "전체 CSV 저장 폴더", os.path.expanduser("~"))
        if folder:
            n = export_all(self.path, folder, self.cb_run.currentData(), self.sp_limit.value())
            self.lbl.setText(f"저장함: {folder} 에 {n}개 파일")


    # 12-28 chan: AI 보고서 — 호출이 몇 초 걸려서 뒤 스레드, 끝나면 신호로 창 띄움
    def make_report(self):
        if not os.path.exists(self.path):
            self.lbl.setText(f"DB 파일 없음: {self.path}")
            return
        from paving_hmi import report_ai as RA
        rid = self.cb_run.currentData()
        self.btn_report.setEnabled(False)
        self.lbl.setText("보고서 쓰는 중… (" + (f"작업 {rid}" if rid is not None else "전체 작업") + ")")

        def job():
            try:
                self.report_done.emit(*RA.make_report(self.path, rid))
            except Exception as e:      # DB 읽기·저장 실패
                self.report_done.emit("", "", f"보고서 실패: {RA.mask(e)}")
        threading.Thread(target=job, daemon=True).start()

    def show_report(self, path, md, how):
        self.btn_report.setEnabled(True)
        if not path:
            self.lbl.setText(how)
            return
        self.lbl.setText(f"보고서 저장: {path} · {how}")
        self.report_dlg = ReportView(self, path, md, how)
        self.report_dlg.show()


def export_all(db_path, folder, rid=None, lim=20000):
    """파트별 탭 전부 + 파트 지표 요약(summary.csv). 반환: 파일 수."""
    con = sqlite3.connect(f"file:{db_path}?mode=ro", uri=True, timeout=2.0)
    tag = f"run{rid}" if rid is not None else "all"
    summ = []
    try:
        for name, fn in PARTS:
            s, cols, rows = fn(con, rid, lim)
            safe = name.replace("·", "_").replace(" ", "")
            write_csv(os.path.join(folder, f"paving_{safe}_{tag}.csv"), cols, rows)
            summ.append((name, s.replace("<b>", "").replace("</b>", "")))
        write_csv(os.path.join(folder, f"paving_summary_{tag}.csv"), ["파트", "지표"], summ)
    finally:
        con.close()
    return len(PARTS) + 1
