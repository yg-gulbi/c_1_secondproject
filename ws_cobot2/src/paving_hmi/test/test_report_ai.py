"""report_ai 시험 (12-28 chan). Gemini 는 가짜 클라이언트만 — API 호출 없음."""
import sqlite3

from paving_hmi import db_logger as L
from paving_hmi import report_ai as RA


def make_db(tmp_path):
    p = tmp_path / "t.db"
    con = sqlite3.connect(p)
    con.executescript(L.SCHEMA)
    con.execute("INSERT INTO runs (started_at, ended_at, result, plan, ok, fail, skip, duration_s) "
                "VALUES ('2026-12-28 10:00:00','2026-12-28 10:30:00','DONE','{}',10,1,1,1800)")
    con.execute("INSERT INTO alarms (run_id, raised_at, code, message, stage) VALUES (1,'2026-12-28 10:10:00','F1','힘 초과|80N','③')")
    con.commit(); con.close()
    return str(p)


class FakeModels:
    """models.generate_content 흉내. errs: 모델별 예외, text: 답."""
    def __init__(self, text=None, errs=None):
        self.text, self.errs, self.calls = text, errs or {}, []

    def generate_content(self, model, contents, config=None):
        self.calls.append({"model": model, "contents": contents, "config": config})
        if model in self.errs:
            raise self.errs[model]
        return type("R", (), {"text": self.text})()


class FakeClient:
    def __init__(self, **kw):
        self.models = FakeModels(**kw)


def test_facts_has_parts_and_rows(tmp_path):
    db = make_db(tmp_path)
    con = sqlite3.connect(db)
    f = RA.facts(con, 1)
    con.close()
    assert "[실행 요약]" in f and "[알람·명령]" in f
    assert "힘 초과/80N" in f          # 칸 안 | 는 / 로
    assert "<b>" not in f


def test_gemini_body_plus_appendix(tmp_path):
    db = make_db(tmp_path)
    fc = FakeClient(text="# 시공 보고서\n본문")
    path, md, how = RA.make_report(db, 1, RA.Reporter(client=fc), out_dir=str(tmp_path / "r"))
    c = fc.models.calls[0]
    assert c["model"] == RA.MODEL and c["config"].system_instruction == RA.SYSTEM and "사실 목록" in c["contents"][0]
    assert c["config"].temperature is None
    assert md.startswith("# 작 업 완 료 보 고 서") and "| 공사지시일 (문서번호) |" in md and "\n본문\n" in md
    assert "# 시공 보고서" not in md and "부록: DB 지표 원본" in md and "## 붙임 2. 알람" in md and "힘 초과/80N" in md
    assert "| 보도블록 | 75 × 24 mm" in md and "0.0180" in md      # 10장 × 0.0018 ㎡
    assert how.startswith("gemini") and open(path, encoding="utf-8").read() == md


def test_report_model_falls_back_to_fast(tmp_path):
    from paving_hmi import gemini as G
    db = make_db(tmp_path)
    fc = FakeClient(text="본문", errs={RA.MODEL: RuntimeError("504 DEADLINE_EXCEEDED")})
    _, md, how = RA.make_report(db, 1, RA.Reporter(client=fc), out_dir=str(tmp_path / "r"))
    assert [c["model"] for c in fc.models.calls] == [RA.MODEL, G.FAST] and how == f"gemini ({G.FAST})"


def test_no_key_rule_report(tmp_path):
    db = make_db(tmp_path)
    path, md, how = RA.make_report(db, 1, RA.Reporter(), out_dir=str(tmp_path / "r"))
    assert "자동 요약" in md and "GEMINI_API_KEY 없음" in how and "실행 1회" in md


def test_failure_masked(tmp_path):
    db = make_db(tmp_path)
    from paving_hmi import gemini as G
    e = RuntimeError("bad key AIzaSyABCDEFGHIJKLMNOP")
    fc = FakeClient(errs={RA.MODEL: e, G.FAST: e})
    _, md, how = RA.make_report(db, 1, RA.Reporter(client=fc), out_dir=str(tmp_path / "r"))
    assert "AIzaSyABCDEF" not in how and "AIza…" in how
    assert "SECRETKEY123" not in RA.mask("x SECRETKEY123 y", "SECRETKEY123") and "자동 요약" in md


def test_empty_answer_falls_back(tmp_path):
    db = make_db(tmp_path)
    _, md, how = RA.make_report(db, None, RA.Reporter(client=FakeClient(text="  ")), out_dir=str(tmp_path / "r"))
    assert "빈 답" in how and "자동 요약" in md


def test_retry_on_busy_then_next_model():
    """12-29 사용자 "503 504 하나씩": 503 은 같은 모델로 다시, 504 는 다음 모델로. 60 s 기다림."""
    from paving_hmi import report_ai as RA
    calls = []

    class M:
        def generate_content(self, model, contents, config=None):
            calls.append(model)
            if model == RA.MODEL:
                raise RuntimeError("504 DEADLINE_EXCEEDED")
            if calls.count(model) < 3:
                raise RuntimeError("503 UNAVAILABLE. The model is overloaded.")
            return type("R", (), {"text": "본문"})()
    w = RA.Reporter("k", type("C", (), {"models": M()})())
    w.sleep = lambda s: None
    text, how = w.write("사실")
    assert text == "본문" and calls.count(RA.MODEL) == 1 and len(calls) == 4 and RA.TIMEOUT_S == 60.0, (calls, how)


def test_stage_photos_in_report(tmp_path):
    """12-30 사용자 "보고서에 넣고": 붙임 3. 공정 사진. 사진은 보고서 옆 폴더로 복사, 시작이 오면 새 차례 (④ 양쪽 인도),
    그 시공 뒤 따로 한 ④ (run_id 없음) 도 포함, 다음 시공 사진은 안 넣음, 사진이 없으면 이유."""
    db = make_db(tmp_path)
    ph = tmp_path / "ph"
    ph.mkdir()
    con = sqlite3.connect(db)
    con.execute("INSERT INTO runs (started_at, result, plan, ok) VALUES ('2026-12-28 11:00:00','DONE','{}',1)")   # 다음 시공
    rows = [(1, 1, "start", "a.jpg", ""), (1, 1, "mid", None, "카메라 영상 없음"), (1, 1, "done", "b.jpg", ""),
            (None, 4, "start", "c.jpg", ""), (None, 4, "done", "d.jpg", ""), (None, 4, "start", "e.jpg", ""), (None, 4, "done", "f.jpg", ""),
            (1, 3, "start", "gone.jpg", "")]
    for k, (run, stage, mom, name, msg) in enumerate(rows):
        path = None
        if name:
            path = str(ph / name)
            if name != "gone.jpg":
                open(path, "wb").write(b"\xff\xd8" + name.encode())
        ts = f"2026-12-28 10:{20 + k:02d}:00"
        con.execute("INSERT INTO stage_photos (ts, run_id, stage, moment, progress, path, img_age_s, action, msg) VALUES (?,?,?,?,?,?,?,?,?)",
                    (ts, run, stage, mom, 50, path, 0.1, "", msg))
    con.execute("INSERT INTO stage_photos (ts, run_id, stage, moment, path, msg) VALUES ('2026-12-28 11:05:00', 2, 2, 'start', ?, '')",
                (str(ph / "a.jpg"),))
    con.commit(); con.close()
    path, md, how = RA.make_report(db, 1, RA.Reporter(), out_dir=str(tmp_path / "r"))
    folder = path[:-3] + "_사진"
    sec = md.split("## 붙임 3. 공정 사진")[1].split("## 부록")[0]
    assert 'alt="① 시작"' in sec and "카메라 영상 없음" in sec and "② " not in sec
    assert "| ④ 단차 검사 | 1 |" in sec and "| ④ 단차 검사 | 2 |" in sec        # 양쪽 인도 = 차례 두 번
    assert "사진 파일 없음" in sec and "사진 6장" in sec
    import os
    assert sorted(os.listdir(folder)) == ["a.jpg", "b.jpg", "c.jpg", "d.jpg", "e.jpg", "f.jpg"]
    assert f'src="{os.path.basename(folder)}/a.jpg"' in sec


def test_report_view_shows_sized_photos(tmp_path):
    """12-30: HMI 보고서 창(Qt Markdown)은 <img>·<br> 를 못 읽음 → ![](…) 로 바꾸고 width 로 크기, 뒤 내용이 안 깨짐."""
    import os
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PyQt5.QtGui import QImage
    from PyQt5.QtWidgets import QApplication, QTextBrowser
    from paving_hmi import db_view as DV
    app = QApplication.instance() or QApplication([])
    (tmp_path / "f").mkdir()
    QImage(640, 480, QImage.Format_RGB32).save(str(tmp_path / "f" / "a.jpg"))
    tb = QTextBrowser()
    tb.setSearchPaths([str(tmp_path)])
    DV.show_markdown(tb, '| a | b |\n|---|---|\n| ① | <img src="f/a.jpg" width="240" alt="① 시작"><br>10:00:00 |\n\n## 부록\n끝')
    imgs = []
    b = tb.document().begin()
    while b.isValid():
        it = b.begin()
        while not it.atEnd():
            f = it.fragment().charFormat()
            if f.isImageFormat():
                imgs.append((f.toImageFormat().width(), f.toImageFormat().height()))
            it += 1
        b = b.next()
    text = tb.toPlainText()
    assert imgs == [(240, 180)] and "10:00:00" in text and "부록" in text and "<br>" not in text
    assert app is not None
