"""DB 열람 창 (12-23 chan, 사용자 "DB 저장하잖아 그거 DB 열람 버튼 하나 만들어놔라, HMI에도").

db_logger 가 쓰는 SQLite(기본 ~/ws_cobot_pjt/paving_logs/paving.db)를 읽기 전용으로 열어 표로 보여 줌.
표 고르기 · 작업(run) 번호로 거르기 · 최근 N줄 · 새로고침 · CSV 저장. 쓰기는 하지 않음 (기록 중인 DB 를 막지 않게 ro).
"""
import csv
import os
import sqlite3

from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (QComboBox, QDialog, QFileDialog, QHBoxLayout, QHeaderView, QLabel, QPushButton, QSpinBox,
                             QTableWidget, QTableWidgetItem, QVBoxLayout)

DEFAULT_DB = os.path.expanduser("~/ws_cobot_pjt/paving_logs/paving.db")
TABLES = [("runs", "작업(run)"), ("alarms", "알람"), ("events", "이벤트·로그"), ("block_results", "블록 결과"),
          ("cycle_times", "공정 시간"), ("block_defects", "블록 불량"), ("robot_samples", "로봇 값 (10 Hz)")]


class DbViewer(QDialog):
    def __init__(self, parent=None, path=None):
        super().__init__(parent)
        self.path = path or os.environ.get("PAVING_DB", DEFAULT_DB)
        self.setWindowTitle("DB 열람")
        self.resize(1100, 620)
        v = QVBoxLayout(self)
        top = QHBoxLayout()
        self.cb_table = QComboBox()
        for t, name in TABLES:
            self.cb_table.addItem(name, t)
        self.cb_run = QComboBox()
        self.sp_limit = QSpinBox()
        self.sp_limit.setRange(10, 20000); self.sp_limit.setValue(500); self.sp_limit.setSuffix(" 줄")
        b_reload, b_csv = QPushButton("새로고침"), QPushButton("CSV 저장")
        for w in (QLabel("표"), self.cb_table, QLabel("작업 번호"), self.cb_run, QLabel("최근"), self.sp_limit):
            top.addWidget(w)
        top.addStretch(1)
        top.addWidget(b_reload); top.addWidget(b_csv)
        v.addLayout(top)
        self.lbl = QLabel("")
        self.lbl.setStyleSheet("color: #5d6d7e;")
        v.addWidget(self.lbl)
        self.tbl = QTableWidget()
        self.tbl.setEditTriggers(QTableWidget.NoEditTriggers)
        self.tbl.setSortingEnabled(True)
        self.tbl.horizontalHeader().setSectionResizeMode(QHeaderView.Interactive)
        v.addWidget(self.tbl, 1)
        self.cols, self.rows = [], []
        self.cb_table.currentIndexChanged.connect(self.load)
        self.cb_run.currentIndexChanged.connect(self.load)
        self.sp_limit.editingFinished.connect(self.load)
        b_reload.clicked.connect(self.reload)
        b_csv.clicked.connect(self.save_csv)
        self.reload()

    def _conn(self):
        if not os.path.exists(self.path):
            return None
        return sqlite3.connect(f"file:{self.path}?mode=ro", uri=True, timeout=2.0)

    def reload(self):
        """작업 번호 목록을 다시 읽고 표를 다시 그림."""
        keep = self.cb_run.currentData()
        self.cb_run.blockSignals(True)
        self.cb_run.clear()
        self.cb_run.addItem("전체", None)
        try:
            con = self._conn()
            if con:
                with con:
                    for rid, st, res in con.execute(
                            "SELECT id, started_at, result FROM runs ORDER BY id DESC LIMIT 200"):
                        self.cb_run.addItem(f"{rid}  ({(st or '')[:19]} {res or ''})", rid)
                con.close()
        except sqlite3.Error:
            pass
        i = self.cb_run.findData(keep)
        self.cb_run.setCurrentIndex(i if i >= 0 else 0)
        self.cb_run.blockSignals(False)
        self.load()

    def load(self):
        table, rid, lim = self.cb_table.currentData(), self.cb_run.currentData(), self.sp_limit.value()
        self.cols, self.rows = [], []
        try:
            con = self._conn()
            if con is None:
                self.lbl.setText(f"DB 파일 없음: {self.path} (DB 기록 노드 paving_db_logger 가 켜져야 쌓임)")
                self._fill()
                return
            with con:
                cols = [r[1] for r in con.execute(f"PRAGMA table_info({table})")]
                if not cols:
                    self.lbl.setText(f"{table} 표가 아직 없음")
                    self._fill()
                    return
                key = "id" if table == "runs" else "run_id"
                where, args = ("", [])
                if rid is not None and key in cols:
                    where, args = f" WHERE {key} = ?", [rid]
                order = "rowid DESC"
                self.rows = con.execute(f"SELECT * FROM {table}{where} ORDER BY {order} LIMIT ?", args + [lim]).fetchall()
                total = con.execute(f"SELECT COUNT(*) FROM {table}{where}", args).fetchone()[0]
            con.close()
            self.cols = cols
            self.lbl.setText(f"{self.path} · {table}: {len(self.rows)} / {total} 줄 (최근 것부터, 읽기 전용)")
        except sqlite3.Error as e:
            self.lbl.setText(f"DB 읽기 실패: {e}")
        self._fill()

    def _fill(self):
        self.tbl.setSortingEnabled(False)
        self.tbl.clear()
        self.tbl.setColumnCount(len(self.cols))
        self.tbl.setRowCount(len(self.rows))
        self.tbl.setHorizontalHeaderLabels(self.cols)
        for r, row in enumerate(self.rows):
            for c, val in enumerate(row):
                it = QTableWidgetItem()
                if isinstance(val, (int, float)):
                    it.setData(Qt.DisplayRole, round(val, 3) if isinstance(val, float) else val)
                else:
                    it.setText("" if val is None else str(val))
                self.tbl.setItem(r, c, it)
        self.tbl.setSortingEnabled(True)
        self.tbl.resizeColumnsToContents()

    def save_csv(self):
        if not self.cols:
            return
        name, _ = QFileDialog.getSaveFileName(self, "CSV 저장", os.path.expanduser(
            f"~/paving_{self.cb_table.currentData()}.csv"), "CSV (*.csv)")
        if not name:
            return
        with open(name, "w", newline="", encoding="utf-8-sig") as f:
            w = csv.writer(f)
            w.writerow(self.cols)
            w.writerows(self.rows)
        self.lbl.setText(f"저장함: {name} ({len(self.rows)} 줄)")
