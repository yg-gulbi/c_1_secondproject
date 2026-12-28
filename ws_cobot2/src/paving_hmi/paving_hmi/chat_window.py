"""대화창 팝업 (12-28 chan, 사용자 "대화상자 누르면 팝업으로 대화창 띄워"). 주고받은 말을 말풍선으로 쌓음.

말하기는 창 아래 말풍선 버튼 (HMI·계획 창의 말풍선과 같은 녹음기). 창을 닫으면 대화 끝. 흐름은 hmi_main (talk_*).
"""
import html

from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import QDialog, QHBoxLayout, QLabel, QPushButton, QTextBrowser, QVBoxLayout

from paving_hmi.plan_editor import set_mic_button


class ChatWindow(QDialog):
    def __init__(self, parent, title, on_mic, on_close):
        super().__init__(parent)
        self.setWindowTitle(title)
        self.setModal(False)
        self.setWindowFlag(Qt.WindowStaysOnTopHint, True)
        self.resize(460, 560)
        self.on_close = on_close
        v = QVBoxLayout(self)
        self.view = QTextBrowser()
        self.view.setOpenLinks(False)
        self.view.setStyleSheet("QTextBrowser { background: #f4f6f7; border: none; font-size: 15px; }")
        v.addWidget(self.view, 1)
        self.lbl = QLabel("")
        self.lbl.setWordWrap(True)
        self.lbl.setStyleSheet("color:#5d6d7e;")
        v.addWidget(self.lbl)
        row = QHBoxLayout()
        self.btn_end = QPushButton("대화 끝")
        self.btn_end.clicked.connect(self.close)
        self.btn_mic = QPushButton()
        set_mic_button(self.btn_mic)
        self.btn_mic.setFixedSize(64, 44)
        self.btn_mic.clicked.connect(on_mic)
        row.addWidget(self.btn_end)
        row.addStretch(1)
        row.addWidget(self.btn_mic)
        v.addLayout(row)
        self.lines = []

    def add(self, who, text):
        """who: 'HMI' (왼쪽) | 'me' (오른쪽, 작업자) | 'note' (가운데 작은 글)."""
        t = html.escape(text or "")
        if who == "note":
            self.lines.append(f'<p align="center" style="color:#7f8c8d; font-size:12px;">{t}</p>')
        elif who == "me":
            self.lines.append('<table width="100%"><tr><td width="25%"></td><td align="right">'
                              f'<span style="background:#d6eaf8;">&nbsp;{t}&nbsp;</span></td></tr></table>')
        else:
            self.lines.append('<table width="100%"><tr><td>'
                              f'<span style="background:#ffffff;">&nbsp;🤖 {t}&nbsp;</span></td><td width="25%"></td></tr></table>')
        self.view.setHtml("".join(self.lines))
        self.view.verticalScrollBar().setValue(self.view.verticalScrollBar().maximum())

    def status(self, text):
        self.lbl.setText(text)

    def set_mic_state(self, rec, busy):
        set_mic_button(self.btn_mic, rec, busy)

    def closeEvent(self, e):
        cb, self.on_close = self.on_close, None
        super().closeEvent(e)
        if cb:
            cb()
