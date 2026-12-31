# HMI 파트 상세 (chan) — 작업자 화면·관제·기록

M0609 보도블록 자동 시공에서 **작업자가 보는 모든 화면과 그 뒤의 연결·안전·기록**을 맡은 파트입니다.
로봇을 직접 움직이는 공정 로직(적재·평탄화·설치·검사)은 각 담당 노드에 있고, HMI 는 그 노드들과 약속한 토픽으로만 주고받습니다.

발표 자료(PPT)용으로 **무엇을 만들었고, 어떤 로직·알고리즘으로 동작하는지**를 주제별로 적었습니다. 날짜별 변경 기록은 [HMI 안내](../../../ws_cobot2/doc/paving_hmi.md)에 있습니다.

| # | 문서 | 핵심 |
| --- | --- | --- |
| 1 | [구조와 통신](01_구조_통신.md) | 노드·토픽 구성, JSON 약속(protocol), 상태 기계, hmi_link, 하트비트, 수동 조작 |
| 2 | 화면: 2D·3D·AR (작성 예정) | 탭 구성, DualView, 실좌표 3D 작업장, M0609 순기구학, AR 투영(hand-eye) |
| 3 | 공정별 화면 (작성 예정) | ① 적재대(3장 더미) · ② 평탄화 v2(보간·실시간 쓸림) · ③ 설치(쥔 장수) · ④ 깊이 단차 · 부분 보수 |
| 4 | 안전과 인터락 (작성 예정) | 사전 정지 감시(guard), CCTV 사람 감지, 공통 잠금(interlock), 알람, 권한·로그인 |
| 5 | 남은 시간 예측 (작성 예정) | 시뮬 초기값 + 단계별 RLS + 몬테카를로 구간, ②·④ 지수 평균 |
| 6 | 음성·대화·AI 보고서 (작성 예정) | STT, 명령 이해(목록 제한 LLM), 계획 대화, TTS, Gemini 보고서 |
| 7 | DB 기록·열람·웹 (작성 예정) | SQLite 24개 표, 파트별 지표, 공정 사진, 웹 대시보드 |
| 8 | [CPU 최적화 · 트러블슈팅](트러블슈팅_CPU.md) | 측정 방법, 병목(%의 %), drain 수정, 3D 20 fps·변화 기반 다시 그리기 |

## 한눈에 보는 구성

```
             ┌──────────── 작업자 PC ────────────┐
 작업자 ───▶ │ HMI (PyQt5 + rclpy, paving_hmi)     │ ──/paving/cmd──▶  작업 노드 block_place_stock (+hmi_link)
             │  · 2D/3D/AR 화면, 음성, 안전 감시    │ ◀─/paving/status── (10 Hz JSON)
             │ DB 기록 노드 (SQLite)                │ ──flat/tamp/inspect/repair 요청──▶ 평탄화·다짐·검사·보수 노드
             │ 웹 대시보드 (HTTP + CCTV YOLO)        │ ◀─ /dsr01/joint_states, 두산 서비스(힘·토크·상태)
             └──────────────────────────────────────┘
```

## 코드 규모 (12-31 기준)

| 영역 | 파일 | 줄 |
| --- | --- | --- |
| HMI 본체·화면 | `hmi_main.py`, `view3d.py`, `real3d.py`, `flat_v2.py`, `sand_view.py`, `depth_view.py`, `ar_view.py`, `insp_view.py`, `plan_editor.py`, `robot_model.py` | 약 11,900 |
| 약속·안전·계산 | `protocol.py`, `guard.py`, `eta.py`, `pattern.py`, `auth.py`, `cctv.py` | 약 1,800 |
| 음성·AI | `stt.py`, `tts.py`, `gemini.py`, `voice_agent.py`, `plan_voice.py`, `dialog.py`, `chat_window.py`, `report_ai.py` | 약 1,400 |
| 기록 | `db_logger.py`, `db_view.py` | 약 1,700 |
| 작업 노드 연결 | `paving_task/hmi_link.py` | 1,180 |
| 웹 | `backend/app/main.py`, `frontend/src/*.js` | 약 1,300 |
| 시험 | `paving_hmi/test/*.py` | 183개 통과 |
