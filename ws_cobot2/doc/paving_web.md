# 관제 웹 (읽기 전용) — 2차

12-28 chan. 사용자: "웹 UI도 단순히 볼 수 있게, 기능 추가된 것들만 모니터링할 수 있게".

## 무엇
- 1차 관제 웹(c-1 저장소 `backend/app/main.py`, `frontend/src`, 같은 작성자)을 2차 저장소 `backend/app/main.py`, `frontend/src/` 로 가져옴.
  2차 `paving_hmi.protocol` 로 그대로 돌아감. 명령을 보내는 경로는 없음 (POST·PUT·DELETE 는 405).
- 2차에서 더한 기능을 보여 주는 칸을 추가함.

| 화면 | 보이는 것 | 어디서 |
|---|---|---|
| 위 줄 | 로그인 사용자 | `/paving/cmd` login·logout, `/paving/hmi_log` user |
| 진행 칸 | 남은 시간 (시작·남은 시간·종료 예정, 설치 끝이면 실제·처음 예측·칸 오차) | HMI와 같은 `eta.py` + `paving_task.eta_sim` 을 웹이 따로 계산 |
| 2차 추가 기능 칸 | 남은 시간, 적재대 칸별 개수(깊이), 블록 불량(불량·정상·재확인·불량률·최근 3건), 중단 지점, 음성 안내(TTS) 최근 5건, 음성 명령(STT) 최근 4건 | `/paving/status`, `/paving/block_defect`, `/paving/hmi_log` (kind=tts·eta, `[음성]` 로그) |
| 작업 이력 → 시공 상세 | 적재대 재고 측정, 블록 불량, 평탄화 높이 지도, 단차 검사 회차, 남은 시간 결과, 중단 지점, 음성 안내 | DB 표 (`db_logger.py` 12-28 추가 표, `block_defects`). 표가 없거나 비면 그 칸은 안 그림 |

## 실행
```bash
cd ws_cobot2 && source /opt/ros/jazzy/setup.bash && source install/setup.bash
python3 ../backend/app/main.py                                   # http://<IP>:8000
python3 ../backend/app/main.py --ros-args -p port:=8077 -p host:=127.0.0.1 -p db_path:=<DB 파일>
```

## 확인 (12-28, 가상)
- 도메인 83, task_sim + db_logger(임시 DB) + HMI + 웹, 블록 불량 시험 메시지:
  `/api/snapshot` extra 에 남은 시간·사용자(admin)·불량(불량률)·안내가 들어오고, 화면 「2차 추가 기능」·작업 이력 상세에 새 표가 보임.
- 같은 시험에서 찾은 것: task_sim 은 action 에 "[모의]" 가 없어 HMI 가 가상 실행의 설치 시간 모델을 `~/c1_logs/eta/model.json` 에
  실기 값처럼 저장했음 → task_sim 상태에 `"sim": true` 를 넣고 HMI 는 그때 저장하지 않음. 고친 뒤 다시 돌려 저장 안 됨(saved 0) 확인.
  오늘 시험으로 생긴 model.json 은 실기 값이 아니라서 치움 (오늘 처음 생긴 폴더, 실기 기록 없음).

## 한계
- 음성 명령은 HMI 로그 글(`[음성]` 로 시작)로 받음. 전용 토픽이 아님.
- 웹이 늦게 켜지면 그 전의 안내·불량은 실시간 칸에 없음 (작업 이력 DB 에는 있음).
