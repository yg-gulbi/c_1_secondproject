# 관제 웹 (읽기 전용) — 2차

12-28 chan. 사용자: "웹 UI도 단순히 볼 수 있게, 기능 추가된 것들만 모니터링할 수 있게".

## 무엇
- 1차 관제 웹(c-1 저장소 `backend/app/main.py`, `frontend/src`, 같은 작성자)을 2차 저장소 `backend/app/main.py`, `frontend/src/` 로 가져옴.
  2차 `paving_hmi.protocol` 로 그대로 돌아감. 명령을 보내는 경로는 없음 (POST·PUT·DELETE 는 405).
- 2차에서 더한 기능을 보여 주는 칸을 추가함.

| 화면 | 보이는 것 | 어디서 |
|---|---|---|
| 위 줄 | 로그인 사용자 | `/paving/cmd` login·logout, `/paving/hmi_log` user |
| 진행 칸 | 남은 시간 (시작·남은 시간·종료 예정, 설치 끝이면 실제·처음 예측·칸 오차) | HMI 가 보내는 `/paving/eta` 를 그대로 (12-31: 웹이 따로 하던 계산은 뺌, HMI 가 꺼지면 안 보임) |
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

## 2026-12-28 CCTV 접근 감시 (chan)
사용자: "웹페이지는 CCTV 도. LOGI 카메라로 사람이 로봇 근처를 지나가면 HMI 에 전송하고 일시정지, TTS 로 '접근 제한 구역입니다',
HMI 에는 알람창으로 '민간인이 작업구역 근처로 들어왔습니다'" / "CCTV 는 HMI 가 아니라 UI(웹)에, 거기서 발견되면 알려 주게" / 재개는 작업자 [재개].

| 어디 | 하는 일 |
|---|---|
| 웹 (`backend/app/main.py` + `paving_hmi/cctv.py` CctvWorker) | Logi C270(`/dev/video0`) → YOLOv8n COCO 공식 모델(사람, 이 PC 에서만) → 접근 제한 구역 판정 → `/paving/cctv` 보냄, 화면 `/cctv.mjpg` |
| HMI (`hmi_main.cctv_tick`) | 침입 시작: 자동 운전 중이면 일시정지(권한과 관계없이) + 알람창 + TTS "접근 제한 구역입니다."(급한 안내: 쌓인 안내 건너뛰고 말하던 것 끊음, 10초마다 다시). 사람이 있는 동안 [시작]·[재개] 막음. 나가면 로그, 작업자가 [재개] |
| DB (`db_logger.py`) | `cctv_events` (들어옴·나감, 사람 수, 작업 상태). HMI [DB 열람] 「CCTV 접근」 탭, 웹 작업 이력 |

- 판정: 사람 박스의 발 위치(아래 가운데)가 구역 안이거나 박스의 절반 이상이 구역과 겹치면 안 (가까이 앉아 발이 화면 밖으로 잘린 사람도 잡힘).
  떨림 거름: 2프레임 연속이면 시작, 1.5초 동안 없으면 끝.
- 화면 색: 초록 박스 = 사람·구역 밖, 빨간 박스 = 구역 안, 주황 테두리 = 구역 (침입 중 빨강).
- 구역: `-p cctv_zone:="[x1,y1,x2,y2,...]"` (화면 0~1). 기본은 화면 가장자리 5% 뺀 전체 → 카메라 자리가 정해지면 로봇 둘레로 맞춰야 함.
- 카메라·모델이 없어도 작업은 계속 (CCTV 는 보조 감시): 웹은 "영상 없음" 표시·5초마다 다시 연결, HMI 는 "[CCTV] 감시 안 됨" 로그.
- 설치 (12-28): `~/.venvs/yolo` (--system-site-packages, CPU torch + ultralytics), 모델 `~/c1_logs/yolo/yolov8n_coco.pt`
  (github ultralytics/assets v8.3.0, md5 95a2449609c73cd69a072b09daaff0cc, 80종 중 0 = person 확인).
  실행: `~/.venvs/yolo/bin/python backend/app/main.py --ros-args -p cctv_device:=0`
- 확인 (가상, 도메인 84, task_sim + HMI + 웹, 사람 사진으로 만든 시험 영상): 침입 → HMI 일시정지·알람창, 사람 있을 때 [재개] 막힘,
  나간 뒤 [재개] → 진행, cctv_events 들어옴·나감 2줄. C270 실영상에서 앉은 사람 감지·판정 확인. 시험 test_cctv.py.
- 급한 안내 확인: 안내 3개가 쌓인 상태에서 CCTV 안내 → 쌓인 것 건너뜀·말하던 것 끊고 바로 재생 (스피커 음소거라 재생 기록으로 확인).

### 모델 파일 같이 넣음 · 다른 PC 설치 (12-28 chan, 사용자 "모델 넣어서 찬에 푸시")
- `paving_hmi/models/yolov8n_coco.pt` (6.5 MB, md5 95a2449609c73cd69a072b09daaff0cc) → 빌드하면 `share/paving_hmi/models/` 에 설치.
  `~/c1_logs/yolo/yolov8n_coco.pt` 가 없으면 이 파일을 씀 (`cctv.model_path`). API 가 아니라 이 PC 에서 돌림, 영상은 밖으로 안 나감.
- 다른 PC 에서 사람 감지를 쓰려면 ultralytics 만 설치 (시스템 파이썬은 안 건드림):
```bash
python3 -m venv --system-site-packages ~/.venvs/yolo
~/.venvs/yolo/bin/pip install --index-url https://download.pytorch.org/whl/cpu torch torchvision
~/.venvs/yolo/bin/pip install "numpy<2" ultralytics "opencv-python-headless<4.11"
```
- 실행: `cd ws_cobot2 && source install/setup.bash && ~/.venvs/yolo/bin/python ../backend/app/main.py --ros-args -p cctv_device:=0`
