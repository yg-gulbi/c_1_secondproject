# paving_stock · 자재 수량 확인 (02)

[ws_cobot2](../README.md) · [자재·포설 설계](../../docs/parts/pick-place/placement.md)

손목에 단 RealSense D435의 **깊이 영상만으로** 블록 기둥의 층 수를 셉니다. 학습 모델은 쓰지 않습니다. 블록 불량 판정(객체 검출)은 이 패키지의 범위가 아닙니다.

## 구성

| 파일 | 용도 | 입력 → 출력 |
| --- | --- | --- |
| `paving_stock/stack_count.py` | 맵 없이 깊이 사진 한 장에서 기둥을 찾아 개수 계산 | 깊이(mm), K, 선택: 카메라 자세 → 기둥별 개수·윗면 높이·BASE 좌표·신뢰도 |
| `paving_stock/stock_depth.py` | 칸 위치를 아는 적재대에서 촬영 자세 한 곳으로 4칸 계산, D435 토픽 수신 | 기준 파일 `~/c1_logs/stock_depth.json` + 깊이 → 칸별 개수 |
| `config/T_gripper2camera.npy` | TCP → 카메라 변환 4x4 [mm] | jhk `paving_vision` 재보정 값 (TCP `GripperDA_v1` 228 mm, 12-23) |
| `test/` | 합성 깊이 영상 시험 9개 | `pytest` |

## 알고리즘 (`stack_count.py`)

| 단계 | 처리 | 기준값 |
| --- | --- | --- |
| 1 바닥 평면 | 깊이 점을 역투영해 RANSAC 평면 → SVD 재적합 | 200회, 허용 3 mm, 최대 6,000점 |
| 2 높이 지도 | 픽셀마다 바닥 평면에서 카메라 쪽 거리 | |
| 3 솟은 덩어리 | 높이 > 0.4층 → 닫기·열기 → 8방향 연결 요소 | 블록 1층 15 mm |
| 4 계층 분할 | 실제 크기로 분류. 넓은 판(받침판)은 그 면을 새 바닥으로 삼아 안에서 다시 탐색 | 잡티 < 35 mm, 기둥 35~250 mm, 최대 3단 |
| 5 윗면 | 가장자리를 깎고 윗면 근처 점만 RANSAC 평면 | 허용 2 mm, 최대 800점 |
| 6 개수 | 중심 광선과 윗면 교점 → 올라선 면까지 거리 ÷ 15 mm 반올림 | |
| 7 신뢰도 | 하나라도 벗어나면 `ok=False`와 이유 | 평면 일치 60 %, 정수 오차 0.3층, 기울기 6° |

세는 값은 **층 수**입니다. 한 층에 블록을 여러 개 나란히 두면 블록 수와 다릅니다. 붙어 있는 기둥은 한 덩어리로 묶일 수 있습니다.

## 실행

```bash
colcon build --packages-select paving_stock && source install/setup.bash
ros2 run paving_stock stack_count depth.png --K 615 615 320 240 --color color.jpg --out result.png
#   --meta meta.json 에 "K", "T_base_cam" 이 있으면 BASE 좌표까지 출력
```

칸 위치를 아는 적재대에서 기준을 찍을 때는 bringup과 realsense를 켠 뒤 실행합니다. 로봇이 촬영 자세로 움직입니다.

```bash
ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true
ros2 run paving_stock stock_depth_calib --ros-args -p counts:="[6,6,6,6]"
```

## 검증

| 시험 | 조건 | 결과 |
| --- | --- | --- |
| `test_stack_count.py` | 받침판(20 mm) 위 4기둥 6·3·1·4층 + 작업대 위 1기둥 2층, 카메라 5° 기울임·20° 회전, 잡음 0.7 mm, 구멍 3 % | 개수 모두 일치, 위치 오차 약 2 mm, 계산 약 0.3 s |
| 〃 | 층 경계(3층 + 7 mm) | `ok=False`, 이유 "층" |
| `test_stock_depth.py` | 칸 4개, 0~6층 조합, 기울기 12°, 구멍 90 % | 개수 일치, 애매·기울기·구멍은 재확인 |
| 가짜 카메라 토픽 | 합성 깊이를 30 Hz로 발행 | 수신부터 판정까지 약 1 s |

실제 D435 영상, hand-eye 정확도, 블록 표면의 깊이 결손은 아직 확인하지 않았습니다.

## 적재대 비전 방식 (2026-12-23, rack-vision.md 반영)

기준 파일(`~/c1_logs/stock_depth.json`)이 없으면 이 방식으로 셉니다(`stock_depth.measure_rack`).

| 항목 | 값 |
| --- | --- |
| 촬영 자세 | TCP `[320, 15, 275, 131.15, 179.97, 131.66]` (228 mm), 깊이 8장 중앙값 |
| 칸 좌표 | 1 (280.01, 152.38), 2 (280.01, 40.01), 3 (229.01, 152.38), 4 (229.01, 40.01) |
| 맨 위 블록 | 칸 근처 가장 높은 면(±6 mm, 가장자리 튀는 점 제거) → 기울어진 사각형: X, Y, 윗면 Z, 각도, 길이·폭. 색은 **밝기(LAB L)만** 쓰고 빨간 조건·비율은 쓰지 않음. 기준은 L > 90이고, 크기가 안 맞으면 110 → 130 → 70 → 50 순서로 다시 잼 |
| 적재판 높이 | **매번 사진에서 실측** (칸 둘레 11.0 ± 10 mm 점의 중앙값). 안 보이면 다른 칸 값, 그것도 없으면 11.0 |
| 개수 | round((윗면 Z − 적재판 Z) / 15) |
| 집지 않음 | 길이 70~79·폭 22~28.5 mm 밖, 윗면 Z가 층 높이에서 6 mm 넘게 벗어남 |
| 불량 | `measure_rack`은 판정 안 함. 작업 노드가 같은 사진으로 `defect.py`의 `make("auto")`를 불러 판정 |
| 집는 위치 | 찾은 X − 1.7 mm, Y, 윗면 Z, 각도 |
| 보정 확인 | 실측 적재판이 11.0에서 4 mm 넘게 다르면 "카메라 보정 다시" 경고 |

**카메라 보정(hand-eye)** 패키지 값은 rack-vision.md 1의 재보정 값(TCP 228 mm)입니다. 작업 시작 때(또는 카메라를 건드린 뒤) 맵이 보이는 사진 5장쯤(그리퍼 90° 회전, 위치 이동 포함)으로 `ros2 run paving_stock handeye_refine <사진 폴더>`를 돌리면 X·Y·회전을 다시 맞춰 `~/c1_logs/handeye/T_gripper2camera_live.npy`에 저장하고, 이후 측정은 이 값을 먼저 씁니다. 사진 쌍 어긋남이 2 mm를 넘으면 저장하지 않습니다. 높이 방향은 이 방법으로 정하기 어려워 매 측정의 적재판 실측으로 확인합니다.

> **추후 YOLO로 대체 (2026-12-23 결정)** 블록 불량(외관) 판정은 객체 인식(YOLO)으로 바꿉니다. 적재대에서 한 번 보는 것이 아니라 블록을 포설하는 동안 상시 검출하는 것이 맞기 때문입니다. `measure_rack`은 개수만 재고 `defect`는 항상 `None`입니다. 2026-12-23 사용자 "순수 개수 측정, 포설 때 계측할 거니까": 적재대 측정에서 빨강 조건과 빨강 비율 기록을 뺐습니다 (외곽은 461ce7f 처럼 밝기만). 불량 블록의 어두운 빨간 띠(L 약 82)가 바닥으로 빠져 토막 나는 문제는 밝기 기준을 70, 50으로 낮춰 다시 재서 막습니다 (jhk 2026-12-24).

## 블록 불량 판정 모듈 (2026-12-23)

적재대 **개수·위치**는 `stock_depth`가 적재 공정에서 맡고, **불량**은 포설할 때 블록을 집으러 가면서 다시 찍은 컬러 사진으로 `defect.py`가 판정합니다.

| 방법 | 판정 | 준비 |
| --- | --- | --- |
| `RgbDefect` (`make("rgb")`) | 찾은 윗면 안 빨간(LAB a > 145) 비율 > 0.15 → 불량 | 없음 |
| `YoloDefect` (`make("yolo")`) | 블록 가운데를 덮는 검출 박스가 `defect`(1)면 불량 | 가중치가 패키지에 들어 있음(`models/block_defect_yolo11n.pt`, 5.5 MB). `~/c1_logs/yolo/best.pt`가 있으면 그걸 먼저 씀. ultralytics 필요(아래 설치), 없으면 판정 못 함(`None`) |
| `AutoDefect` (`make("auto")`) | YOLO로 판정. YOLO가 답을 못 한 블록만 RGB로 판정. **`paving_task`가 쓰는 방법** | YOLO와 같음 |
| `BothDefect` (`make("both")`) | 하나라도 불량이면 불량 | 위 둘 |

쓰는 법: `det.check(bgr, 칸 결과, K, T)` → `{"defect", "score", "why"}`, 또는 `paving_task`의 `sequence.judge(slots, inspect=det.inspector(bgr, K, T))`.

**YOLO 학습 (Colab):** `train/block_defect_yolo_colab.ipynb`. 데이터 zip(오린 블록 840개·배경·실제 사진 210장 + `train/block_synth.py`)을 올리면 합성 3000장을 만들어 `yolo11n`으로 학습하고, 실제 사진으로 mAP를 확인한 뒤 `best.pt`를 내려받습니다.

**YOLO 가중치 (2026-12-23 Colab 학습):** yolo11n, 합성 3000장, 80에폭(T4 1시간). 실제 사진 210장 mAP50 0.999, mAP50-95 0.886, 불량 정밀도 0.995·재현율 0.987. 이 실제 사진은 합성 재료로 쓴 사진이라 점수가 높게 나왔을 수 있습니다. 손목 D435 새 사진으로 다시 확인해야 합니다. 사진 한 장 확인: `ros2 run paving_stock defect_check <사진>`.

**설치 (작업 노드를 켜는 PC, NVIDIA GPU):** sudo 없이 사용자 폴더에 설치합니다.

```bash
P="python3 -m pip install --user --break-system-packages"
$P --index-url https://download.pytorch.org/whl/cu124 torch==2.6.0+cu124 torchvision==0.21.0+cu124 "numpy<2" "setuptools<80"
$P --no-deps ultralytics==8.4.254 ultralytics-thop nvidia-ml-py ultralytics-platform
```

- GPU가 없으면 `cu124`를 모두 `cpu`로 바꿉니다. 코드는 같습니다.
- `--no-deps`를 빼지 마세요. `opencv-python`이 같이 설치되어 시스템 OpenCV 4.6을 가리고, 안에 든 Qt가 HMI와 충돌할 수 있습니다. `pip check`가 opencv-python이 없다고 하지만, 4.6으로 검출이 되는 것을 확인했습니다.
- 설치하지 않으면 시작 로그에 "YOLO 를 못 써서 빨간 비율로 대신함"이 나옵니다.

## 2026-12-24 적재대 블록 중심·각도: YOLO 회전 박스(OBB) (chan)
- 이유: 실기에서 깊이 사각형 맞추기로 잡은 중심이 블록 가운데에서 벗어나는 게 보임 → 회전 박스로 중심·각도.
- 역할 나눔: **개수·윗면 Z = 깊이 (그대로)**, **중심 X·Y·각도 = OBB** (꼭짓점 4개를 깊이로 잰 윗면 높이 평면에 투영).
- 가중치: `~/c1_logs/yolo/block_obb.pt` (또는 env `PAVING_RACK_OBB`). 없으면 지금처럼 깊이만 (`info["xy_from"]`, 칸마다 `r["xy_from"]` = obb|depth, `r["depth_xy"]` = 비교용 깊이 결과).
- 칸 고르기: 깊이로 찾은 중심에서 X 20 / Y 45 mm 안의 박스 (칸 간격 51·112 의 절반보다 작게). 박스 크기가 블록(70~79 x 22~28.5)이 아니면 안 씀.
- 학습: `train/block_defect_yolo_colab.ipynb` 6~7절 (`yolo11n-obb`). synth_obb 링크 폴더는 ultralytics 가 링크를 따라가 못 씀 → 6절이 synth/labels 를 OBB 라벨로 바꿔 끼움. 실기 PC 에 ultralytics 필요.
- 알려진 한계: 합성 데이터는 스펀지 위 낱장 블록을 위에서 찍은 것 → 적재대 더미(옆면이 보임)에서는 박스가 옆면까지 덮어 중심이 밀릴 수 있음.
  실기 사진에서 `depth_xy` 와 OBB 중심 차이를 보고, 크면 적재대 실사진을 라벨해서 추가 학습.
- 12-24 더미 장면: `block_synth.py synth --stack 0.5` → 그림 절반에 적재대 더미(2~4장, 아래 장은 짧은 변의 ±35% 밀림·±12° 틀어짐·어둡게),
  **맨 위 한 장만 라벨**. 조각마다 원래 찍힌 각(`own_angle`)을 빼고 돌림 (안 하면 아래 장이 30~40° 틀어짐). 노트북 8절.

### 2026-12-24 OBB 1차 모델 (CHAN_GRAB)
- `paving_stock/models/block_obb_yolo11n.pt` (yolo11n-obb, 합성 3000장·80에포크, 더미 장면 없음). md5 a6c51459063f7376d23c269857689918
- 합성 val mAP50 1.0 / mAP50-95 0.986. 실사진 210장(OBB 라벨): mAP50 0.987 / mAP50-95 0.851, 불량 P 0.999 R 1.0
  (정상 P 0.49 는 실사진 라벨이 칸 블록 4개만 있어서 나머지 블록이 오검출로 세어진 것)
- 찾는 순서: env `PAVING_RACK_OBB` → `~/c1_logs/yolo/block_obb.pt` → 패키지 models. ultralytics 가 없으면 깊이만
- 중심 X·Y·각도만 박스로, 개수·윗면 높이는 깊이 그대로. 박스가 블록 크기가 아니거나 칸에서 멀면 깊이 결과
- 2차(더미 장면 `--stack 0.5`) 학습 중 → 결과 보고 교체

## OBB 4차 모델 (12-24)

`models/block_obb_v4.pt` (md5 `ddac3ac729d8df74e92917af2619a0a5`, 구글 드라이브 `MyDrive/paving_models/`에도 있음). `stock_depth.obb_detector()`가 기본으로 씁니다 (`~/c1_logs/yolo/block_obb_v4.pt` → 패키지 4차 → 패키지 1차 순서, `PAVING_RACK_OBB`로 바꿈).

- 학습 (`train/colab_v4.py`, Colab T4 44분): 1차 모델에서 이어 학습 50 epoch. 합성 3000장(옆면·더미·실배경) + 실제 적재대 사진 12장을 20장씩 복사해 섞음.
- 실제 적재대 사진 22장을 칸마다 번갈아 나눠 12장은 학습, **10장은 평가용으로 떼어 둠**.

| 실제 적재대 사진 | 1차 | 4차 |
|---|---|---|
| 평가 10장 (학습에 안 씀) | 5/10 | **10/10** |
| 22장 전체 (12장은 학습에 씀) | 8/22 | 21/22 |

통과 = 박스 크기가 블록 크기 범위 안 (`_size_ok`). 평가 10장에서 4차 박스 중심과 깊이 중심 차이: 평균 X +0.73 Y +0.26 mm, 최대 X 1.71 Y 0.75 mm, 각 1.39°.
평가 사진이 10장뿐이고 같은 날 같은 적재대라, 실기에서 다시 확인해야 합니다. 이 PC에는 `ultralytics`가 없어서 OBB를 못 쓰고 깊이 결과로 돌아갑니다 (`pip install ultralytics` 필요).
