# 실행 명령어

[워크스페이스](../README.md) · [블록 설치 노드](../src/paving_task/README.md) · [적재대·YOLO](paving_stock.md) · [HMI](paving_hmi.md)

> **`real_robot:=true`로 켜고 HMI 버튼을 누르면 실제 로봇이 움직입니다.** 주변을 비우고 비상정지 버튼 옆에서 실행하세요. 작업 노드는 한 대의 PC에서 하나만 켭니다.

작업 PC(ms-01) 기준입니다. `~/.bashrc`에서 ROS Jazzy와 `ROS_DOMAIN_ID=10`이 설정됩니다. 로봇 IP는 `192.168.1.100`입니다.

## 1. 빌드 (코드를 바꾸거나 받은 뒤)

```bash
source ~/cobot2_ws/install/setup.bash
cd ~/c_1_secondproject/ws_cobot2
colcon build
source install/setup.bash
```

HMI는 1차 패키지 `paving_scraper`가 필요합니다. 새 PC이거나 `install/`을 지웠다면 한 번 빌드합니다.

```bash
colcon build --base-paths src ~/Yarikkiri-Construction-main/ws_cobot1/src/paving_scraper
```

YOLO 설치는 [paving_stock.md](paving_stock.md)의 "설치"를 봅니다.

## 2. 실제 로봇

**터미널 1: 로봇, 그리퍼, 카메라**

```bash
source ~/cobot2_ws/install/setup.bash
ros2 launch m0609_rg2_bringup bringup.launch.py mode:=real host:=192.168.1.100 camera:=true
```

`roboton` 별칭에는 `camera:=true`가 없으므로 위 명령을 쓰거나 `roboton camera:=true`로 켭니다.

**터미널 2: HMI + `block_place_stock` + DB 기록**

```bash
source ~/c_1_secondproject/ws_cobot2/install/setup.bash
ros2 launch paving_hmi paving.launch.py real_robot:=true
```

로그에서 두 줄을 확인합니다.

- `불량 판정: YOLO (...)`: `YOLO 를 못 써서`가 나오면 빨간 비율로 판정하는 중입니다.
- `HMI [시작]을 기다리는 중`: 준비가 끝났습니다.
- `부분 보수 요청 대기`: 07 부분 보수 노드(`repair_serve`)가 켜졌습니다 (12-28, HMI ④ [부분 보수 (로봇)]).

**HMI 순서**

1. 관리자로 로그인합니다.
2. [① 재고 측정]으로 4칸의 개수와 불량 칸이 맞는지 봅니다. 로봇이 적재대 위로 움직입니다.
3. [시공 계획 짜기 · 적용]에서 구역과 패턴을 적용합니다. ② 평탄화(12-29)와 ④ 단차 검사(12-28)는 켜 두면 [시작]에 포함됩니다. ④는 ③이 끝나면 HMI가 이어서 요청합니다.
4. [시작]을 누릅니다. 재고 확인 → ② 평탄화(같은 launch가 켜는 영광 v2 `flatten_serve`) → 인도 전체 다지기 → 면을 재서 HMI에 물음([그대로 사용] / [재시도] / [정지]) → ③ 설치 순서입니다. 스크래퍼와 다짐판이 제 받침에 꽂혀 있어야 합니다.
   - 평탄화는 스크래퍼를 집어 실제로 쓸므로 처음에는 비상정지 옆에서 봅니다. 인도 위에 손이나 물건이 있으면 기다리고, 60초가 지나면 불합격으로 묻습니다.
   - 평탄화 중 정지하면 스크래퍼를 쥔 채 멈출 수 있습니다. 치운 뒤 HMI(launch)를 껐다 켭니다.
5. ④를 계획에서 껐으면 다 놓은 뒤 [④ 단차 검사] 버튼을 누릅니다. 검사 때는 로봇이 인도 위에서 한 번, 블록 3개씩 4자리로 가서 깊이로 단차를 잽니다(약 30초). 블록에는 닿지 않습니다. 롤러 검사 노드(`inspect_node`)는 같이 켜지 않습니다.
6. 단차가 남은 칸은 검사 결과 팝업이나 ④ 탭의 [부분 보수 (로봇)]으로 칸을 골라 보수합니다. 그리퍼는 비어 있고 스크래퍼·다짐판은 받침에,
   도로의 블록 놓을 곳은 비어 있어야 합니다. 멈출 때는 [보수 멈춤] (로봇 정지, 쥔 것이 있으면 팝업 안내대로).

**끄기:** [정지]를 누르고 로봇이 멈춘 뒤 HMI 창을 닫습니다. 작업 노드와 DB 기록도 같이 꺼집니다. bringup은 터미널 1에서 Ctrl+C로 끕니다.

## 3. 모의 (로봇에 명령을 보내지 않음)

```bash
source ~/c_1_secondproject/ws_cobot2/install/setup.bash
ROS_DOMAIN_ID=81 ros2 launch paving_hmi paving.launch.py
```

작업 노드로 `paving_task`의 모의 로봇이 켜집니다. HMI의 급정지 버튼은 두산 서비스를 직접 부르므로, 실제 로봇이 켜져 있어도 닿지 않게 도메인을 나눕니다.

## 4. 따로 켜기

launch와 같이 켜지 마세요. 작업 노드가 둘이면 HMI 명령을 둘 다 받습니다.

```bash
ros2 run paving_task block_place_stock                                       # 작업 노드 (실제 로봇)
ros2 run paving_task block_place_stock --ros-args -p place_tilt:=false       # 가로 블록도 기울이지 않고 놓기 (세로는 원래 안 기울임)
ros2 run paving_task block_place_stock --ros-args -p pick_check:=false       # 집은 뒤 적재대를 다시 찍지 않기
ros2 run paving_hmi paving_hmi                                               # HMI
ros2 run paving_hmi paving_db_logger                                         # DB 기록
```

## 5. 확인 (로봇을 움직이지 않음)

```bash
ros2 node list                                      # 켜진 노드
ros2 topic hz /camera/color/image_raw               # 컬러 영상
ros2 topic hz /camera/aligned_depth_to_color/image_raw   # 깊이 영상
ros2 run paving_stock defect_check <사진 파일>        # 사진 한 장에 YOLO 돌리기
```

자동 시험 (1번 빌드와 `source`를 먼저 합니다. 예전 빌드가 남아 있으면 실패합니다):

```bash
cd ~/c_1_secondproject/ws_cobot2/src
for p in paving_stock paving_task paving_vision paving_hmi; do (cd $p && python3 -m pytest -q test); done
```

## 문제가 생기면

| 증상 | 확인할 것 |
| --- | --- |
| `두산 서비스 ... 못 찾음`, `컨트롤러 응답 없음` | 터미널 1의 bringup이 켜져 있는지, 도메인이 10인지 |
| `신호가 없음: 카메라` | bringup을 `camera:=true`로 켰는지 |
| `No module named 'paving_scraper'` | 1번의 `paving_scraper` 빌드 |
| 바꾼 코드가 적용되지 않음 | 다시 빌드하고 `source install/setup.bash`를 했는지 |
| 비상정지 뒤 진행되지 않음 | 펜던트에서 비상정지를 풀고 launch를 다시 켜기 |
