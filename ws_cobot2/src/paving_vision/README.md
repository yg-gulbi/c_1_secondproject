# paving_vision

RealSense 컬러·깊이 영상과 현재 TCP 자세로 노란 판 위 블록의 BASE 좌표를 구합니다. **로봇을 움직이지 않습니다.**

```bash
# 드라이버와 카메라(m0609_rg2_bringup, camera:=true)가 켜진 상태에서
cd ws_cobot2 && colcon build --packages-select paving_vision && source install/setup.bash
ros2 run paving_vision block_locator
ros2 service call /paving/locate_blocks std_srvs/srv/Trigger
```

| 출력 | 뜻 |
| --- | --- |
| `x`, `y`, `top_z` | 블록 윗면 중심 (BASE, mm) |
| `angle` | 긴 축과 BASE +X 사이 각도 (0~180°) |
| `spread_xy` | 프레임 간 위치 흔들림 최댓값 (mm) |
| `defective` | 불량 블록 여부 (빨간 표시) |

## 적재대 검사

```bash
ros2 service call /paving/inspect_rack std_srvs/srv/Trigger
```

층수는 CHAN의 [`paving_stock/stock_depth.py`](../paving_stock/paving_stock/stock_depth.py)로 세고, 맨 위 블록의 불량은 색으로 판정합니다. 카메라가 수직(3° 이내)이고 적재대 4칸이 모두 보이는 자세에서 부르면 칸마다 `status`(normal / defective / empty / unknown), `count`(층수), `red`(윗면의 빨간 비율)를 돌려줍니다. 화면 밖이거나 층수·색이 애매하면 정상으로 넘기지 않고 `unknown`으로 둡니다. **맨 위 블록만 보이므로** 갯수를 셀 때 한 번, 한 장 집어 새 블록이 드러날 때마다 다시 불러야 합니다. 칸 좌표는 파라미터 `slots_x`, `slots_y`, `rack_base_z`이며 칸 좌표의 기본값은 1차 코드의 값입니다. `rack_base_z`는 2026-12-23에 6층 윗면을 카메라로 재서 구한 BASE 높이 11 mm입니다. TCP가 228 mm가 아니면 측정을 거부합니다. 1차 높이값을 쓰려면 [TCP 228 mm 전환](../../../docs/parts/system/tcp-228.md)을 먼저 보세요. 6층씩 쌓은 실제 적재대에서 4칸 모두 맞게 셌습니다. 1~5층과 불량이 맨 위에 있는 경우는 아직 실물로 확인하지 않았습니다.

## 인도 경계와 블록 자리

`paving_vision/bed.py`는 깊이로 위쪽 인도의 안쪽 경계를 찾고(`find_bed`), 패턴에 맞춰 블록 12개의 자리를 계산합니다(`layout`). 아직 ROS 서비스나 로봇 동작과는 연결하지 않았습니다. [패턴 B·C·D와 확인 범위](../../../docs/parts/pick-place/patterns.md)

## 범위와 한계

**적용 범위** `locate_blocks`의 검출은 촬영용 노란 판의 색을 기준으로 합니다. 실제 시공 맵은 배경이 달라 그대로 쓸 수 없으며, 맵 영상으로 검출 방식을 바꾸거나 학습해야 합니다.

**한계** 붙어 있거나 기대어 있는 블록, 판 밖의 블록, 화면 가장자리에 걸친 블록은 제외합니다. `config/T_gripper2camera.npy`는 TCP `GripperDA_v1` (228 mm) 기준입니다. 2026-12-23 카메라를 다시 단 뒤 생긴 약 1° 틀어짐을 맵 사진 5장으로 보정했습니다. 블록 1개를 놓은 시험에서 오차는 1.7 mm였습니다. 카메라를 건드리면 다시 보정해야 합니다.

시험: `python3 -m pytest -q test`
