# 블록 불량 기록 (2026-12-24 chan)

불량 판정·버리기는 다른 담당자. HMI 파트는 **기록 자리와 메시지 형식**만 정함. 판정할 때마다 아래 토픽에 한 줄 보내면 DB·HMI 에 남음.

## 토픽 `/paving/block_defect` (std_msgs/String, JSON)
```json
{"slot": 3, "layer": 5, "judge": "defect", "method": "yolo", "score": 0.91,
 "action": "discard", "image": "/home/.../stock_images/xxx_color.jpg", "msg": "모서리 깨짐"}
```
| 키 | 값 | 필수 |
|---|---|---|
| judge | `defect` 불량 / `ok` 정상 / `unknown` 재확인 | ✓ |
| slot | 적재대 칸 1~4 | |
| layer | 그 칸 남은 개수 (맨 위 층) | |
| method | `yolo`, `rgb` 등 | |
| score | 0~1 (NaN 안 됨) | |
| action | `discard` 버림 / `skip` 건너뜀 / `use` 사용 / `""` | |
| image, msg | 사진 경로, 메모 | |

틀린 메시지는 버리고 DB events 에 경고 한 줄 (`잘못된 불량 기록 버림: 이유`).

## 남는 곳
- DB `block_defects` 표: 시각, 실행 번호(run_id), 칸, 층, 판정(불량·정상·재확인), 방법, 점수, 조치(버림·건너뜀·사용), 사진, 메모, 원문 JSON
- DB `events` (kind=defect) 한 줄, HMI 로그 한 줄 (`블록 불량: 적재대 3번 칸 (5층) · yolo 0.91 → 버림`)
- HMI [DB 열람] → 「블록 불량」

## 시험해 보기
```
ros2 topic pub --once /paving/block_defect std_msgs/msg/String "{data: '{\"slot\": 3, \"judge\": \"defect\", \"action\": \"discard\"}'}"
```

## 2026-12-24 불량 버리기 (chan, block_place_stock)
- 적재대 사진에서 칸 맨 위가 불량이면(`defect is True`) 그 한 장을 **긴 변 양 끝으로 잡아 적재대 옆 철판에** 놓고, 다시 찍은 뒤 그 칸 나머지를 평소처럼 씀.
- 재고 계산(`usable`): 버리기가 켜져 있으면 불량 칸 = `개수 - 1`, 꺼져 있으면 예전처럼 0 (치우기 전에는 못 집음).
- **기본은 꺼짐** (철판 좌표를 아직 안 잼). 켜기: 실기에서 철판 위 TCP 를 재서
  `ros2 run paving_task block_place_stock --ros-args -p discard_xy:="[x, y]" -p discard_z:=<철판 윗면 BASE Z>`
- 철판에는 Y 로 30 mm 씩 옆에 늘어놓음 (최대 4개, 넘으면 HMI 에 "철판 비우기" 물음 → [재시도]). 놓는 높이 = 블록 밑면이 철판 위 3 mm.
- 잡기는 평소 가로 잡기와 같은 접촉 감지 하강. 못 잡으면 HMI 에 물음.
- 시험: `test_block_place.py::test_defect_top_discarded_to_plate`.
