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
- 불량 판정은 그대로 (YOLO `models/block_defect_yolo11n.pt` 우선, 못 쓰면 빨간 비율). **맨 위 한 장만** 불량으로 봄.
- 수량(`usable`): 맨 위가 불량인 칸 = `개수 - 1` (예전: 칸 전체 0).
- **항상 켬**: 맨 위가 불량이면 그 한 장을 잡아 **연보라 테이프 판의 빈 자리**에 놓고, 다시 찍은 뒤 그 칸 나머지를 씀.
  - 자리: 방금 찍은 적재대 사진에서 `paving_stock.discard_plate.find_spot` (연보라 마스크 + 깊이 평면 + 블록 크기 erode) → `eyes.plate()`
  - HMI: 멈추지 않고 **알림 팝업만** (`notice`, [닫기]). 판을 못 찾거나 빈 자리가 없거나 못 잡으면 그때만 묻는 팝업 ([재시도]/[정지])
  - 끄기 `-p discard:=false` (예전처럼 그 칸 건너뜀). 사진 대신 고정 자리 `-p discard_xy:="[x, y]" -p discard_z:=<Z>`
- 놓는 높이: 손끝이 판 위 4 mm (블록 밑면은 약 9 mm 위, 2026-12-24 jhk 수정). 판 위에서는 긴 변이 BASE X.
- 실기 확인할 것: 적재대 촬영 자세 (320, 15, 275) 사진에 보라 판이 들어오는지, HSV 범위 (`discard_plate.HSV_LO/HI`)
- 시험: `test_block_place.py` `test_defect_top_discarded_to_plate`, `test_defect_auto_discard_only_notifies`, `test_defect_without_plate_asks_to_remove_top_only`
