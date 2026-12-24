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
