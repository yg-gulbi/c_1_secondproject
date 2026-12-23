# paving_task

HMI(`paving_hmi`)의 **[③ 블록 설치]**를 받아, 카메라로 블록을 찾아 집고 인도에 놓는 작업 노드입니다. HMI 코드는 고치지 않고 `/paving/cmd`와 `/paving/status`로만 연결합니다.

> **`real_robot:=true`로 켜면 HMI 버튼에 실제 로봇이 움직입니다.** 주변을 비우고 비상정지 버튼 옆에서 실행하세요. 작업 노드는 한 대에서만 켭니다.

```bash
cd ws_cobot2 && colcon build --packages-select paving_stock paving_vision paving_hmi paving_task && source install/setup.bash
ros2 run paving_task paving_task                                  # 모의: 로봇에 명령을 보내지 않음
ros2 run paving_task paving_task --ros-args -p real_robot:=true   # 실제 로봇
ros2 run paving_hmi paving_hmi                                    # 1차 paving_scraper 도 빌드되어 있어야 함
```

1. HMI에 관리자로 로그인하고 [시공 계획 짜기 · 적용]에서 구역과 패턴을 적용합니다.
2. [③ 블록 설치]를 누릅니다. [시작]은 계획에서 평탄화와 단차 검사를 껐을 때만 동작합니다.
3. 정지 후 다시 누르면 남은 블록부터 이어서 놓습니다.

| 되는 것 | 안 되는 것 |
| --- | --- |
| 재고 측정, 블록 설치(위쪽·아래쪽·양쪽), 일시정지·재개·정지·비상정지, 홈, 그리퍼 | 평탄화, 단차 검사, 관절 이동, 옆으로 밀어 붙이기 |

| 파일 | 내용 |
| --- | --- |
| `plan.py` | 계획을 블록 자리로 계산. 인도 위치 `BEDS`, 벽 측정 |
| `sequence.py` | 집기·놓기·누르기 순서, 속도, 불량 칸 제외 |
| `robots.py` | 실제 로봇과 모의 로봇 |
| `node.py` | HMI와 통신, 상태와 알람 |

**불량:** 적재대 개수·위치는 순수 깊이로 잽니다(`paving_stock`, 색 안 씀). 불량 판정은 따로 짜는 검사 알고리즘(YOLO 등)이 `sequence.judge(slots, inspect=...)`의 `inspect`로 주거나 칸에 `defect`를 넣습니다. 불량으로 확정된 칸만 집지 않고, 검사가 아직 없으면 개수로만 고릅니다. 집을 때마다 다시 촬영합니다. (2026-12-23 적재대 수량 담당 결정)

**전제:** TCP 228 mm, 자갈 높이 약 24 mm, 카메라 보정값은 2026-12-23 기준입니다. 맵이나 카메라를 옮기면 `BEDS`를 다시 재야 합니다.

시험: `python3 -m pytest -q test`. 변경 이유와 실제 로봇 확인 범위는 [작업 일지](../../../docs/branches/jhk-log.md)에 있습니다.
