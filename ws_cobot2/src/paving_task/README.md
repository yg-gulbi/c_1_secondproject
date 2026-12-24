# paving_task

전체 실행 순서와 명령어: [run.md](../../doc/run.md)

## block_place_stock (1차 동작 + 카메라, 실제 로봇 미확인)

1차 `block_place_stock.py`를 복사해 고정 좌표를 카메라 값으로 바꾼 노드입니다. 아래 `paving_task` 노드와 **같이 켜지 마세요.** 둘 다 같은 HMI 명령을 받습니다.

```bash
ros2 launch paving_hmi paving.launch.py real_robot:=true   # HMI + block_place_stock + DB 기록을 한 번에. HMI 창을 닫으면 모두 꺼짐
ros2 run paving_task block_place_stock        # 작업 노드만: HMI [계획 적용] -> [시작] 또는 [③ 블록 설치]
```

| 파일 | 하는 일 |
| --- | --- |
| `block_place_stock.py` | 집기·놓기·밀기·누르기 (1차 동작) |
| `cells.py` | 카메라로 잰 벽·자갈 높이에서 놓을 자리 계산 |
| `eyes.py` | 카메라 측정(적재대·인도)과 그리퍼 |
| `hmi_link.py` | HMI 연결 (1차 + 인도별 패턴) |

실제 로봇은 이 노드로 움직입니다. 모의 모드가 없어서, launch를 `real_robot:=true` 없이 켜면 아래 `paving_task`의 모의 로봇이 대신 켜집니다.

놓는 순서: 앞 블록에서 3 mm 옆으로 내림 → 쥔 채 붙임 → 놓음 → 가운데를 누름. 닿는 동작은 모두 순응 제어입니다.

`old_way:=true`면 기울이기, +Y 밀기 등 1차 방식으로 움직입니다. 변경 이유는 [작업 일지](../../../docs/branches/jhk-log.md)에 있습니다.

## paving_task 노드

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

**불량:** 적재대를 찍을 때마다 맨 위 블록을 YOLO로 판정해, 불량인 칸은 집지 않습니다(`eyes.py`의 `add_defect`). YOLO가 답을 못 하면 빨간 비율(0.15 초과)로 판정합니다. 시작 로그에서 어느 방법을 쓰는지 확인하세요. 설치 방법은 [paving_stock.md](../../doc/paving_stock.md)에 있습니다.

**전제:** TCP 228 mm, 자갈 높이 약 24 mm, 카메라 보정값은 2026-12-23 기준입니다. 맵이나 카메라를 옮기면 `BEDS`를 다시 재야 합니다.

시험: `python3 -m pytest -q test`. 변경 이유와 실제 로봇 확인 범위는 [작업 일지](../../../docs/branches/jhk-log.md)에 있습니다.
