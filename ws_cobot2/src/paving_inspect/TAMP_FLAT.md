# tamp_flat · 다짐판 평탄화 노드 (파트 3 신유찬, 12-15)

3D 출력한 **다짐판(70 × 76 × 8 mm, 약 101 g)** 을 RG2로 집어, 인도 홈 바닥(칼라스톤)을 X 방향으로 옮겨 가며 **힘 제어로 지그시 눌러 다지는** 노드입니다.
스크래퍼 노드(`paving_scraper`)와는 따로 실행되고, 스크래퍼 코드는 건드리지 않습니다. 모든 길이는 mm입니다.

> 다짐판은 원래 단차 보정(블럭 두드리기)용이었으나 실기에서 효과가 부족해 단차 보정에서는 뺐고, 평탄화에 재활용합니다.
> 검사 노드(`inspect_node`)의 단차 검사·보정 코드는 jhkzzinmak 브랜치 버전 그대로입니다.

## 다른 파트에 영향
| 항목 | 내용 |
| --- | --- |
| 토픽 | **없음.** 발행·구독하는 토픽이 없는 단독 실행 노드입니다 (HMI 연동 전) |
| 팀 공용 코드 `paving_common` | **바꾸지 않음** (jhkzzinmak과 같음). 누르기·두드리기는 `tamp_flat.py` 안에 따로 있음 |
| 검사 노드 | `once:=true` 단독 실행에서도 시작할 때 `ensure_tcp`로 TCP 확인 (한 줄 추가. 펜던트 TCP가 바뀌어 도로를 찍은 사고 방지) |
| 로봇 설정 | 시작할 때 Tool `Tool Weight`, TCP `GripperDA_v1`로 맞춤 (MANUAL→설정→AUTONOMOUS). TCP 길이가 228 mm가 아니면 움직이지 않음 |
| 작업 공간 | 다짐판 거치대 (289.0, −214.6, 41.3) 부근, 인도 홈 위쪽 Y 153.11 / 아래쪽 Y −120.15 |

## 공정 위치 (안)
```
스크래퍼 긁기 → [tamp_flat 다지기] → (필요하면 스크래퍼 한 번 더) → 블럭 설치 → 단차 검사
```
- 일정한 힘으로 누르므로 **다지기는 되지만 높이를 맞추지는 않습니다** (12-15 실기: 다진 뒤 자리 간 차이 0.8 → 1.15 mm).
  높이 맞추기는 스크래퍼 몫이라, 순서는 통합 시험에서 정합니다.

## 실행
```bash
source ~/c1second/ws_cobot2/install/setup.bash
ros2 run paving_inspect tamp_flat --ros-args -p area:=upper          # 위쪽 인도
ros2 run paving_inspect tamp_flat --ros-args -p area:=lower          # 아래쪽 인도 (실기 미시험)
ros2 run paving_inspect tamp_flat --ros-args -p area:=both
ros2 run paving_inspect tamp_flat --ros-args -p area:=upper -p dry_run:=true   # 판 들고 위치만 확인 (바닥에 안 닿음)
```
| 파라미터 | 기본 | 설명 |
| --- | --- | --- |
| `area` | `upper` | `upper` / `lower` / `both` |
| `dry_run` | `false` | `true`면 다짐판을 들고 자리 위(travel 높이)만 돌고 반납 |
| `config` | 패키지 `config/tamp_flat.yaml` | 설정 파일 경로 |

실행 전: 다짐판이 거치대에 있고, 로봇이 인도 홈 밖(위쪽)에 있어야 합니다.

## 동작 순서
1. home → 거치대에서 다짐판 집기 (열기 → 내려가기 → 닫기 → 올라가기)
2. 인도마다, 벽 안쪽을 고르게 나눈 **6자리** (X 392.6, 438.4, 484.1, 529.9, 575.6, 621.4)를 차례로:
   1. 판 바닥 Z 60 높이로 자리 위 이동
   2. **접촉 측정**: 천천히 내려가 판이 바닥에 닿는 높이를 잼 (순응제어 + 힘 변화 3 N)
      - 안 닿으면 그 자리 건너뜀(`no_contact`), 예상보다 20 mm 넘게 높으면 벽·물체에 걸린 것으로 보고 전체 중단
   3. **두드리기**(`method: tap`, 12-16부터): 순응제어(Z 10000 N/m) 상태로 닿은 높이 − 3 mm를 목표로 **5번** 오르내림. 45 N을 넘으면 기록만, 80 N을 넘으면 전체 중단. (전에는 30~40 N으로 2초씩 누르기)
   4. 다시 재서 얼마나 내려갔는지 기록 → 위로
3. 다짐판 반납 → 그리퍼 닫기 → home → CSV 기록 (`~/c1_logs/tamp_flat/tamp_flat_YYYYMMDD_HHMMSS.csv`)

## 멈추는 조건과 복구
| 상황 | 동작 |
| --- | --- |
| 두드리는 힘 변화 > 80 N (`tap.abort_force_n`) | 정지 → Z로 올림 → 판 반납, 전체 중단 |
| 닿은 높이보다 6 mm 더 내려감 | 그 자리 누르기만 끝 (`max_push`) |
| 5초 안에 힘이 안 섬 | 그 자리 누르기만 끝 (`no_force`) |
| 관제 [정지], HMI 안전 감시 정지, 측정 오류 | 그 자리에서 **Z로 먼저 올린 뒤** 판 반납. 다 못 올라가면 거치대로 가지 않고 멈춤 (12-16 추가) |
| 이동 명령 실패 (로봇 정지, `move_fail`) | 더 움직이지 않음. **펜던트 알람 확인 → 복구 → 다짐판을 Z로만 먼저 올린 뒤 손으로 거치대에 반납** |

Ctrl+C로 끊으면 CSV가 저장되지 않을 수 있습니다.

## 설정 (`config/tamp_flat.yaml` 주요 값)
| 키 | 값 | 설명 |
| --- | --- | --- |
| `tamper.rack_pose` | [289.03, −214.61, 41.26, 6.92, −179.05, 8.25] | 다짐판 손잡이 집는 자세 (12-15 교시값을 TCP 228 mm로 계산, 실기 미확인) |
| `tamper.plate_offset_mm` | 83.2 | 다짐판 쥔 TCP Z − 판 바닥 Z (실측 31.2 + 52) |
| `areas.upper.y` / `lower.y` | 153.11 / −120.15 | 인도 홈 가운데 Y (스크래퍼 `flat_precise` 실측값) |
| `wall_x`, `wall_margin_mm`, `step_mm` | [354.6, 659.4], 3, 57 | 벽 위치, 판 끝 여유, 자리 간격 상한 → 6자리 |
| `bed_z` | −25.5 | 다 고른 바닥 예상 높이 (판 바닥 기준이라 TCP 길이와 무관) |
| `method` | `tap` | 두드리기 (12-16, ycs `tamp_tap` 방식). `press`(누르기)는 안 씀 |
| `tap.count`, `depth_mm`, `max_force_n`, `abort_force_n` | 5, 3, 45, 80 | 두드리는 횟수, 깊이, 기록 상한, 전체 중단 힘 |
| `press.force_n`, `hold_s`, `count` | 30, 2.0, 2 | 누르는 힘(12-16에 40 → 30), 유지 시간, 자리마다 횟수 |

## 실기 결과 (12-15, 위쪽 인도)
| 방식 | 결과 |
| --- | --- |
| press 40 N | **6자리 모두 완료**, 평균 0.8 mm 다져짐 (0.34~1.55), 최대 힘 42~46 N |
| press 55 N | 2자리 완료 후 3번 자리에서 로봇 정지 (누르기 하나가 14 s 걸린 뒤 이동 실패). 다져진 양은 40 N과 비슷 → 40 N 유지 |
| press 40 N (12-16, HMI 안전 감시 켬) | 3번 자리에서 관절2 외력 20.9 Nm > 20 Nm로 정지, 판을 안 올리고 반납하러 가다 −Y 벽에 부딪힘 → 30 N + Z 먼저 올리기로 변경 (실기 전) |
| press 30 N (12-16, 단독 실행) | **6자리 모두 완료**, 평균 0.42 mm 다져짐 (0.26~0.88), 최대 힘 33~35 N |
| tap 새 방식 (12-15, ycs `tamp_tap` 노드) | **6자리 모두 완료**, 평균 1.01 mm 다져짐, 첫 타격 40~51 N, 이후 21~34 N. 이 코드(`tamp_flat`)로는 실기 전 |
| tap 예전 (깊이 4 mm, 상한 넘으면 정지 명령) | 네 번 모두 도중에 정지. 펜던트 알람 `1.3014 heartbeat packet was not received for 5 seconds` |

### ⚠️ 알려진 문제: heartbeat 끊김 (브링업 담당 확인 요청)
- 12-28 2차 실물: 두드리기에서 amovel 직후 check_motion 이 멈춤(0)을 주어, 판이 내려가는 중에 올리기를 보내 거부(ret=-1)되고 로봇이 멈춤. 계획한 내리기 시간이 지나기 전의 멈춤은 믿지 않게 고침.
- 힘·순응 제어 중에 브링업 ↔ 컨트롤러 통신이 끊겨 로봇이 멈추는 일이 있었습니다 (알람 1.3014).
- 측정·이동·집기 중에는 한 번도 없었고, 두드리기(빠른 왕복 + 정지 명령)에서 가장 잦았습니다.
  힘 읽기 간격을 5 ms → 20 ms로 줄여도 같았고, press 40 N에서는 없었습니다.
- 다른 파트도 순응제어 중 같은 알람이 나면 알려 주세요. 브링업 터미널 로그(정지 시각 전후)가 원인 확인에 필요합니다.

## 파일
| 파일 | 역할 |
| --- | --- |
| `paving_inspect/tamp_flat.py` | 노드 본체: 자리 계산 `spot_xs`, 판 집기·반납, `press_plate`(힘 제어 누르기), `tap_plate`(두드리기), CSV |
| `config/tamp_flat.yaml` | 위 설정 |
| `test/test_tamp_flat.py` | 로봇 없이 도는 시험 (가짜 로봇·가짜 DSR) |
| `setup.py` | 실행 파일 `tamp_flat` 등록 |

시험: `cd ~/c1second/ws_cobot2/src && PYTHONPATH=$PWD/paving_common:$PWD/paving_inspect python3 -m pytest -q paving_common/test paving_inspect/test`
