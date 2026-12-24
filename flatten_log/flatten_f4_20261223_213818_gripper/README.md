# 평탄화: 높이를 고정하지 않기, 그리퍼 기준, 쓸 때마다 다시 찍기 (2026-12-23 21:38~22:17)

로봇은 조회만 했고 움직이지 않았다. 나머지는 모두 시뮬레이션이다. 해석과 결론은 저장소 `docs/parts/flatten/sand-sim.md`.

| 파일 | 내용 |
|---|---|
| `read_tcp.log`, `live_pose.log`, `live_pose2.log` | 실제 로봇의 TCP 이름·길이, 노드가 읽은 그리퍼 자세와 비교 |
| `pytest_a.log`, `pytest_b.log`, `colcon.log`, `mutation.log` | 전체 시험 34개, 빌드, 일부러 넣은 오류 7가지 |
| `f4_2/`, `f3_5/`, `high_28.5/`, `high_30/` | 자갈 높이를 바꾼 시험. 순서와 요약은 `chain.log` |
| `f4_5/`, `f4_5_once/` | 자갈 성질을 모를 때 다시 찍는 방식과 한 번만 찍는 방식. 요약은 `chain2.log` |
| `real_gravel.log`, `real_rescan.log` | 오늘 찍은 실제 자갈 지형 |
| `try_rescan/`, `try_once/` | 연습 지형 14개 |
| `src_used/`, `src_used2/` | 시험에 쓴 코드 사본. `before_src/`와 `*.md`는 고치기 전 |

`real_rescan.py`는 실행을 시작한 뒤 한 번만 찍는 쪽의 중복 계산을 없애도록 고쳤다. 이번 결과는 고치기 전 코드로 나왔고 난수와 계획은 같다.
