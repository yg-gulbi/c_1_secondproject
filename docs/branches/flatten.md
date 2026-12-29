# flatten · 포인트클라우드 평탄화

### 2026-12-28 · 브랜치 이름을 `flatten-v1`로 바꿈

사용자 결정: v2와 구분하려고 원격 브랜치 `flatten`을 `flatten-v1`로 바꿨다. 코드는 `b6c1f50`과 같다. 이 날짜 전의 기록에 나오는 브랜치 `flatten`은 지금의 `flatten-v1`이다. 실행 이름 `flatten`, 패키지 `paving_flatten`, 문서 경로 `docs/parts/flatten/`과 이 파일 이름은 그대로다.

| 위치 | 이전 | 변경 |
| --- | --- | --- |
| 원격 브랜치 | `flatten` | `flatten-v1` |
| `docs/parts/flatten/lower-test.md`의 받기 명령 | `git pull --ff-only origin flatten` | `git pull --ff-only origin flatten-v1` |

### 2026-12-28 · `codex/flatten-tolerance`를 `flatten`에 합침

사용자 결정: v1 평탄화는 `flatten` 하나로 이어 간다. `flatten`의 `93d9fc8` 뒤 커밋을 순서대로 이어 붙였고(fast-forward) 코드는 `922e528`과 같다. 따로 고친 충돌은 없다.

| 항목 | 이전 `flatten` | 합친 뒤 | 근거 |
| --- | --- | --- | --- |
| 쓸기 전 벽 간격·날 측정과 재정렬 | 있음 | 없음. BASE 절대좌표로 바로 쓸기 | 아래 "쓸기 전 벽 간격·날 측정 제거" |
| 쓸기 속도 | 10 mm/s | 기본 30 mm/s. `sweep_speed` 10.0~30.0 | 아래 "쓸기 기본 속도 30 mm/s" |
| `pipeline:=true` | 없음 | 쓸면서 다음 후보를 미리 고름. 기본 꺼짐 | 아래 2026-12-27 절 |
| `mode:=robust` | 없음 | 한 지도로 여러 쓸기를 계획. 기본은 `adaptive` | 아래 F22, F23 |

함께 옮길 항목은 아래 각 절의 표와 같다. 합친 코드의 실기는 아직 하지 않았다. `flatten-v2`는 이전 `flatten`을 바탕으로 하므로 이 변경을 따로 옮겨야 한다. 영역 쓸기는 `flatten-repair`를 넓힌 `flatten-v2`에서 이어 간다.

### 2026-12-28 · F23 XY 쓸기와 12조건 경로 담금질

`codex/flatten-tolerance` 기준 `8b3c707b6511`. 사용자가 기존 `mode:=robust`의 경로 탐색을 1차 담금질로 교체하고 2차 물성과 XY 행동을 유지하기로 했다. [현재 알고리즘과 시험](../parts/flatten/robust.md)에서 F22 이력과 구분한다.

| 함께 옮길 위치 (코드는 `ws_cobot2/src/paving_flatten/` 기준) | 이전 | 변경과 근거 |
| --- | --- | --- |
| `paving_flatten/robust.py`의 `CASES`, `_options`, `_start`, `_advance`, `plan` | 파임과 안식각 3조합, 너비 2 빔 탐색, 3단계 정체 시 중단 | XY 일반 168개와 저점 48개에서 공칭 기준으로 초기 경로 구성. 파임 2.6·2.9·3.2 mm × 이동 비탈 12·16° × 접촉면 이동 2·3 mm, 정지 안식각 32°. 최대 6개 프로세스로 같은 경로를 12조건 평가. 단일 조건 위반과 묶음 외부 유실 0.1 mL 초과 계속 거부 |
| 같은 파일의 `Path.metrics`, `cost`, `travel`, `distance` | 1.45 mm 우선, 최악 편차, 거칠기, 횟수, 공중 이동 포함 거리, 벽 잔량과 유실의 가중합 | 최종 내부 칸 높이 표준편차 + 0.02 × (벽 위·외부 mL × 1000 / 80) + 0.0005 × (쓸기 mm / 10 + 횟수 × 20)의 12조건 평균. 무동작보다 낮을 때만 반환. 공중 이동과 최악 편차는 기록용 |
| 신규 `paving_flatten/anneal.py` | 전체 경로 수정 없음 | 위치·날 회전 50%, 높이·기울기 15%, 삭제 15%, 삽입 20%. 변경 전 상태 재사용, 확률 채택, 최저 J 보관. 파일럿에서 60초에 8회만 시도되어 사용자 결정으로 256회 단위 냉각을 60초 경과율 기반 0.1→0.002로 변경. 120만 회 상한 |
| `paving_flatten/flatten_node.py`의 `robust_loop` | 쓸기 완료 수를 시드로 사용. JSON에 빔 후보 목록 저장 | 시드 0. `score`는 평균 J, `cases`와 NPZ 예측은 3→12개. `sweep_mm` 추가, `candidates`를 `search` 통계로 교체. `travel_mm` 유지 |
| `test/test_robust.py`, 신규 `test/test_anneal.py`, `test/test_robust_node.py` | F22 순위, 제한, 실행 시험 | 12조건 손계산, 제안 분기·복구·냉각·시간 초과, 누적 제한, JSON과 12개 예측 지도, 승인·힘 정지 회귀 확인 |
| `docs/parts/flatten/robust.md`와 이 문서 | F22 현행 | F23 근거와 실기 미검증 범위 추가. 이전 수치는 이력으로 분리 |

위 8개 파일을 함께 옮긴다. 기본 `adaptive`, 30 mm/s, 실측 1.50 mm, 승인·파지·정지, 한도 15회, 공용 인터페이스 및 장비 보정값은 유지했다. 로컬 시험 원본은 `log/f23_20261228/`에 보관한다. 실제 동작과 작업 시간은 실기로 확인해야 한다.

### 2026-12-28 · F22 초기 지도 기반 강건 일괄 계획

`codex/flatten-tolerance` 기준 `d3fed8d8095e`와 기존 미커밋 쓸기 속도 변경 위에 추가했다. 매 쓸기 뒤 VIEW로 복귀하는 시간을 줄이는 것이 목적이다. [설계와 검증](../parts/flatten/robust.md)

| 위치 (`ws_cobot2/src/paving_flatten/` 기준) | 이전 | 이번 변경과 이유 |
| --- | --- | --- |
| `paving_flatten/flatten_node.py`의 `Flatten.run` | PPO 및 매회 실측 | `mode:=adaptive` 기본값으로 보존. `mode:=robust` 선택 시 정책 파일 없이 묶음 계획. 알 수 없는 모드, robust와 pipeline 동시 지정, 잘못된 날 보정·간격을 첫 이동 전에 거절 |
| 같은 파일의 `robust_loop`, `grasp_ready` | 매회 1개 계획, 실행, 재촬영과 파임 추정 | 한 지도에서 BASE 자세 전체 저장 후 순서대로 실행. 묶음 사이만 실측. 마지막 실측 미달 시 전체 1~15회 한도에서 남은 만큼만 재계획. 중간 실측과 파임 갱신 없음. 승인·파지 폭 확인·힘 정지·반납을 기존 실행과 공유 |
| 같은 파일의 `sweep_speed` | 기존 작업의 기본값 30.0, 허용 10.0~30.0 mm/s | 수치와 사용 구간 유지. `run`이 기본값을 클래스에서 읽도록 해 인스턴스 속성이 없는 F16 모의 시험에서도 같은 기본값 사용 |
| 신규 `paving_flatten/robust.py` | 경로 묶음끼리 비교하는 실기 모드 없음 | 기준 2.9 mm·32°, 얕은 2.5 mm·26°, 깊은 3.3 mm·38°로 같은 동작열을 누적 계산. 묶음당 외부 유실 예측 상한 0.1 mL. 최악 편차·거칠기·벽 위 잔량·유실·횟수·이동 거리 반영 |
| 실행 폴더 | adaptive의 `plan_N`, `result_N` | adaptive 그대로. robust는 묶음 시작까지 완료한 횟수를 N으로 `robust_N.json`과 `robust_N.npz` 저장. `map_N`은 실제 촬영한 때만 생성 |
| 신규 `test/test_robust.py`, `test/test_robust_node.py` | 관련 시험 없음 | F22 단위·모의 ROS 시험. 최악 조건 선택과 누적 유실, 촬영 생략, 순서, 재계획 상한, 승인과 정지를 검증 |

두 구현 파일과 두 시험, `docs/parts/flatten/robust.md`, 이 문서를 함께 옮긴다. 기존 30 mm/s 변경과 F21 시험은 보존한다. ROS 공용 인터페이스와 HMI는 그대로다. 실제 간섭, 중간 가림, 시간과 합격률은 실기로 검증해야 한다.

### 쓸기 전 벽 간격·날 측정 제거

2026-12-28 · `codex/flatten-tolerance` · 기준 `027e7f2` · [설계](../parts/flatten/design.md#2026-12-28-정책이-고른-쓸기를-바로-실행) · [F20 시험](../parts/flatten/verification.md#2026-12-28-쓸기-전-측정-제거)

사용자 결정: 날과 벽을 재서 막거나 옮기는 단계를 없애고, 강화학습 정책이 고른 쓸기를 BASE 절대좌표로 바로 실행한다. 아래 2026-12-27 절의 `wall_edges`, `absolute`, 근접 촬영, 간격 1 mm 기준은 더 이상 `flatten`에 적용되지 않는다.

| 함께 옮길 파일 (`ws_cobot2/src/paving_flatten/` 아래) | 이전 | 변경 |
| --- | --- | --- |
| `paving_flatten/flatten_node.py`의 `measure`, `grasp`, `sweep_base`, `minimum_gaps`, `overview_walls`, `base_views`, `inward`, `back` | 내리기 전 5장을 찍어 날끝·벽 간격을 재고, 1 mm 미만이거나 못 재면 거절 또는 종료 | 삭제. 상수 `NEAR`, `ROOM`, `FAR`, `SAME`, `ALIGN`, `FRAMES`, `LOOSE`, `DRIFT`, `LOOK`도 삭제 |
| 같은 파일의 `sweep` | 재면서 최대 5번 옮겨 맞춤 | 시작 자리 위로 가서 곧게 내리고, 계획한 두 자세를 그대로 보냄 |
| 같은 파일의 파라미터 `absolute`, `wall_edges` | 기본 false인 선택 모드 | 삭제. 절대좌표가 유일한 방식. 예전 명령에 남아 있어도 무시됨 |
| 같은 파일의 `follow`, `stroke_node.py`의 `see` | 색 영상으로 인도 중심을 못 구하면 종료 | 기록만 하고 깊이 지도의 벽 자리로 계속함 |
| 같은 파일의 `after_sweep`, `shoot`의 `at_end` | `pipeline`에서 전 구역이 보이면 VIEW 복귀 생략 | 삭제. 늘 VIEW로 돌아와 찍음 (기존 `absolute`와 같음) |
| 같은 파일의 `checked` | 날 반두께 3.4 mm 제한은 `absolute`에서만 | 늘 적용 |
| `paving_flatten/lower_node.py`의 `back`, `LOOK` | `flatten_node.py`에서 가져다 씀 | 같은 함수와 값을 이 파일로 옮김. 동작 같음 |
| 계획 파일 `plan_N.json` | `absolute`, `check_poses`, `view_gaps_mm` | 세 항목 삭제. `plan_area`는 늘 기록 |
| `test/test_flatten_node.py`, `test/test_pipeline.py`, `test/test_camera_pick.py` | 간격 측정과 재정렬 시험 | 해당 시험 삭제, F20-1·F20-2 추가 |

그대로 둔 것: 정책과 `gentle`, 밀림 15 mL·날끝 17 mm·넘침 계산, 힘 20 N 정지, 그리퍼 폭 확인, 쓸기 뒤 재촬영. `measure_gap`과 `lower_test`는 따로 쓰는 도구라 남겼다. `lookahead.covers`와 `full_measurement`는 이제 `flatten`에서 부르지 않는다.

**실행할 때:** 카메라로 날끝을 맞추지 않으므로 `blade_side`를 꼭 준다. 기본값은 [0, 0]이고 2026-12-26 실기 값은 [-0.3, -2.5] mm다. 실기 PC의 로컬 실행 도구는 저장소에 없어 이 값이 들어 있는지 확인하지 못했다.

### BASE 계획 기준 통일과 촬영 한 번

2026-12-27 · `codex/flatten-tolerance` · 기준 `ce4d4d7` · [설계](../parts/flatten/design.md#2026-12-27-base-계획용-중심선과-시작-쪽-촬영) · [F19 시험](../parts/flatten/verification.md#2026-12-27-base-한-곳에서-확인)

| 함께 옮길 파일 (`ws_cobot2/src/paving_flatten/` 아래) | 이전 | 변경 |
| --- | --- | --- |
| `paving_flatten/rim.py` | 긴 벽의 방향만 사용 | BASE에서 양옆 중심선과 관측한 폭도 사용 |
| `paving_flatten/flatten_node.py` | 계획 구역과 검사 구역이 달랐음. 계획 반두께 2.5 mm, 끝과 시작 두 번 확인, 근접 기준 1.125 mm | 원본 점군으로 정책 격자 중심을 도면 중심에 맞춤. `plan_area`에 304 × 80 mm 구역 기록. 계획 범위 반두께 3.4 mm. 시작 쪽 한 번으로 두 자세 검사, 간격 1 mm |
| `test/test_flatten_node.py`, `test/test_rim.py` | 끝점 선방문과 두 묶음 검사 | 중심선 이동 양방향, 촬영 한 묶음, 끝 간격 미달 시 하강 0회, 고정 좌표와 명령 일치 |

17시 15분 실기에서 끝 간격이 0.418 mm로 계산돼 반납했다. `absolute:=true`에만 적용한다. 이 PC의 `--absolute-check`, `--run-15 --absolute`, 최대 15회와 중간 승인 생략은 동일하다. 새 방식의 실물 간격과 작업 시간은 미확인이다.

### 확정한 BASE 시작과 끝을 그대로 쓰는 시험

2026-12-27 · `codex/flatten-tolerance` · 기준 `4a2d2c2` · [설계](../parts/flatten/design.md#2026-12-27-base-절대좌표로-쓸기) · [F18 검증](../parts/flatten/verification.md#2026-12-27-base-절대좌표-검증)

| 함께 옮길 파일 (`ws_cobot2/src/paving_flatten/` 아래) | 이전 | 변경 |
| --- | --- | --- |
| `paving_flatten/flatten_node.py` | 한쪽 사진으로 양 끝 추정, 위치 재정렬 최대 5번, 방향 후보 최대 4개 | `absolute:=true`는 양옆 경계 측정을 켠다. 첫 통과 경로 확정 후 재정렬·후보 교체 0회. 두 위치에서 각 5장 이상 확인 후 원래 좌표로 쓸고 VIEW 복귀 |
| `paving_flatten/rim.py` | 경계 탐색 간격 0.125 mm, 거리별 0.3° 여유 | 같은 탐색 간격을 `STEP`으로 공유. BASE에서 VIEW 예상 1 mm, 근접 측정은 거리와 무관하게 1.125 mm 기준 |
| `paving_flatten/stroke_node.py` | MoveLine 서비스 기본값 사용 | 기존 BASE와 절대 이동 값 `ref=0, mode=0`을 명시 |
| `test/test_flatten_node.py`, `test/test_pipeline.py` | 보정 후 실행과 복귀 생략 검증 | 계획 파일과 서비스 명령 대조, 간격 부족과 힘 정지, VIEW 재측정, 계획 전용 무동작 추가 |

16시 30분 실기에서 가까운 네 후보를 연속으로 검사한 뒤 종료했다. 확정한 경로를 바꾸지 않도록 이 PC에서 `--absolute-check`는 계획 확인, `--run-15 --absolute`는 새 계획을 사용한 실기 선택으로 분리했다. 기존 기본값과 `each:=false`, 최대 15회, 목표 도달·이상 감지 시 종료를 유지한다. 로컬 도구와 실험 자료는 커밋에 넣지 않는다. 실물 간격과 추가 이동 시간은 미검증이다.

### 돌기 없이 양옆 경계를 재는 시험

2026-12-27 · `codex/flatten-tolerance` · 기준 `016fbbf` · [설계](../parts/flatten/design.md#2026-12-27-양옆-경계와-날의-간격) · [F17 시험](../parts/flatten/verification.md#2026-12-27-돌기-없이-경계-측정)

| 함께 옮길 파일 | 이전 | 변경 |
| --- | --- | --- |
| `bed_reference.py`, `wall_view.py`, `stroke_node.py` | 깊이 촬영 때 색영상 미사용 | 정지 지도의 실측 위치와 같은 촬영 구간의 색영상 결합 |
| `rim.py`, `blade.py` | 돌기 간격 16 mm에서 벽 위치 환산 | 전체 사진의 양옆 선으로 방향 고정, 사진별 안쪽 폭과 날끝 측정, 먼 구간의 장착 오차 여유 차감 |
| `gap_node.py`, `flatten_node.py` | 벽 인식 실패 시 최대 네 방향 재시도, 검사 시간 누적 | `wall_edges:=true`에서 가려질 후보를 이동 전 제외하고 측정 실패 시 방향 재시도 중단. 모든 모드에서 원본과 촬영 조건 저장, 후보별 시간 분리 |
| `test_rim.py`, `test_bed_reference.py`, `test_wall_view.py`, `test_flatten_node.py` | 돌기가 있는 모형 중심 | 돌기 없는 영상, 시각·보정 불일치, 전체 사진과 근접 사진, 가상 로봇의 보정·중단 검증 |

위 파일은 `ws_cobot2/src/paving_flatten/` 아래에 있다. 실측 간격과의 오차가 아직 확인되지 않아 `wall_edges` 기본값은 false다. 이 PC에서 `--wall-check`는 `go:=false`와 새 측정 방식을 함께 사용한다. 실기 `--run-15`는 기존 방식과 최대 15회, `each:=false`를 유지한다. 로컬 실행 도구와 기록은 커밋하지 않는다.

### 쓸기 중 선계획

2026-12-27 · `codex/flatten-tolerance` · 기준 `652b3ba` · [설계](../parts/flatten/design.md#2026-12-27-쓸면서-다음-경로-계산) · [시험 F16](../parts/flatten/verification.md#2026-12-27-선계획과-재측정)

| 대상 | 변경 전 | 변경 후 |
| --- | --- | --- |
| `flatten_node.py` | 매 후보마다 새 Python을 실행하고 매번 중앙에서 촬영 | `pipeline` 기본값은 false. true이면 시작 전에 예열하고 실측으로 선계획을 검증한다. 끝 위치의 정지 촬영이 조건을 통과해야 중앙 복귀를 생략한다. |
| `accelerator.py`, `preview_policy.py` | 매번 CPU 모델 적재 | 모델 1개 상주. CPU에서 단건 추론과 최종 검증, CUDA에서 4개 후보와 깊이 13+9개 계산. 통신 기한이 지나면 해당 작업자를 종료하고 기존 CPU 경로를 사용한다. |
| `moving_map.py`, `lookahead.py` | 실측을 기다린 뒤 계산 시작 | TCP 자세와 점군 시각을 맞춰 2 mm 칸을 갱신한다. 이동 관측이 없으면 명령 경로 시뮬레이션만으로 후보를 준비한다. |
| `records.py`, `stroke_node.py` | 이전 결과 분석과 그림 저장을 기다림 | 기존 결과 형식을 유지하고 연속 모드에서 기록을 뒤로 보낸다. 부분 결측과 가림 오류를 구별한다. |

위 파일과 F16 시험을 함께 옮긴다. `ws_cobot2/src/paving_flatten/` 외의 로봇 패키지와 공용 ROS 인터페이스는 변경하지 않았다. 이 PC의 로컬 실행 도구는 `pipeline:=true`, `max_strokes:=15`, `each:=false`를 쓴다. 목표 도달과 이상 정지를 유지한다. 로컬 실행 도구, 모델, 설치본과 실기 기록은 Git에 포함하지 않는다.

**2026-12-27 현재** · [사진별 벽 간격 검증](#사진별-벽-간격-검증) · [12월 26일 실기](#2026-12-26-실기와-변경-기록) · F7-1 합격, F7-3 미완료, F11-2 확정 시험 안 함. 이전 날짜의 수치와 실행 예는 그때의 코드 기준입니다.

2026-12-23 · 기준 커밋 `7c46563` (main)

| 파일 | 이전 | 현재 | 이유 |
| --- | --- | --- | --- |
| `ws_cobot2/src/paving_flatten/` | 없음 | 높이 지도 계산 `height_map.py`, 한 번 저장하는 노드 `height_map`, 높이 지도 시험 16개. `bed`가 없으면 계획에 넘기지 않음. 도면 크기와 위치 맞춤 `site.py`, `config/site.json` | 03-1 바닥 높이 지도 생성 |
| `paving_flatten/sand_sim.py`, `planner.py`, `evaluate.py`, [sand-sim.md](../parts/flatten/sand-sim.md) | 없음 | 3D 모래 쓸기 시뮬레이션과 규칙 방식 계획. 쓸기 행동 8개 값, 모든 방향 이동. 시험 F2~F4 | 강화학습 준비 |
| `sand_sim.py`의 `Bed`, `relax` | 벽 없음. 이후 확인용 계산에서는 벽보다 높은 자갈을 모두 넘친 것으로 셈 | 벽까지 넣어 비탈이 버티는 자갈은 그대로 두고, 무너진 것만 벽 윗면과 밖으로 보냄 | 가운데 높은 자갈은 밖으로 나가지 않는다는 사용자 지적 |
| `planner.py`의 `plan`, `flat` | 지형 `z`를 받아 칸 95% ±1.5 mm에서 멈춤 | `Bed`를 받음. 블록 폭 24 mm 평균 오차도 ±1.5 mm 안이어야 멈춤 | 95% 합격인데 깊이 6 mm가 넘는 구멍이 남음 |
| `planner.py`의 `plan`, `score`, `flat`, `cost` | 목표 높이 `target`을 받음 | 받지 않음. 지금 자갈의 평균 높이로 펴고 평평한지만 판정 | 자갈 높이를 고정하지 않는다는 사용자 결정 |
| `planner.py`의 `run`, `dig_error` | 없음. 처음 세운 계획을 끝까지 실행 | 한 번 쓸 때마다 다시 찍어 계획하고, 날이 파고든 깊이를 전후 지도로 맞춤 | 파고드는 깊이가 1 mm만 달라도 불합격이던 문제 |
| `planner.py`의 `score`, `flat`, `LIMIT`, `STOP` | 칸 95%가 ±1.5 mm이고 블록 폭 평균 오차 1.5 mm 이하. `score`는 (칸 비율, 제곱평균 오차, 최대) | 블록 폭 24 mm로 평균 낸 높이의 최대 차이 1.0 mm 이하(`LIMIT`). 쓸기는 0.95 mm에서 멈춤(`STOP`). `score`는 (평균, 최대, 제곱평균 오차) | 평균 1 mm, 최대 1 mm로 한다는 2026-12-24 사용자 결정. 0.95는 지도 잡음 때문에 일찍 멈추는 것을 막음 |
| `planner.py`의 `plan`, `run`의 `max_strokes` | 12 | 15 | 기준이 엄격해져 쓸기가 늘어남 |
| `evaluate.py`의 결과 열과 그림 제목 | `ok_before`, `ok_after`, `ok_worst` | `mean_before`, `mean_after`, `mean_max`, `strokes_max`. 제목은 가장 튀는 곳(mm) | 위와 같음 |
| `stroke_node.py`의 `result.json` | `inside_before`, `inside_after` (±1.5 mm 안 비율) | `flat_before`, `flat_after` ([평균, 최대] mm) | 위와 같음. 이전 기록을 읽을 때 이름이 다름 |
| `test_sand_sim.py`의 F3-6, F6-1 | 칸 비율을 `score`에서 읽음. F6-1 없음 | 비율을 시험에서 직접 계산. F6-1 추가 | `score`의 반환값이 바뀜 |
| `height_map_node.py`의 `extrinsics`, `extrinsics_to_matrix`, `package.xml` | 깊이 → 색 카메라 변환을 TF에서 읽음 | 카메라 드라이버의 공장 보정값(`/camera/extrinsics/depth_to_color`)을 씀. 드라이버 토픽이 없을 때만 TF. `realsense2_camera_msgs` 필요 | 로봇 모형과 카메라가 같은 이름의 TF를 1.66° 다르게 내보내 벽이 약 2 mm 옮겨져 보임 (`flatten-log` `9aae6a0`에서 가져옴) |
| `stroke_node.py`의 `pick`, `blade_side`, `gripper.from_stroke`의 `side` | 없음 | 옮겨진 받침의 집는 자세, 쥔 날끝의 어긋남 보정(10 mm 초과면 중단). 기본값은 이전과 같음 | 받침이 옮겨졌고 스크래퍼가 기울어 잡힘 (같은 커밋) |
| `sand_sim.py`의 `Params`, `relax`, `sweep`, `_push`, `step`, `Bed.push`, 새 함수 `ahead` | 옮겨진 자갈도 멈춘 자갈처럼 32°까지 버팀. 자갈이 닿는 면은 날 중심 | 옮겨진 자갈은 `moving` 14°, 멈춘 자갈은 `repose` 32°. 닿는 면은 날 중심보다 `shift` 2.5 mm 앞. `relax`는 쓸기 전 지형 `old`를 주지 않으면 전과 같음. `moving` 90, `shift` 0, `dig` 1.5면 이전 모델과 똑같음 | 실제 쓸기 4번에 맞춘 값(F12-1). 이전 값으로 시작하면 실제 같은 자갈에서 140번 중 56번 밖으로 흘림 |
| `sand_torch.py`, `test/test_sand_torch.py` | 없음 | `sand_sim.py`의 쓸기를 여러 지형에 한꺼번에 계산(PyTorch). `Beds.push`, `sweep`, `limit`, `fits`, `score`. 시험 F12-2 | 강화학습을 GPU 서버에서 돌리기 위함. 로봇 코드는 쓰지 않음 |
| `sand_torch.py`의 `relax`, 새 함수 `_settle`, `_fused` | 가장 늦게 멈추는 지형이 끝날 때까지 모든 지형을 계산. 작은 GPU 명령을 하나씩 보냄 | 다 무너진 지형은 계산에서 뺌. 되풀이 네 번을 `torch.compile`로 묶음(GPU에서만). 계산식은 같음 | RTX 4060에서 PPO 한 걸음(지형 1024개)이 약 45초라 200만 번에 하루가 넘음. 바꾼 뒤 약 12초. 결과는 CPU에서 비트까지 같고 GPU에서는 차이 1e-5 mm(전에도 두 번 돌리면 이만큼 다름). `safe`가 고친 쓸기 256개도 같음. F12-2, F14 다시 합격 |
| `blade.py`의 `edges`, `find` | 날 양옆도 가장 뚜렷한 경계의 1/2이 넘는 것만 봄. 날이 있는지는 확인하지 않음 | 양옆은 1/6까지 봄. 윤곽 안쪽이 밝으면(110 초과) 날이 아니라고 봄 | 2026-12-24 실기에서 날과 파란 벽 사이가 어두워 벽 경계를 날 끝으로 잡음(날끝 거리 35.5 mm, 앞뒤 측정은 39.3과 39.9). 고친 뒤 같은 사진에서 40.2 mm. 스크래퍼가 없는 가상 화면 18장 중 날로 착각한 것이 4장에서 0장. F8-4 시험에 추가 |
| `walkway.py`의 `above`, `find`에 `hide`, `blade.py`의 새 함수 `cover`, `gap_node.py` | 화면 안에 있어야 할 돌기를 모두 셈 | 쥔 스크래퍼가 가리는 곳의 돌기는 세지 않음 | 끝 벽 옆에서 시작하면 끝 벽의 돌기가 스크래퍼에 가려 간격을 재지 못함. 정책이 고른 쓸기 200개의 가상 영상에서 실패 34개 → 5개. 아래 `LOOK`까지 넣어 330개 중 0개, 간격 오차 최대 0.53 mm. 2026-12-24 실제 영상 10장도 모두 잼 |
| 새 파일 `flatten_node.py`(실행 이름 `flatten`), `choose.py`, `setup.py` | 없음. 한 번 쓰는 `one_stroke`만 있음 | 학습한 정책(`ppo.pt`)이 고른 쓸기를 평평해질 때까지 이어서 씀. 스크래퍼는 처음에 한 번 집어 끝까지 쥐고, 쥔 채로 찍는 자리에서 찍음. 벽에서 2 mm보다 가까우면 안쪽으로 옮겨 씀. 카메라가 보는 쪽 끝 벽이 50 mm(`LOOK`)보다 가까우면 물러나서 간격을 잼. 할 수 없는 쓸기면 지도를 뒤집어 다른 쓸기를 고름. `view`(찍는 자리의 관절 각도)를 주면 시작할 때 곧게 182 mm 로 올라간 뒤 스스로 그 자리로 감. 그리퍼가 블록을 쥔 폭이면 움직이지 않음 | 사용자 결정(2026-12-24): 실제 로봇을 PPO로 끝까지 쓺, 찍을 때마다 스크래퍼를 내려놓지 않음, 필요 없는 멈춤은 기록만 함. 처음 만든 것은 실제 실행 4번이 모두 힘이나 로봇 이상이 아닌 확인 조건 때문에 멈췄음 |
| `stroke_node.py`의 `OneStroke`, `main` | `one_stroke`에만 쓰는 구조 | `flatten`이 이어받아 쓰게 나눔. `check(holding)` 추가. `one_stroke`의 동작은 같음(F5 시험 17개 통과) | 이동, 잡기, 반납 코드를 두 번 만들지 않으려고 |
| `stroke_node.py`의 `top`, `REACH`, `AIR`, `Late` | 옆으로는 늘 182 mm 위에서만 움직임. 1 mm 안에 도착하지 못하면 멈춤 | 팔이 어깨에서 손목까지 757 mm 넘게 펴지는 먼 쪽에서는 그만큼 낮게(인도의 먼 모서리에서 118 mm) 지나감. 공중에서 지나가기만 하는 자리는 5 mm 안이면 도착으로 봄 | 2026-12-24 20:07 실제 실행이 먼 쪽 끝 위 182 mm(팔 772 mm, 3번 관절 14.6도)에 1.26 mm 를 남기고 멈춤. 모자란 방향이 팔이 펴지는 방향과 1.4도 차이. 정책이 고르는 쓸기 636개 중 33%가 이런 자리를 지남 |
| `flatten_node.py`의 `shoot`, `WAIT`, `CALM` | 지도를 세 번 찍어 못 쓰면 끝냄 | 60초까지 기다리며 다시 찍음. 쓸 수 있게 된 뒤 5초 동안 그대로여야 움직임 | 2026-12-24 20:04 실제 실행이 사람 손이 인도를 가려 3초 만에 끝남 |
| `height_map.py`의 `bed_faces`, `flatten_node.py`의 `settle` | 마주 보는 두 벽이 옮겨진 양의 평균만 봄 | 두 벽을 따로 읽고, 자갈은 벽을 안쪽으로 들어와 보이게만 한다는 것을 써서 있을 수 있는 범위 안에서 앞에서 본 자리를 믿음. `bed_shift` 값은 앞과 같음 | 끝 벽 옆에 자갈이 쌓인 실제 지도에서 시작한 가상 실행 3번 중 2번이 벽을 3~4.5 mm 잘못 읽어, 1.6 mm 튀어나왔는데 평평하다고 끝냄. 고친 뒤 5번에서 남은 최대 차이 0.75~1.03 mm |
| `choose.py`의 `cut_depth`, `DEPTH`, `flatten_node.py`의 `loop`, `SURE`, `DEEP` | 자갈이 날끝보다 더 파이는 깊이를 2.9 mm에서 시작해 `planner.dig_error`로 맞춤 | 날이 깎고 지나간 가운데 면이 날끝보다 얼마나 낮은지 전후 지도에서 바로 잼. 3.2 mm에서 시작해 잰 값과 평균 냄(2.5~3.8 mm 안) | 2026-12-24 실제 쓸기 11번의 깊이는 3.0~3.3 mm인데 `dig_error`는 2.3~2.6으로 재서 날을 너무 낮게 내림. 20:24 실행에서 쓸기 끝에 쌓인 자갈이 14.8, 25.4 mL(계획 9.3, 9.4)였고 벽 위에 1.25 mL가 남음. 시뮬레이션에서 0.7 mm 얕게 믿게 하면 24번 중 12번만 평평해지고 벽 위 1.27 mL, 3.2 mm로 믿으면 24번 모두와 0.33 mL |
| `choose.py`의 `gentle`, `LEAST`, `GENTLE`, `RISK`, `SPILT` | 정책이 고른 쓸기를 그대로 씀(15 mL까지) | 한 번에 10 mL보다 많이 밀거나, 믿은 것보다 0.4 mm 더 파였을 때 벽 위나 밖으로 0.1 mL 넘게 넘칠 쓸기는 날끝을 올려 씀. 넘칠 것 같아도 5 mL는 밂 | 학습의 보상(`ppo.py`의 `LOSS`)은 밖으로 떨어진 자갈만 벌하고 벽 위에 남은 것은 벌하지 않음. 실제 깊이는 쓸기마다 0.4 mm쯤 다름. 이 차이를 넣은 시뮬레이션 21번(실제 지도 2개, 거친 지형 5개)이 모두 평평해짐. 쓸기 중앙값 9번(최대 14), 벽 위 중앙값 0.24 mL(최대 0.79), 밖 최대 0.60 mL. 쓸기 횟수는 늘어남 |
| `flatten_node.py`의 `grasp`, `Turned`, `TURN`, `blade.py`의 `find`, `HELD` | 쥔 날의 기울기를 -5~5도에서 시작해 찾고 12도까지만 받음. 날을 못 찾으면 네 쓸기를 다 포기하고 반납 | -15~10도에서 시작해 찾고 20도까지 받음. 쓸고 난 뒤 처음보다 5도 넘게 돌아갔거나 날을 못 찾으면 받침에 꽂았다가 다시 쥐고 같은 쓸기를 이어서 함 | 2026-12-24 20:28 실제 쓸기에서 스크래퍼가 손 안에서 9도 돌아가(-4.6 → -13.5도) 날을 찾지 못하고 끝남. 고친 뒤 그때 찍은 사진 9장 중 7장에서 찾음. 실제 로봇에서 다시 쥐는 것은 아직 해 보지 않음 |
| `test/test_flatten_node.py`, `test/test_gap.py`, `test/world.py` | 없음 | F15-1 한 번 집어 끝까지 쓰고 한 번 놓음, F15-2 간격을 못 재면 다른 쓸기, F15-3 네 쓸기를 다 못 하면 내리지 않고 반납, F15-4 힘 20 N이면 그 자리에 멈춤, F15-5 기록이 실패해도 계속함, F15-6 안쪽으로 옮기기와 뒤집기, F15-7 낮은 곳에서 시작하면 곧게 올라간 뒤 찍는 자리로 가고, 블록을 쥐었거나 가는 길이 낮으면 가지 않음. F15-8 공중에서 닿지 못하면 멈추지 않고 다른 쓸기, F15-9 인도가 손에 가리면 기다림, F15-10 끝 벽 옆에 쌓인 자갈을 벽으로 보지 않음, F15-11 파인 깊이를 바로 재고 많이 미는 쓸기의 날을 올림, F15-12 스크래퍼가 손 안에서 돌아가면 다시 쥐고 이어서 함. `world.py`의 로봇도 팔이 770.5 mm 넘게는 펴지지 않게 함(고치기 전 코드는 여기서 실제와 같이 멈춤). F8-4에 가린 돌기, 쥐지 않은 화면, 돌아간 스크래퍼 추가 | 가상 로봇·가상 영상에 실제로 잰 오차를 넣은 전체 실행 12번도 모두 평평해짐 (11번은 4~6번, 1번은 14번 쓸기). 깊이와 넘침을 고친 뒤에는 4번 모두 평평하다고 끝남(8~15번 쓸기, 실제로 남은 최대 차이 0.70~1.10 mm, 그중 2번은 도중에 스크래퍼를 돌려 놓음). 실제 로봇에서는 20:05(2번 쓸고 멈춤)와 20:24(3번 쓸고 반납)에 썼고, 1 mm까지 편 적은 아직 없음 |
| `planner.py`의 `rough` | 없음 | 지형의 높낮이를 키우거나 줄여 최대 차이를 정한 값에 맞춤 | 연습 지형(중앙값 4.0 mm)이 실제 자갈(11.9 mm)보다 완만함 |
| `evaluate.py`의 `--moving`, `--shift`, `--rough`, 결과 열 `moving`, `shift` | 없음 | 계획이 모르는 자갈 값과 거칠기의 범위. 주지 않으면 시작값 그대로. 지형과 `dig`, `repose`의 난수는 전과 같음 | 연습 범위를 넓혀 시험(F12-3) |
| `learn.py` | 없음 | 쓸기 선택 학습. `play`는 새 지형을 끝까지 쓸어 본 기록을 모으고, `fit`은 앞으로 남은 쓸기 횟수를 신경망에 가르침. 시험 지형 0~1099번은 쓰지 않음. PyTorch 필요 | 강화학습 시작(2026-12-24 사용자 결정: 지금 시뮬레이션으로 먼저 학습) |
| `planner.py`의 `plan`에 `judge`, `run`에 `**how` | 마지막 후보를 `cost`로 고르고, 모두 나빠지면 멈춤 | `judge`를 주면 후보를 추리는 것은 그대로 두고 마지막 선택만 신경망 값으로 함. 멈추지 않음. 주지 않으면 전과 같음 | 쓸기를 고르는 방식만 바꿔 끼우기 위함(팀 노션 03-5) |
| `ppo.py`, `test/test_ppo.py`, [learning.md](../parts/flatten/learning.md) | 없음 | 다음 쓸기 하나를 고르는 정책의 모방학습(`imitate`)과 PPO(`train`). `Policy`(신경망), `Env`(학습용 환경), `safe`(한도를 넘는 쓸기의 날을 올림), `decode`/`encode`(정책의 출력 ↔ 쓸기 8개 값), `picker`(`planner.run`에 끼우는 함수). 시험 F14. **학습은 하지 않음** | 사용자가 승인한 PPO 설계(2026-12-24). 벽 높이는 입력에 넣지 않음 |
| `planner.py`의 `run`에 `pick`, `evaluate.py`의 `--policy` | 없음 | `pick(찍은 Bed, 쓴 횟수)`를 주면 그것이 쓸기를 고름. 주지 않으면 전과 같음 | 학습한 정책을 지금 방식과 같은 조건으로 시험하기 위함(F14-6) |
| `learn.py`의 `left`, `logger` | `judge` 안에서 지도 한 장씩 계산, 로그는 `main` 안 | 지도 여러 장을 한꺼번에 계산하는 `left`와 로그 함수로 나눔. `judge`의 값은 같음(지형 40개, 차이 1e-5번 이하) | `ppo.py`의 보상과 로그에 씀 |
| `evaluate.py`의 `--net`, `--look` | 없음 | 신경망 파일과, 벽까지 넣어 다시 계산할 후보 수(기본 6) | F13-1 |
| `test_sand_sim.py`의 F12-4, F12-5 | 없음 | 거칠기 맞추기, 두 비탈과 닿는 면 시험 | 위 변경 확인 |
| `gripper.py` | 없음 | `from_flange`: 플랜지 자세 → 그리퍼 자세. `from_stroke`: 쓸기 → 시작·끝 그리퍼 자세 | 그리퍼 기준으로 한다는 사용자 결정. 날끝용 TCP는 만들지 않음 |
| `gripper.py`의 `from_stroke` | `drop`을 직접 넣음(기본값 없음). 높이를 로봇 높이로 봄. 날 방향은 한 가지 | `blade` 47.3 mm, `high` 9.7 mm가 기본값. 카메라 높이를 받아 로봇 높이로 바꿈. 6번 축이 덜 도는 쪽으로 날을 쥠 | 스크래퍼는 우선 1차와 같다는 사용자 결정. 카메라 높이가 로봇보다 약 9.7 mm 큼 |
| `stroke_node.py`, [one-stroke.md](../parts/flatten/one-stroke.md) | 없음 | 한 번 쓸고 전후 지도를 예상과 비교하는 노드 `one_stroke`. `act`를 주지 않으면 로봇을 움직이지 않음 | 팀 노션 03의 4단계 |
| [design.md](../parts/flatten/design.md) | 없음 | 평탄화 시스템 설계 초안. 스크래퍼 인식과 잡기, 인도 인식, 승인 반복, 전체 계획, 안전기능, 예외처리, 시험 F7~F11. 코드는 바꾸지 않음. 첫 촬영은 스크래퍼 없이, 그 뒤는 쥔 채 촬영. 벽 간격은 날을 내리기 직전에 카메라로 재고 옮겨 1 mm | 2026-12-24 사용자 결정을 한 문서로 정리. 팀 노션 03-5~03-11과 대응 |
| `walkway.py`, `blade.py`, `gap_node.py`(실행 이름 `measure_gap`), `setup.py`, `package.xml`의 `python3-opencv` | 없음. 벽 자리는 깊이 지도(`bed_shift`), 날끝은 사람이 잰 `blade_side` | 색 영상 한 장에서 벽 돌기와 쥔 날끝을 찾아 간격과 옮길 양을 계산. `measure_gap`은 로봇을 움직이지 않음. `one_stroke`와 `CLEAR` 5 mm는 그대로 | 날과 벽의 간격이 1~2 mm여야 합격(3 mm 12/24, 5 mm 1/24). [크리티컬 포인트](../parts/flatten/design.md#크리티컬-포인트) |
| `test/scene.py`, `test/test_gap.py`, `test/test_gap_node.py` | 없음 | 간격을 정확히 아는 가상 영상과 F7-5, F8-4, F8-6의 가상 시험 46개 | 실제 로봇 시험 전에 확인 |
| [design.md](../parts/flatten/design.md)의 크리티컬 포인트, 모듈 4와 5, 시험, 구현 순서 | 크리티컬 포인트 없음. 벽은 깊이 영상의 가장자리. 날끝 앞뒤 -3.9 mm | 간격별 합격 수와 측정 결과 추가. 벽은 색 영상의 돌기. 날끝 앞뒤 -2.5 mm. 높이는 가까이서 찍은 사진에서 가정보다 약 2.2 mm 낮게 보임(날 길이 오차는 아님, 2026-12-25 정정) | 2026-12-24 실제 사진과 가상 영상으로 확인 |
| [design.md](../parts/flatten/design.md)의 결정한 것, 아직 정하지 않은 것 | 첫 시연 구역을 정하지 않음 | 아래쪽 인도 | 2026-12-24 사용자 결정. 코드는 바꾸지 않음. `height_map_node.py`와 `gap_node.py`의 `area` 기본값은 아직 `upper`이므로 실행할 때 `area:=lower`와 `bed:=config/bed_lower.json`을 함께 넣음. 팀 노션은 위쪽 보도로 적혀 있어 팀에서 고쳐야 함 |
| `lower_node.py`(실행 이름 `lower_test`), `setup.py`, `test/test_lower_node.py`, [lower-test.md](../parts/flatten/lower-test.md), `evidence/20261224-lower-test-view.jpg` | 없음 | 쥔 날을 여섯 자리에서 벽 안으로 5 mm만 내리고, 카메라로 계산한 간격과 깊이를 사람이 잰 값과 비교. 자리마다 사진 → 옆으로 옮김 → 승인 → 내림 → 잰 값 입력 → 승인 → 올림. 시험 F8-8, F8-10 | F8-4를 카메라로 20번 재는 대신 직접 내려 보자는 2026-12-24 사용자 의견 |
| `grasp.py`, `pick_node.py`(실행 이름 `pick_test`, `find_scraper`), `setup.py`, `test/dock_scene.py`, `test/test_grasp.py`, `test/test_pick_node.py`, [pick-test.md](../parts/flatten/pick-test.md), `evidence/20261224-pick-near.jpg` | 정해진 자리에서만 잡음(`stroke_node.pick`) | 카메라로 손잡이 윗면을 찾아 자리와 각도를 맞춰 잡고, 3 cm 들어 폭을 확인한 뒤 돌려놓음. 시험 F7-1, F7-2, F7-4, F7-6~F7-8 | 스크래퍼가 조금 틀어져도 잡기 위함(2026-12-24 사용자 결정, 팀 노션 03-6). `stroke_node.py`, `lower_node.py`는 바꾸지 않아 `one_stroke`와 `lower_test`는 전처럼 정해진 자리에서 잡음 |
| [design.md](../parts/flatten/design.md)의 모듈 1~3, 잡을 위치 찾기, F7-6~F7-8, 구현 순서, 파일 | 깊이 영상으로 위치와 기울기를 구함. `grasp.py` 없음 | 깊이로는 대략적인 자리만, 바로 위의 색 영상으로 자리와 각도를 정함. 높이와 기울기는 `pick` 값 | 깊이로 잰 각도는 최대 4.7°, 자리는 약 4 mm 틀림 |
| `stroke_node.py`의 `sweep`, 새 함수 `above`, `still` | `sweep(act, area)`. 벽 위에서 자갈까지 모두 2 mm/s | `sweep(act, area, z=None)`. `z`는 쓸기 전 높이 지도이고, 주지 않으면 전과 같음. 주면 날 아래 가장 높은 자갈 3 mm 위까지 20 mm/s, 그 아래 2 mm/s | 자갈 높이를 아는데 너무 느리다는 2026-12-24 사용자 지적. 실제 쓸기 4번 기준 10.2~10.9 → 3.8~5.9초(F5-14) |
| `stroke_node.py`의 `move`, `Touch`, `OneStroke`의 `name`, `main`의 `kind` | 힘 한도는 `FORCE` 하나. 넘으면 `RuntimeError`. 반환값 없음 | 한도 `stop`을 받을 수 있고 가장 많이 변한 힘을 돌려줌. 넘으면 `Touch`(`RuntimeError`의 한 종류). 노드 이름과 실행할 종류를 받음. 주지 않으면 전과 같음 | `lower_test`가 이동, 잡기, 정지를 그대로 씀 |
| `blade.py`의 `wedge`, `place`의 `points`, `gaps`의 `deep`, `show` | 끝까지(13 mm) 내렸을 때의 간격만 계산 | 벽 안으로 `deep` mm 내렸을 때의 간격. 날 없이 벽만 그릴 수 있음. 주지 않으면 전과 같음 | 날이 위로 갈수록 두꺼워 5 mm만 내리면 간격이 약 1.4 mm 넓음 |
| `gap_node.py`의 `GapNode`의 `out`, `run(area, plan, held)`과 반환값, `gap.json`의 `picture`, `walls`, `walkway.find`의 `walls` | 파라미터로만 받고 기록 하나를 돌려줌 | 기록을 돌려주고 찾은 인도와 날끝은 `found`, `tip`에 남김. `held=False`면 벽만 찾음. `walls`는 벽마다 보이는 돌기 수(-Y, +Y, 로봇, 먼 쪽). `measure_gap`의 동작은 같음 | `lower_test`가 자리마다 다시 씀 |
| `test/world.py`의 `force`, `test_stroke_node.py`의 F5-14, F5-15 | 힘은 `hit` 하나로 정함 | 시험마다 힘을 바꿀 수 있음. 빠른 내리기와 팔 길이 시험 추가 | 위 변경 확인 |
| [design.md](../parts/flatten/design.md)의 시험 F8-4, F8-6~F8-10, 날을 내리는 순서, 이동 높이, 날의 기울기. [one-stroke.md](../parts/flatten/one-stroke.md)의 값, F5-2, F5-14, F5-15 | F8-4는 20번 비교. 카메라 방향 규칙 없음. 기다리는 높이는 벽보다 약 13 mm 위로 적음 | F8-4는 여섯 자리에 내림. **카메라가 가까운 벽을 보게 쥠.** 기다리는 높이는 벽 블록 윗면보다 약 15 mm 위(값 45 mm는 그대로) | 가상 영상에서 반대쪽을 보면 먼 쪽 끝은 모두 실패, +Y 쪽은 12번 중 4번이 1 mm 넘게 틀림 |
| `planner.py`의 `fit_dig` | 없음. `dig_error`로 빠르게 구함 | 벽과 비탈까지 계산해 파고든 깊이를 구함(약 3초). `one_stroke`만 씀. `run`은 그대로 `dig_error` | 쓸기 한 번으로 구할 때 오차 최대 0.47 → 0.07 mm |
| `sand_sim.py`의 `fits`, `planner.py`의 `plan` | 벽 간격 `clear`를 띄울 수 없는 날 각도도 고름 | 고르지 않음. 고른 쓸기는 간격을 지킨 위치로 돌려줌 | 첫 실기에서 벽과 5 mm 띄우기 위함. 기본값 1 mm에서는 결과가 전과 같음(지형 12개 확인) |
| `height_map_node.py`의 `__init__`, `run` | 저장만 하고 반환값 없음 | 저장 폴더 `out`을 받을 수 있고 (구역, 지도, 기록)을 돌려줌. 인도 둘레 30 mm까지의 원본 점을 `raw.npz`로 저장 | `one_stroke`에서 다시 씀. 팀 노션 03이 원본 깊이 보관을 요구함 |
| `height_map.py`의 `bed_shift`, `height_map_node.py`의 `PAD`, `save`, `run` | 없음. `map.png`는 인도 안쪽만 그림 | 인도 둘레 30 mm까지 1 mm 칸으로 만들어 벽이 `bed`에서 옮겨진 양을 구하고 `result.json`의 `bed_shift`와 로그에 남김. `map.png`에 둘레와 `bed` 네모(빨강)를 그림. 45 mm보다 높은 곳의 색은 빨강 → 주황 | 인도를 옮긴 것을 모르고 쓸면 벽에 부딪힘 |
| `stroke_node.py`의 `MOVED`, `bed_found.json` | 없음 | 옮겨진 양이 1.5 mm를 넘거나 알 수 없으면 움직이지 않음. 새로 잰 자리를 `bed`에 바로 쓸 수 있는 파일로 저장 | 위와 같음 |
| `planner.plan`의 `way`, `stroke_node.py`의 `way`, `WAYS` | 방향을 고를 수 없음 | 이동 방향의 범위를 주면 그 안에서만 고름. 주지 않으면 전과 같음(지형 12개 확인) | 실제 로봇에서 길이, 대각선, 폭 방향을 한 번씩 시험 |
| `config/bed_lower.json`, `setup.py` | 없음 | 20:47에 잰 아래쪽 인도 자리 | 실행할 때 `bed`로 넣음. 인도를 옮기면 다시 재야 함 |
| `test/world.py`, `test/test_stroke_node.py`, `evidence/20261223-virtual-stroke.jpg` | 없음 | 시험용 로봇·그리퍼·카메라·자갈과 F5-1~F5-6, F5-10~F5-12. 가상 로봇 결과 그림 | 실제 로봇 없이 확인 |
| `height_map_node.py`의 `tcp`, `robot` | `tcp`를 사람이 입력. 비우면 오류 | 비우면 로봇의 플랜지 자세를 읽어 그리퍼 기준으로 바꿈. 찍는 동안 카메라가 0.5 mm 넘게 움직이면 중단 | 로봇의 TCP 설정이 비어 있으면 228 mm 틀림 |
| `package.xml`, `setup.py` | - | `dsr_msgs2`, `onrobot_rg_msgs`, 실행 이름 `one_stroke` 추가 | 로봇 자세 조회와 이동, 그리퍼 열고 닫기 |
| `height_map.py`의 `PROBE_X`, `profile`, `plan_points` | X 30곳의 중앙값 | 삭제. `plan_grid`가 152×40칸 전체를 넘김 | Y 방향 높낮이 유지 |
| [flatten/height-map.md](../parts/flatten/height-map.md), `evidence/20261223-lower-gravel.jpg` | 없음 | 계산 순서, 시험 기준과 결과, 실제 자갈 측정 | 접촉 30점 대신 포인트클라우드로 높이 확인 |


## `flatten-ppo` 병합 (2026-12-24)

`flatten` `6730e35`에 `flatten-ppo` `35bebc2`를 합쳤습니다. **기준은 PPO 실험입니다(2026-12-24 사용자 결정).** 실험에 쓴 코드는 그대로 두고, `flatten`에만 있는 도구(`lower_test`, `pick_test`, `one_stroke`의 빠른 하강)를 거기에 맞췄습니다. 합친 코드는 실제 로봇에서 아직 실행하지 않았습니다.

### 기준이 된 실험

마지막 실기는 2026-12-24 21:14~21:30입니다(`flatten-log` 브랜치의 `flatten_log/c1_logs/flatten/20261224_211407_312691`). 15번을 쓸어 블록 폭 평균 높이의 최대 차이가 6.08 → 2.22 mm가 됐고, 가장 좋을 때는 13번째 뒤의 1.23 mm였습니다. 그때 합격 기준 1.0 mm에는 닿지 않았습니다. 2026-12-25에 기준을 1.5 mm로 바꿨고, 같은 지도라면 13번째에서 멈춥니다([아래](#합격-기준-10--15-mm-2026-12-25)).

| 실행 값 | 실험 | 저장소에 있는 값 |
| --- | --- | --- |
| `bed` | `bed_final4.json`: x0 355.791, x1 660.581, y0 -160.465, y1 -80.255, yaw 0.291 | `config/bed_lower.json`(12-23 20:47): x0 357.235, x1 662.025, y0 -156.225, y1 -76.015, yaw 1.1. **가운데가 4.5 mm, 각도가 0.8° 다름.** 두 브랜치 모두 이 파일을 고치지 않아 그대로 둠 |
| `pick` | (573.4, -222.3, 55.92, 170.6, 179.02, 82.32) | `stroke_node.PICK`은 1차 받침 자리. 실행할 때 `pick`으로 줌 |
| `blade_side` | (-0.3, -2.5) | 기본값 (0, 0). 실행할 때 줌 |
| `view` (찍는 자리의 관절 각도) | (-21.386, 37.004, 26.924, 0.307, 116.135, -21.147) | 기본값 없음. 실행할 때 줌 |
| `policy`, `handeye` | `flatten_log/c1_logs/real_ppo/ppo_best.pt`, `flatten_log/c1_logs/T_gripper2camera.npy` | 코드 브랜치에 없음. `flatten-log`에서 받음 |

### 파일마다 합친 방법

`flatten_node.py`, `choose.py`, `ppo.py`, `sand_torch.py`, `sand_sim.py`, `planner.py`, `height_map.py`, `height_map_node.py`, `gripper.py`와 `test_flatten_node.py`, `test_gap.py`는 `flatten-ppo`와 똑같습니다. 나머지는 아래와 같습니다.

| 파일 | `flatten` | `flatten-ppo` | 합친 뒤 | 이유 |
| --- | --- | --- | --- | --- |
| `stroke_node.py`의 `go`, `sweep`의 마지막 이동 | `ARM` 637 mm, `over`: 먼 쪽 끝에서 로봇 쪽으로 당겨 비스듬히 오르내림. 쓸고 나서 45 mm까지만 올림 | `REACH` 757 mm, `top`: 먼 쪽에서는 낮은 높이로 곧게 오르내림. 쓸고 나서 `top`까지 올림 | `flatten-ppo`. `ARM`과 `over`는 삭제 | 20:07 실기가 팔 772 mm에서 멈춘 뒤 고친 방식이고, 21:14 실기에서 15번 모두 도착함 |
| `stroke_node.py`의 `move`, `arrive` | `move(pose, speed, rest, limit)`: 네 번째 값은 힘 한도(N). 가장 많이 변한 힘을 돌려주고 넘으면 `Touch` | `move(pose, speed, rest, near)`: 네 번째 값은 도착 허용 거리(mm). 한도는 `self.force` | `flatten-ppo`에 선택 인자 `stop`(N)을 더함. 주지 않으면 `self.force`(`one_stroke` 30 N, `flatten` 20 N). `near`와 `stop`은 이름으로만 줌. 돌려주는 힘과 `Touch`(`RuntimeError`의 한 종류)는 남김 | 그대로 합치면 `lower_test`와 `pick_test`의 5 N 정지가 오류 없이 30 N으로 바뀜(F5-16) |
| `lower_node.py`, `pick_node.py`의 `move` 호출 | `move(..., TOUCH)` | 없음 | `move(..., stop=TOUCH)` | 위 변경에 맞춤 |
| `stroke_node.py`의 `sweep`, `stroke` | `sweep(act, area, z)`: 자갈 3 mm 위까지 20 mm/s | `sweep(act, area)`: 모두 2 mm/s | `flatten-ppo`에 선택 인자 `z`를 더함. `one_stroke`만 `z`를 줌. `flatten` 노드는 자기 `sweep`(2 mm/s)을 그대로 씀 | 빠른 하강은 `flatten`의 사용자 결정. 실험한 동작은 바꾸지 않음 |
| `gap_node.py`의 `GapNode.run` | (찾은 인도, 날끝, 기록)을 돌려줌 | 기록 하나를 돌려줌 | `flatten-ppo`. 찾은 인도와 날끝은 `found`, `tip`에 남기고 `lower_node.look`이 읽음 | 자동 병합만 하면 `flatten` 노드가 간격을 잰 뒤 `TypeError`로 멈춤(F15-1) |
| `gap_node.py`가 `walkway.find`에 주는 `hide` | 없음 | 쥔 스크래퍼에 가린 곳을 늘 뺌 | 쥐고 있을 때는 `flatten-ppo`. 집기 전에 찍을 때(`held=False`)만 빼지 않음 | 집기 전에는 가리는 것이 없음 |
| `lower_node.py`의 `one`, 새 함수 `aside`, F8-10 | 끝 벽 바로 앞(5, 6번 자리)에서 간격을 잼 | `flatten_node.back`: 끝 벽이 50 mm(`LOOK`)보다 가까우면 물러나서 재고, 같은 자세로 옆으로만 옮김 | `flatten-ppo`의 `back`을 씀. `result.json`의 `before_mm`, `after_mm`은 전처럼 내릴 자리의 간격 | 끝 벽 앞에서는 벽 돌기가 쥔 스크래퍼에 가림. 아래 실제 사진 비교 |
| `walkway.py`의 `find` | 기록에 `walls` | `hide` 추가 | 둘 다 | 서로 다른 기능 |
| `blade.py` | `wedge`, `place`의 `points`, `gaps`의 `deep`, `show`의 `p=None` | `edges`, `find`의 어두운 벽 처리, `cover`, `HELD` 20도 | 둘 다. `flatten`의 인자를 주지 않으면 `flatten-ppo`와 같은 값 | 서로 다른 기능 |
| `setup.py` | `lower_test`, `find_scraper`, `pick_test` | `flatten` | 네 개와 `one_stroke`, `measure_gap`, `height_map` | 실행 이름이 서로 다름 |
| `test/world.py` | `force()`로 힘을 바꿈 | 팔 길이 한계, `Fkin`, `MoveJoint` | 둘 다 | 두 브랜치의 시험을 모두 돌리기 위함 |
| `test_stroke_node.py`의 F5-15, F5-16 | F5-15는 `over`를 시험. F5-16 없음 | 없음 | F5-15는 `top`을 시험. F5-16은 `near`와 `stop`을 이름으로만 받는지 확인 | 위 변경 확인 |

### 실험과 같은지 확인한 것

실제 로봇은 움직이지 않았습니다. 로그 `log/flatten_merge_20261224`. 시험한 코드는 `ws_cobot2/src/paving_flatten`에서 `cat paving_flatten/*.py test/*.py setup.py | sha1sum`의 앞 12자리가 `4315835a6731`입니다.

| 확인 | 결과 | 로그 |
| --- | --- | --- |
| 21:14 실기의 높이 지도 15장과 간격 사진 34번을 원래 PPO 코드와 합친 코드에 다시 넣음 | 두 코드의 결과가 완전히 같음. 로봇이 남긴 기록과도 쓸기 15개는 0.000002(mm, 도), 간격 33번은 0.004 mm 안에서 같음. 나머지 1번은 그때처럼 벽을 찾지 못함 | `replay.log` |
| 스크래퍼를 쥐고 찍은 실제 사진 60장에서 벽 찾기 | 가린 곳을 빼면(`flatten-ppo`) 60장, 빼지 않으면(`flatten`) 50장 성공. 둘 다 성공한 50장의 차이는 최대 0.17 mm | `hide_compare.log` |
| 시험 전체 | 194개 통과, 1개 건너뜀(GPU 없음) | `all.log`와 묶음별 로그 |
| `lower_test`를 두산 가상 로봇에서 끝까지 실행(F8-9) | 여섯 자리 모두 도달. 실제 간격과 계획의 차이 최대 0.28 mm, 6번 축 -111~78°. 일부러 2.2 mm 낮게 숨긴 날끝은 여섯 자리 모두 깊이 7.2 mm로 드러남. 합치기 전과 같음 | `virtual/run.log`, `virtual/check.log` |

- 합친 뒤 `flatten`과 `one_stroke`는 시험용 로봇에서만 돌렸습니다. 두산 가상 로봇에서는 다시 돌리지 않았습니다.
- 끝 벽에서 44 mm보다 가까이 찍은 실제 사진은 없습니다. 5, 6번 자리에서 물러나야 한다는 것은 시험용 영상에서만 확인했습니다.
- 로봇을 쓰는 시험은 다른 시험과 겹쳐 돌리지 않습니다. 겹쳐 돌렸을 때 `lower_test`가 서비스 응답을 2초 안에 받지 못해 한 번 실패했고(`overloaded/`), 같은 코드를 따로 돌리면 통과했습니다.

### 함께 옮길 항목

- `move`나 `arrive`를 부르는 새 코드는 `near=`(mm)와 `stop=`(N)을 이름으로 적습니다.
- `lower_node.py`는 이제 `flatten_node.py`의 `back`을 씁니다. 함께 옮겨야 합니다.
- `flatten-repair`는 F15 시험 번호가 `flatten` 노드의 시험과 겹칩니다. 합칠 때 번호를 바꿔야 합니다.

## 브랜치 관리 (2026-12-24 사용자 결정)

- 평탄화 코드는 `flatten` 하나로 모읍니다. 실험은 `flatten`에서 브랜치를 만들어 하고, 시험을 통과하면 바로 합친 뒤 지웁니다. 이번 충돌은 `flatten`과 `flatten-ppo`가 같은 파일 4개를 따로 고쳐서 생겼습니다.
- 로그는 `flatten-log` 하나로 모읍니다. `flatten`을 `flatten-log`에 합치고, 용량이 크므로 반대 방향으로는 합치지 않습니다.
- 충돌이 없어도 시험을 돌린 뒤 푸시합니다. 인자의 뜻이 바뀐 것은 Git이 알려 주지 않습니다(위 표의 `move`).
- `main`은 시험을 통과한 통합본으로 씁니다. 언제 합칠지는 팀과 정해야 합니다.
- 2026-12-24 23:49에 원격 브랜치 4개를 지웠습니다(사용자 승인). 이미 합쳤거나 더 쓰지 않는 것들입니다.

| 지운 브랜치 | 마지막 커밋 | 내용이 있는 곳 |
| --- | --- | --- |
| `flatten-ppo` | `35bebc2` | `flatten` |
| `flatten-ppo-log` | `8924493` | `flatten-log` |
| `flatten-records` | `102c596` | 기록 700개는 `flatten-log`의 `flatten_log/rl_first_20261224_1410/play0`. 나머지 한 파일은 받는 방법을 적은 `README.md` |
| `gulbi` | `34f1b30` | 원격에는 없음. 브랜치를 지운 PC의 로컬 브랜치 `gulbi`에만 있음 |

2026-12-28에 원격 브랜치 2개를 더 지웠습니다(사용자 승인). 로컬 브랜치와 작업 폴더는 지운 PC에 남겨 두었습니다.

| 지운 브랜치 | 원격의 마지막 커밋 | 내용이 있는 곳 |
| --- | --- | --- |
| `codex/flatten-tolerance` | `922e528` | 커밋 전부가 `flatten`에 있음 |
| `flatten-repair` | `cbc4f8f` | 영역 쓸기 코드는 `flatten-v2`가 넓혀서 이어받음. 커밋 `d84909f`, `2a80d2a`, `cbc4f8f`(처음 코드와 시험 결과)는 원격에 없고 지운 PC의 로컬 브랜치 `flatten-repair`에만 있음 |

## 날끝 2.2 mm 설명 정정 (2026-12-25)

"날끝이 코드의 가정보다 약 2.2 mm 낮다"는 설명을 고쳤습니다. 코드 동작은 바뀌지 않았습니다(`NEAR` 3.0 그대로, 주석만 바꿈).

- 이유: [카메라 높이 - 로봇 높이 9.7 mm](../parts/flatten/one-stroke.md#카메라와-로봇의-높이-차이)를 만든 세 값 중 8.7(받침의 스크래퍼 윗면)과 9.8(바닥 돌기 윗면)은 1차 날 길이(플랜지에서 275.3 mm)를 가정한 로봇 높이로 구했습니다. 날 길이가 틀리면 그 오차가 9.7에도 같이 들어가, `gripper.from_stroke`의 높이 변환(로봇 z = 카메라 높이 - 9.7 + 47.3)에서 상쇄됩니다. 그래서 가까이서 찍은 사진의 2.2 mm 차이와 쓸기 뒤 2.5~3.4 mm 더 낮아진 자갈은 날 길이 오차로 설명되지 않습니다.
- 사진의 2.2 mm는 카메라가 가까운 날(약 10~20 cm)과 먼 인도를 잴 때 오차가 다른 것일 가능성이 큽니다(확정 아님).

| 파일·위치 | 이전 | 현재 |
| --- | --- | --- |
| `docs/parts/flatten/design.md` 날끝 높이 문단 (모듈 4 사진 결과) | 날끝이 가정보다 약 2.2 mm 낮게 나옴. 쓸기에서 자갈이 2.5~3.4 mm 낮아진 것과 방향이 같음 | 2.2 mm 낮게 보였지만 날 길이 오차로 보지 않음. 이유와 카메라 거리별 오차 가능성 |
| `docs/parts/flatten/design.md` 남은 일의 날끝 높이 | F8-7로 확인하고 맞으면 `gripper.BLADE`를 고침 | F8-7은 카메라 높이로 명령한 날끝이 인도 높이에서 그 자리에 가는지 보는 시험. `BLADE`를 고치면 `CAMERA_HIGH`도 같은 날 길이로 다시 구함 |
| `docs/parts/flatten/lower-test.md` 깊이 읽는 법 | 사진처럼 날끝이 2.2 mm 낮으면 5.8 mm | 날끝이 계획보다 2.2 mm 낮으면(가까이서 찍은 사진에서 보인 차이) 5.8 mm |
| `docs/parts/flatten/one-stroke.md` 값 표의 내리기 | 3 mm는 날끝이 2.2 mm 낮을 수 있고 지도 오차가 약 1 mm인 것에 맞춤 | 3 mm는 카메라 높이 보정의 흔들림(8.7~10.7 mm)과 지도 오차 약 1 mm에 여유를 둔 값 |
| `paving_flatten/stroke_node.py` `NEAR` 주석 | 날끝이 2.2 mm 낮을 수 있고 지도 오차가 약 1 mm | 카메라 높이 보정의 흔들림 약 1 mm와 지도 오차 약 1 mm에 여유 |
| 이 문서의 바뀐 파일 표(design.md 줄), 주요 값 표(`NEAR` 줄), 남은 일(F8-4, F8-6, F8-7 줄) | 날끝이 가정보다 약 2.2 mm 낮음 | 위와 같은 뜻으로 고침 |

- 그대로 둔 것: 날끝을 일부러 2.2 mm 낮게 숨겨 두고 알아내는지 보는 시험 조건입니다(F5-14, F8-9, `test_stroke_node.py`, `test_lower_node.py`, `lower-test.md`의 F8-9 결과, 이 문서의 F8-9 줄). 실제 값을 주장하는 것이 아니라 숨긴 오차를 찾는지 보는 조건이라 바꾸지 않았습니다.
- 함께 옮길 항목: `gripper.BLADE`를 바꾸는 사람은 `CAMERA_HIGH`도 같은 날 길이로 다시 구해야 합니다. 하나만 바꾸면 모든 쓸기 높이가 바꾼 만큼 어긋납니다.

## 합격 기준 1.0 → 1.5 mm (2026-12-25)

사용자 결정(2026-12-25)으로 블록 폭(24 mm) 평균 높이의 최대 차이를 1.0 mm에서 1.5 mm로 바꿨습니다. 이유는 6 mm 자갈로 만들 수 있는 평평함, 깊이 카메라의 오차, 품질 검사의 단차 허용입니다([이유](../parts/flatten/sand-sim.md#합격-기준)). 기준 커밋은 `8cecc41`입니다. 로그 `log/limit_1_5_20261225_1335`는 아직 이 PC에만 있고 `flatten-log`에는 올리지 않았습니다.

| 파일·위치 | 이전 | 현재 | 이유 |
| --- | --- | --- | --- |
| `paving_flatten/planner.py` 14번째 줄 `LIMIT` | 1.0 | 1.5 | 합격 기준. `flat`의 기본값 |
| `paving_flatten/planner.py` 15번째 줄 `STOP` (식 `LIMIT - 0.05`는 그대로) | 0.95 | 1.45 | 쓸기를 멈추는 값. 지도 잡음 때문에 일찍 멈추지 않게 조금 작게 둠 |
| `test/test_sand_sim.py`의 F6-1 | `test_f6_1_one_block_width_may_be_1_mm_off`, ±0.9 mm 합격, ±1.1 mm 불합격 | `test_f6_1_one_block_width_may_be_1_5_mm_off`, ±1.4 mm 합격, ±1.6 mm 불합격 | 새 기준의 경계 확인 |
| `docs/parts/flatten/design.md` 결정한 것의 합격 기준, F11-1 | 평균 1 mm, 최대 1 mm | 최대 1.5 mm | 위와 같음 |
| `docs/parts/flatten/sand-sim.md` F6-1, 합격 기준, 결과, 한계 | 평균 1 mm, 최대 1 mm | 최대 1.5 mm. 바꾼 이유 표, 2026-12-25 결과, 1차 실기와 한계의 문장을 "이전 기준"으로 구분 | 위와 같음 |
| `docs/parts/flatten/learning.md` 남은 일 | 없음 | 기록 700개와 "남은 횟수" 신경망은 이전 기준으로 만든 것 | 다시 만들 때 알아야 함 |
| 이 문서 80번째 줄, 남은 일 | 1 mm | 1.5 mm. 21:14 실기 지도라면 13번째에서 멈춤 | 위와 같음 |

- **평균 조건은 따로 재지 않습니다.** 최대가 1.5 mm 이하면 평균도 그 이하이므로, 이전의 "평균 1 mm"를 대신하는 조건은 두지 않았습니다. 21:14 실기의 13번째 지도에서 평균은 0.36 mm였습니다.
- 바꾸지 않은 것: `lower_node`의 `LIMIT`(1 mm, 날을 내려 확인하는 시험의 기준으로 평탄도와 다른 값), 학습한 정책(`ppo_best.pt`, 110번째), 이전 기준으로 낸 결과 숫자.

### 확인한 것

실제 로봇과 두산 가상 로봇은 쓰지 않았습니다. 작업 폴더에 다른 세션이 고치던 파일(`flatten_node.py`, `pick_node.py`, `lower_node.py`, 새 파일 `camera_pick.py` 등)이 섞여 있어서, `git archive HEAD` 사본(코드 지문 `4315835a6731`)과 거기에 이 변경만 넣은 사본(`ec53792efe90`)에서 시험했습니다.

| 확인 | 결과 | 로그 |
| --- | --- | --- |
| 시험 전체 (바꾼 뒤) | 194개 통과, 1개 건너뜀(GPU 없음). 15분 13초. 같은 시각에 다른 세션의 시험이 다른 도메인(99)에서 돌았음 | `unit_after.log` |
| F6-1 | 시험만 바꾸고 `LIMIT` 1.0이면 ±1.4 mm 두 경우 불합격, 1.5로 바꾸면 통과 | `f6_1.log` |
| 21:14 실기 지도 16장을 다시 판정 | 이전 기준: 15번 동안 멈추지 않음. 새 기준: 13번째 쓸기 뒤 멈춤(최대 1.23 mm) | `real_replay.log` |
| 같은 지형의 시뮬레이션 비교 | 1.0 mm에서 합격하고 1.5 mm에서 불합격한 지형 없음. 실제 `flatten` 조건 93 → 97 / 100, 쓸기 중앙값 7 → 6. 나머지는 [결과](../parts/flatten/sand-sim.md#결과) | `before/`, `after/`, `compare.txt` |
| 바꾸기 전 전체 시험 | 작업 폴더에서 시작했다가 한 번만 돌리려고 멈춤. 멈추기 전 6번째 시험(F15-7 `test_f15_7_goes_to_the_view_first`)이 실패로 표시됨. 고치기 전 사본에서 `test_flatten_node.py`를 다시 돌리니 16개 모두 통과. 실패 원인은 확인하지 못함 | `unit_before_stopped.log`, `f15_before.log` |

### 함께 옮길 항목

- `LIMIT`과 `STOP`을 쓰는 곳: `planner.flat`, `plan`, `run`, `flatten_node.loop`, `evaluate`의 `flat` 열, `learn`의 `play`와 `left`, `ppo.Env`의 끝 판정(`learn.left`), `test_ppo.py`의 `left`. 값을 바꾸면 모두 함께 바뀝니다.
- `flatten-repair`: `planner.py` 사본이 아직 `LIMIT = 1.0`이고, `repair.py` 200, 203번째 줄이 `planner.LIMIT`과 `planner.STOP`을 씁니다. 그 브랜치를 쓸 때 맞출지 정해야 합니다.
- `jhk` 브랜치(`origin/jhk` `4f97e76`)의 `planner.py` 사본도 1.0입니다. 다른 사람의 브랜치라 건드리지 않았습니다.
- 팀 노션 03-5 "평탄화 기능 구성과 바꿔 끼울 부분"의 확인 기준을 2026-12-25 사용자 승인으로 고쳤습니다. 이전 "전체 평균과 평균 1 mm, 최대 1 mm 이하로 차이 난다" → 현재 "전체 평균과 최대 1.5 mm 이하로 차이 난다". 저장 뒤 다시 읽어 확인했습니다.
- 학습 기록과 "남은 횟수" 신경망을 새 기준으로 다시 만들려면 `learn play`, `learn fit`부터 다시 합니다.

## design.md 쓸기 선택 줄 정정 (2026-12-25)

설계 문서가 코드와 달라 고쳤습니다(사용자 승인). 코드 동작은 바뀌지 않았습니다.

| 파일·위치 | 이전 | 현재 | 이유 |
| --- | --- | --- | --- |
| `docs/parts/flatten/design.md` 결정한 것의 쓸기 선택 | 규칙 방식. 강화학습(PPO)은 학습한 뒤 바꿔 끼움 | 여러 번 쓰는 `flatten`은 학습한 PPO 정책이 고름(2026-12-24 실기부터). 한 번 쓰는 `one_stroke`는 규칙 방식 | `flatten-ppo` 병합(2026-12-24) 뒤로 `flatten` 노드는 `choose.py`로 PPO 정책을 부르고, `one_stroke`만 `planner.plan`(규칙 방식)을 씀 |

## v1 확정 준비 (2026-12-25)

사용자 결정(2026-12-25): 지금 `flatten`을 v1으로 하고 2026-12-26 아침 실기에서 확정합니다. 작업자 승인은 필요 없고, 롤러 충돌 확인은 v1에서 뺍니다. 카메라로 스크래퍼를 찾아 잡기(`find:=true`)도 v1에 넣습니다. 코드는 바꾸지 않았습니다.

| 파일·위치 | 이전 | 현재 | 이유 |
| --- | --- | --- | --- |
| `docs/parts/flatten/design.md` 결정한 것의 자동 반복 | 쓸 때마다 작업자가 승인해야 움직임 | 작업자 승인 없이 평평해질 때까지 이어서 씀(`each:=false`). 비상정지는 작업자가 맡음 | 사용자 결정 |
| 같은 문서 모듈 9. 승인 | 우선순위 MUST, 지금 코드 "없음" | v1에서는 필요 없음. `each:=true`일 때 터미널에서 y, 다시 고르기는 없음 | 사용자 결정. 코드와 맞춤 |
| 같은 문서 안전기능의 쓸기마다 승인 | 반복은 구현 예정 | `each:=true`일 때만. v1에서는 쓰지 않음 | 사용자 결정 |
| 같은 문서 안전기능의 롤러 충돌 방지 | 구현 예정 | v1에서 뺌. 시작 전에 작업자가 롤러를 경로에서 치움 | 사용자 결정 |
| 같은 문서 시험 F11-1 | 승인을 받으며 끝까지 실행 | 승인 없이(`each:=false`) 끝까지 실행 | 사용자 결정 |
| 같은 문서 시험 F11-2 | 없음 | v1 확정 시험: 사용자가 정한 지형 3개를 같은 v1 코드로. 15번 안에 평평함, 스크래퍼 없이 다시 찍은 최대 차이 1.5 mm 이하, 멈춤과 사람 개입 없음, 반납, 흘림 없음, 기록 완비. 코드를 고치면 세 지형을 다시 함 | 사용자가 승인한 합격 기준 |

- 아침의 로그 경로 이전과 날끝 설명 정정은 `9eb5add`, 카메라로 잡기는 `0daec3b`로 커밋했습니다(2026-12-25). v1 후보 코드는 `0daec3b`이고, 실기에서 F7-1, F7-3을 먼저 통과해야 합니다.
- `flatten-v2`를 `12719fa`에서 만들었습니다(사용자 지시). 목표 높이와 영역을 지정해 펴고 크레이터를 보수하는 v2 개발용이며, 작업 폴더는 `cobot2_ws/C_1_flatten_v2`입니다. 목적은 그 브랜치의 `docs/branches/flatten-v2.md`에 있습니다.
- 함께 옮길 항목: design.md 다섯 곳과 이 절을 한 묶음으로 옮깁니다. F11-2의 `find:=true` 문장은 카메라로 잡기 커밋이 있어야 실행할 수 있습니다.
- 검증 근거: 문서만 바꿨습니다. `flatten_node.py`에서 `each` 기본값이 `true`(쓸 때마다 y를 묻고 다른 키는 끝냄)이고 `false`면 묻지 않음을 확인했습니다. 그래서 v1 실행 명령에는 `-p each:=false`를 넣습니다.
- 남은 일: 2026-12-26 F11-2 실기. 결과를 이 문서와 design.md에 적은 뒤 v1 태그를 붙입니다.

## 주요 값

| 파라미터 | 값 | 상태 |
| --- | --- | --- |
| 인도 크기 (`site`) | 304.79×80.21 mm. 이전에는 고정 사각형 `UPPER` X 355~659, Y 115~194 | 1차 작업맵 도면. `config/site.json` |
| 인도 위치 (`bed`) | `find_bed` 결과 json. 없으면 1차 배치값 | 작업대를 옮기면 다시 측정 |
| `area` | `upper` | `lower`는 20:47에 카메라로 측정: 가운데 (509.6, -116.1), 1.1° |
| `handeye` | `T_gripper2camera.npy` sha256 `a6cd7802…` (`jhk` `a90600d`, `CHAN` `8df90fa`에서 같음) | 카메라를 다시 단 뒤 고친 값. 이전 파일은 바닥이 약 1° 기울어 나옴 |
| `tcp` | 비움 (로봇에서 읽음). 직접 넣을 때는 플랜지 + 228 mm 자세 | `GripperDA_v1` 기준. 실제 로봇과 비교 확인(조회만) |
| `robot` | `/dsr01/dsr_controller2` | 자세 조회 서비스의 앞부분. 시험에서는 `/f4_4`를 써서 실제 로봇과 겹치지 않게 함 |
| `gripper.LENGTH` | 228.0 mm | 팀 기준. 카메라 보정 행렬도 이 길이 기준 |
| `gripper.BLADE` (이전 `drop`) | 기본값 없음 → 47.3 mm | 1차 V5 스크래퍼(플랜지에서 날끝 275.3 mm). 스크래퍼나 쥐는 자리가 바뀌면 다시 재야 함 |
| `gripper.CAMERA_HIGH` | 없음 → 9.7 mm | 카메라 높이 - 로봇 높이. 세 가지로 구한 8.7, 9.8, 10.7의 평균. 카메라 보정이 바뀌면 다시 구해야 함 |
| `stroke_node.PICK` | (573.87, -222.85, 55.92, 171.80, 179.02, 82.32) | 1차 스크래퍼 받침. Z만 3.92 + 52 mm. 받침을 옮기면 바꿔야 함 |
| `stroke_node.HELD` | 19.6 mm ± 2 | 스크래퍼를 쥐었을 때의 폭. 다르면 들어 올리지 않음 |
| `stroke_node.TRAVEL` | 182 mm | 이보다 낮으면 옆으로 움직이지 않음. 1차 130 + 52 mm. 먼 쪽 끝은 `top`이 낮춤 |
| `stroke_node.REACH`, `AIR` | 757, 5 mm | 어깨에서 손목까지의 상한(다 편 팔 779)과, 공중에서 지나가기만 하는 자리의 도착 허용 거리. 먼 쪽에서 옆으로 움직이는 높이는 `top`이 `REACH`로 계산 |
| `stroke_node.UP`, `NEAR` | 45 mm(코드에 숫자로 있던 값과 같음), 없음 → 3 mm | 내리기 전에 멈추는 날끝 높이(카메라 높이), 빠르게 내리기를 멈추는 자갈 위 거리. 카메라 높이 보정의 흔들림(세 값 8.7~10.7 mm)과 지도 오차 약 1 mm에 여유를 둔 값 |
| `lower_node`의 `WALL`, `STUD`, `DEEP` | 30.3, 35.0, 5.0 mm | 벽 블록 윗면, 돌기 윗면(카메라 높이), 내리는 깊이. 벽 높이는 1~2 mm 틀릴 수 있음 |
| `lower_node`의 `TOUCH`, `BESIDE` | 5 N, 5 mm/s | 닿은 것으로 보는 힘, 벽 옆을 지나며 내리는 속도. 공중에서 내릴 때 힘 변화는 실제 쓸기 4번에서 최대 1.8 N. `TOUCH`는 2026-12-25부터 `camera_pick.py`에 있음(값 같음) |
| `lower_node`의 `OFF`, `FAR`, `LIMIT` | (1.4, 1.4) mm와 0.5°, 5 mm, 1 mm | 일부러 틀리게 시작하는 양, 이보다 많이 옮겨야 하면 다시 물음, 합격 기준 |
| `lower_node.SPOTS` | 여섯 자리의 날 각도, 다가갈 벽, 간격 | 각도 180은 카메라가 먼 쪽을, 90은 +Y 쪽을, 0은 로봇 쪽을 봄 |
| `lower_test`의 `spots`, `out` | 1~6번 모두, `~/c1_logs/lower_test` | 나머지는 `one_stroke`(`pick`, `robot`, `gripper`), `measure_gap`(`image`, `info`, `area`, `bed`, `handeye`)과 같음 |
| `grasp.SEEN` | 없음 → (-0.1, 0.8 mm, 1.5°) | 잘 잡힌 자리를 바로 위에서 찍었을 때 나오는 어긋남(공구 x, y, 각도). 사진 한 장으로 구한 임시값. 카메라 보정(`handeye`), `CAMERA_HIGH`, `pick`의 기울기가 바뀌면 다시 구함 |
| `grasp.REACH`, `BAND`, `LOOSE`, `TURN`, `APART` | 20 mm, ±4 mm, 4.5 mm, 10°, 6 mm | 찾는 거리, 윗면 높이 폭, 크기 허용차, 각도 한도, 두 번 찾은 자리와 깊이·색 자리의 허용차 |
| `grasp.FEW`, `ROUGH`, `EDGE`, `ENOUGH`, `SPREAD` | 한 변 40개 중 12개, 1.0 화소, 3%, 60%, 1.0 | 모서리를 믿을 수 있는지 판단하는 값 |
| `flatten`의 `find`, `camera_pick.TRIES` | `false`, 3번 | `true`면 카메라로 찾아 잡음(2026-12-25). 실제 로봇에서 F7-1, F7-3을 통과하면 `true`로 바꿈. 찾지 못하면 `TRIES`번까지 다시 찍음(팀 노션 03-11, `pick_test`도 같음) |
| `pick_test`, `find_scraper`의 `depth`, `frames`, `out` | `/camera/aligned_depth_to_color/image_raw`, 10장, `~/c1_logs/pick_test`(`find_scraper`) | 나머지는 `one_stroke`(`pick`, `robot`, `gripper`), `measure_gap`(`image`, `info`, `handeye`)과 같음 |
| `stroke_node.FORCE` | 20 → 30 N | 힘이 이만큼 넘게 변하면 정지. 1차 한계와 같은 값(2026-12-24 사용자 결정). 1차 쓸기 74번의 최대 18.6 N. `test_stroke_node.py`의 F5-3도 21 → 31 N으로 함께 옮김 |
| `stroke_node.CLEAR`, `LOWEST`, `PUSH` | 벽과 5 mm, 날끝 17 mm 이상(카메라 높이), 15 mL 이하 | 어긋나면 움직이기 전에 중단 |
| `sweep`의 속도 | 내리기 2 → `FAST` 20 다음 `SLOW` 2, 쓸기 10, 올리기 50 mm/s | 쓸기 10은 힘 한계와 `dig`를 구한 1차 실기의 속도. 1차 마지막 설정은 30(`prec_drag_vel`, 2026-12-18 사용자 결정). 30으로 올리면 두 값을 다시 확인해야 함 |
| `one_stroke`의 `act`, `robot`, `gripper`, `out` | 비움, `/dsr01/dsr_controller2`, `/onrobot`, `~/c1_logs/one_stroke` | 나머지 파라미터는 `height_map`과 같음 |
| `one_stroke`의 `way` | 비움. `length` 0~20°, `diagonal` 20~70°, `width` 70~90° | `act`를 주면 쓰지 않음 |
| `walkway.WALL`, `TOP`, `REACH` | 7.9, 33.0, 7.0 mm | 돌기 중심에서 안쪽 벽면까지, 돌기 윗면의 카메라 높이, 저장된 자리가 틀릴 수 있는 거리. F8-4에서 간격이 한쪽으로 치우치면 `WALL`부터 확인 |
| `blade.START`, `HELD` | (0, -2.5, 37.6) mm, 8 mm와 20도 | 쥔 날끝을 찾기 시작하는 자리와 허용 범위. 스크래퍼가 바뀌면 `EDGE`, `HALF`와 함께 바꿔야 함 |
| `measure_gap`의 `image`, `info`, `frames`, `plan`, `out` | `/camera/color/image_raw`, `/camera/color/camera_info`, 5장, 비움, `~/c1_logs/measure_gap` | 무선으로 연결된 PC에서는 `image`에 `/camera/color/image_raw/compressed`를 줌(원본은 초당 약 80 MB). 나머지(`area`, `bed`, `site`, `handeye`, `robot`)는 `height_map`과 같음 |
| `stroke_node.MOVED` | 1.5 mm | 실제 영상에서 확인한 오차가 최대 1.5 mm |
| `margin` | 벽에서 3 mm | 임시 |
| `register`의 `tol` | 5 mm | 임시. 측정 차이는 위쪽 3.1, 아래쪽 3.5 mm |
| `cell` | 2 mm | 임시 |
| `Params.dig` (`sand_sim.py`) | 0 → 1.5 → 2.9 mm | 1.5는 1차 실기 6번, 2.9는 2026-12-24 실제 쓸기 4번에 맞춤. 계획의 날 높이도 이만큼 올라가므로 `one_stroke`의 첫 계획은 전보다 1.4 mm 높음. `run`에서는 시작값일 뿐이고 쓸 때마다 다시 맞춤 |
| `Params.moving`, `Params.shift` | 없음 → 14°, 2.5 mm | 같은 실제 쓸기 4번에 맞춤. 쓰는 동안 다시 맞추지 않음 |
| `Params.repose` | 32° | 멈춰 있는 자갈에만 씀. 재지 않음. 실제 더미가 31~33°까지 버티는 것만 확인 |
| `Params.rim` | 16 mm | 벽돌 한 줄 |
| `plan`의 `push_max` | 30 → 15 mL | 1차 로봇이 실제로 민 최대량(계산 15.1 mL). 30 mL에서는 더미가 판 높이 31 mm를 넘음 |
| `evaluate.py`의 `WALLS` | BASE 29.1, 30.8, 29.9, 30.4 mm (로봇 쪽, 먼 쪽, v 작은 쪽, v 큰 쪽). 이전 표기는 자갈 평균 + 6.6, 8.3, 7.4, 7.9로 같은 값 | 2026-12-23 위·아래 인도에서 잰 값 중 낮은 쪽 |
| `evaluate.py`의 자갈 높이 | `TARGET` 14 mm 고정 → `--height` 19~27 mm에서 지형마다 무작위 | 자갈 높이를 고정하지 않음. 강화학습 지형도 같은 범위로 바꿔야 함 |
| `evaluate.py`의 `--dig`, `--repose`, `--rescan`, `NOISE` | 0.5~2.5 mm, 26~38°, 다시 찍기, 0.3 mm | 계획이 모르는 실제 자갈 성질과 지도 잡음 |
| `z_max` | BASE 45 mm | 임시, 실측 필요 |
| `min_known` | 0.8 | 임시, 실측 필요 |
| `topic` | `/camera/depth/color/points` | 이름 확인, 데이터 미수신. 실측은 압축 깊이 영상으로 함 |

## 함께 옮길 항목

- `sand_torch.py`는 `sand_sim.py`의 상수와 `Params`를 씁니다. 한쪽의 계산을 고치면 다른 쪽도 고치고 F12-2로 확인합니다. PyTorch가 필요하지만 로봇 코드에는 필요 없어 `package.xml`에 넣지 않았습니다. PyTorch가 없으면 F12-2와 F14는 건너뜁니다.
- `ppo.py`는 `learn.py`(`RANGE`, `HEIGHT`, `ROUGH`, `left`, `logger`), `sand_torch.py`, `planner.py`, `evaluate.py`의 `WALLS`와 `NOISE`를 씁니다. 함께 옮깁니다. 한도 17 mm와 15 mL는 `stroke_node.py`의 `LOWEST`, `PUSH`와 같은 값으로 따로 적었으므로(ROS 없이 돌리기 위함) 한쪽을 바꾸면 다른 쪽도 바꿉니다.
- 실행 로그는 모두 `flatten-log` 브랜치의 `flatten_log/`에 있습니다. 문서의 `log/<폴더>`는 그곳의 같은 이름 폴더입니다. 일부러 뺀 것(`laptop_check_20261224_0945` 등)은 그 브랜치의 `docs/branches/flatten-log.md`에 적었습니다.
- 카메라 보정 행렬은 복사하지 않았습니다. `CHAN` 또는 `jhk`의 `T_gripper2camera.npy` 경로를 `handeye`로 지정합니다. TCP 228 mm 기준이며 컬러 카메라 좌표계로 간주했습니다.
- `gripper.py`는 `height_map.py`의 `posx_to_matrix`와 `site.py`의 `Area`를 씁니다. 함께 옮깁니다. 노드는 `dsr_msgs2`가 있어야 자세를 읽습니다.
- `stroke_node.py`는 이 패키지의 모든 파일과 `dsr_msgs2`, `onrobot_rg_msgs`를 씁니다. 그리퍼는 `/onrobot/sendCommand` 서비스와 `/onrobot_joint_states` 토픽으로 움직이고 읽습니다. 쥐는 힘 설정은 바꾸지 않습니다.
- `gap_node.py`는 `blade.py`, `walkway.py`, `gripper.py`, `site.py`와 `height_map_node.py`의 `log`, `read_pose`를 씁니다. `blade.py`는 `walkway.py`와 `gripper.py`를 씁니다. OpenCV가 필요합니다.
- `lower_node.py`는 `stroke_node.py`, `gap_node.py`, `blade.py`, `walkway.py`, `gripper.py`를 씁니다. `gap_node.py`의 반환값과 `stroke_node.py`의 `move`, `sweep` 인자가 바뀌었으므로 다섯 파일을 함께 옮깁니다. `test_lower_node.py`는 `test/world.py`와 `test/scene.py`를 씁니다.
- `camera_pick.py`(2026-12-25)는 `grasp.py`, `stroke_node.py`, `gap_node.py`(`picture`, `STILL`), `height_map.py`(`posx_to_matrix`), `height_map_node.py`(`log`, `read_pose`)를 씁니다. `pick_node.py`는 `camera_pick.py`와 `lower_node.py`(`answer`, `agree`)를, `lower_node.py`는 `camera_pick.py`의 `TOUCH`를, `flatten_node.py`는 `camera_pick.py`의 `CameraPick`을 씁니다. 함께 옮깁니다. 시험은 `test/dock_scene.py`, `test/world.py`를 쓰고, `test_camera_pick.py`는 `test_flatten_node.py`, `test_pick_node.py`, `test_grasp.py`도 씁니다.
- `test_gap.py`와 `test_gap_node.py`는 `test/scene.py`를 씁니다.
- `test_stroke_node.py`는 `test/world.py`와 `test_height_map.py`의 `PKG`를 씁니다.
- `config/bed_lower.json`은 이 자리에만 맞습니다. 다른 PC로 옮길 때는 함께 옮기고, 인도를 옮겼으면 새로 잰 값으로 바꿉니다.
- `bed` 입력은 `jhk`의 `paving_vision/bed.py` `find_bed` 결과(x0, x1, y0, y1, yaw)와 같은 이름을 씁니다. 그 이름이 바뀌면 `site.register`도 고칩니다.

## 남은 일

- **실제 로봇에서 F8-4, F8-6, F8-7.** 로봇 PC에서 `lower_test`를 [순서](../parts/flatten/lower-test.md#실제-로봇에서-실행하기)대로 실행. 여섯 자리의 간격과 날끝 높이를 함께 확인. 가까이서 찍은 사진에서 날끝이 2.2 mm 낮게 보인 것이 인도 높이에서도 나는지 이 시험에서 가려짐
- **실제 로봇에서 F7-1, F7-3.** [순서](../parts/flatten/pick-test.md#실제-로봇에서-실행하기)대로 바로 위에서 10번 찍어 `grasp.SEEN`을 확인한 뒤 잡음. 통과하면 `flatten`의 `find` 기본값을 `true`로 바꿈(2026-12-25에 `find:=true`로 연결, [아래 절](#2026-12-25--쓸기에서-카메라로-스크래퍼-잡기-find)). `one_stroke`와 `lower_test`는 아직 정해진 자리에서 잡음
- **통과한 뒤 쓸기에 연결.** `sweep`에 네 가지를 함께 넣음: 내리기 직전에 재고 옮기기, 날의 기울기 보정(2° 기울면 1 mm 간격이 0.3~0.6 mm로 줄어듦), 카메라가 가까운 벽을 보게 쥐기, 벽 옆에서는 20 → 5 mm/s로 내리기
- **`stroke_node.CLEAR` 5 → 1 mm (사용자 결정, 아직 바꾸지 않음).** 날을 내리기 직전에 카메라로 간격을 재고 옮기는 기능을 넣고 [F8-4, F8-6](../parts/flatten/design.md#시험)을 통과한 뒤 바꿈. 지금 바꾸면 옆 방향 오차 2~3 mm 때문에 날이 벽에 닿을 수 있음
- **자갈 높이는 나중에 정함(사용자 결정, 지금은 평탄화만).** 정할 때 참고: 지금 양을 그대로 펴면 22.5 mm이고 블록이 벽보다 약 8 mm 높아짐. 벽과 같은 높이는 자갈이 돌기보다 낮아야 해서 불가능. 돌기 위 3 mm(19 mm)로 낮추면 약 5 mm 높고 자갈 약 85 mL를 덜어내야 함. 알갱이가 3~7 mm라 얇게 고르기 어려울 수 있음
- 정한 높이가 24 mm와 다르면 `jhk`의 `paving_task`도 함께 바꿔야 함(담당 팀원 작업): `robots.py:11` `GRAVEL = 24.0`, `sequence.py:14` `RELEASE = 32.5`, `sequence.py:15` `TOP = 39.0`, `node.py:274` `floor_z` 24.0
- **실제 로봇에서 `one_stroke` 실행(F5-9).** 사용자가 [실행 순서](../parts/flatten/one-stroke.md#실제-로봇에서-실행하기-f5-9)대로 진행. 로봇과 카메라가 연결된 PC에 이 패키지가 있어야 함
- 날을 벽 윗면에 대어 카메라 높이와 로봇 높이의 차이(지금 9.7 ± 1 mm) 측정. 옆 방향 2~3 mm 차이가 카메라 오차인지 물건이 옮겨진 것인지 확인
- **옆 방향 차이 2~3 mm를 줄여야 전체 평탄화가 가능함.** 같은 지형 12개를 시뮬레이션하면 벽과 1 mm는 11개, 3 mm는 3개, 5 mm는 0개 합격(2026-12-23 기준). 새 기준으로 지형 24개를 돌린 결과는 1 mm 24개, 2 mm 24개, 3 mm 12개, 5 mm 1개. 날을 내리기 직전에 간격을 재서 없앰([크리티컬 포인트](../parts/flatten/design.md#크리티컬-포인트))
- 여러 번 쓰는 로봇 코드(`flatten`)로 실제 인도를 1.5 mm까지 펴는 것 확인(2026-12-25 기준 변경. 21:14 실기 지도로는 13번째에서 멈춤)
- 기준(최대 1.5 mm, 2026-12-25)을 실물에서 지키는지 확인. 1차 실기 6번은 최대 1.11~3.14 mm로 두 번만 1.5 mm 안. 지도 기울기 1.44 mm가 카메라 오차인지 벽 양 끝에 날을 대어 확인해야 함
- 벽 옆 6 mm 안에 남는 좁은 둔덕 처리. 지금 합격 기준은 이것을 놓침([한계](../parts/flatten/sand-sim.md#결과))
- 알갱이 요철을 넣은 시험, 강화학습과 규칙 방식 비교. 이 PC에는 PyTorch 2.14.0이 있고 GPU는 없음
- F12-3(88 / 100)은 고치지 않았음. 거친 지형에서 쓸 것이 없다고 멈추는 경우가 100개 중 2개. 신경망으로 고를 때는 멈추지 않음(`plan`의 `judge`)
- GPU에서 `sand_torch.py`의 결과(F12-2의 `cuda`)와 속도 확인. 코드를 만든 PC에는 GPU가 없어 하지 못함
- PPO 학습 실행과 F14-6([순서](../parts/flatten/learning.md#실행-순서)). 사용자 지시가 있을 때 함. 팀 노션 03의 6단계는 모의 담금질과 PPO의 비교로 적혀 있음
- 날 두께와 판 높이 실측 (현재 두께 5 mm로 가정, 1차 판 높이는 날끝 위 31 mm)
- 경계 자동 찾기. 대략적인 자리(7 mm 안)를 주면 `walkway.find`가 찾음. `one_stroke`에는 아직 연결하지 않아 손으로 읽은 모서리(`bed`)를 씀. `find_bed`는 새 보정 행렬에서 실패

03-3 재측정, 03-4 보충·제거량, 03-2 쓸기 선택.

`ws_cobot2/build`, `install`, `log`는 이 노트북에서 만든 빌드 결과이며 Git에 올리지 않습니다. 다른 PC에서는 다시 빌드합니다.


## 2026-12-25 · 로컬 작업 경로 이전

브랜치 `flatten` · 기준 커밋 `8cecc419d565`

공용 측정 폴더 이전. 출력 기본 경로만 변경했다. 설치한 노드와 함께 맞춰야 한다. 기존 작업을 유지했다. 로컬 경로이며 팀원 PC에서는 각자의 루트에 맞춘다.

| 파일 | 줄 | 변경 전 | 변경 후 |
| --- | ---: | --- | --- |
| `ws_cobot2/src/paving_flatten/paving_flatten/gap_node.py` | 48 | <code>self.out = out or os.path.join(os.path.expanduser(p("out", "~/c1_logs/measure_gap")), datetime.now().strftime("%Y%m%d_%H%M%S_%f"))</code> | <code>self.out = out or os.path.join(os.path.expanduser(p("out", "~/workspace/00_프로젝트/03_도구와_자료/로봇_실습/c1_logs/measure_gap")), datetime.now().strftime("%Y%m%d_%H%M%S_%f"))</code> |
| `ws_cobot2/src/paving_flatten/paving_flatten/height_map_node.py` | 92 | <code>self.out = out or os.path.join(os.path.expanduser(p("out", "~/c1_logs/height_map")),</code> | <code>self.out = out or os.path.join(os.path.expanduser(p("out", "~/workspace/00_프로젝트/03_도구와_자료/로봇_실습/c1_logs/height_map")),</code> |
| `ws_cobot2/src/paving_flatten/paving_flatten/pick_node.py` | 38 | <code>self.out = out or os.path.join(os.path.expanduser(p("out", "~/c1_logs/find_scraper")), datetime.now().strftime("%Y%m%d_%H%M%S_%f"))</code> | <code>self.out = out or os.path.join(os.path.expanduser(p("out", "~/workspace/00_프로젝트/03_도구와_자료/로봇_실습/c1_logs/find_scraper")), datetime.now().strftime("%Y%m%d_%H%M%S_%f"))</code> |
| `ws_cobot2/src/paving_flatten/paving_flatten/stroke_node.py` | 85 | <code>self.out = os.path.join(os.path.expanduser(self.declare_parameter("out", f"~/c1_logs/{name}").value),</code> | <code>self.out = os.path.join(os.path.expanduser(self.declare_parameter("out", f"~/workspace/00_프로젝트/03_도구와_자료/로봇_실습/c1_logs/{name}").value),</code> |

셸 환경과 ROS 패키지 위치, Git 작업 트리 연결을 확인했다. 실제 로봇 동작은 검증하지 않았다. 검증 기록은 `~/workspace/00_프로젝트/.정리기록/20261225_원본이전/ros-final.log`와 `robot.log`에 있다.

## 2026-12-25 · 쓸기에서 카메라로 스크래퍼 잡기 (`find`)

브랜치 `flatten` · 기준 커밋 `8cecc41`. 작업하는 동안 다른 세션이 `12719fa`(합격 기준 1.5 mm)를 커밋함 · 이 절의 변경은 `0daec3b`로 커밋함(2026-12-25)

`flatten`이 받침의 스크래퍼를 카메라로 찾아 잡게 했습니다(2026-12-25 사용자 요청 "카메라로 잡도록 바꾸랠"). **켜려면 `-p find:=true`를 줍니다. 주지 않으면 전처럼 정해진 자리 `pick`에서 잡습니다.** 실제 로봇에서 F7-1과 F7-3을 통과하면 기본값을 `true`로 바꿉니다. 실제 로봇은 움직이지 않았습니다.

| 파일·위치 | 이전 | 현재 | 이유 |
| --- | --- | --- | --- |
| 새 파일 `paving_flatten/camera_pick.py` | 없음 | `FindScraper`(찍고 찾기), `CameraPick(OneStroke)`의 `search`(못 찾으면 `TRIES` 3번까지 찍음), `above`(바로 위 182 mm로 가서 다시 찾음. 못 찾거나 처음과 `grasp.APART` 6 mm 넘게 다르면 RuntimeError), `grab`(곧게 내려가 잡고 3 cm 들어 폭 확인). `FindScraper`, `grab`, `NOT_YET` 45, `LOOSE` 2.0은 `pick_node.py`에서, `TOUCH` 5.0은 `lower_node.py`에서 글자 그대로 옮김. `TRIES`만 새 값 | `flatten_node.py`가 `pick_node.py`를 바로 가져오면 `pick_node → lower_node → flatten_node`로 순환 import가 됨. `TRIES`는 팀 노션 03-11 "3번까지 다시 촬영" |
| `pick_node.py` | `FindScraper`, `look`, `grab`과 바로 위로 가는 코드가 이 파일에 있음. `PickTest(OneStroke)`. 찾지 못하면 한 번 찍고 멈춤 | `camera_pick.py`에서 가져옴. `PickTest(CameraPick)`. **찾지 못하면 3번까지 찍음.** 물음, 순서, 실행 이름 `pick_test`, `find_scraper`는 같음 | 같은 코드를 두 번 두지 않으려고. 다시 찍는 것은 `flatten`과 같은 모듈이라 함께 바뀜 |
| `lower_node.py` 24줄(지움), 16줄(더함) | 24줄에 `TOUCH = 5.0` 정의 | 16줄 `from .camera_pick import TOUCH`. 값은 같음 | 위의 순환 import를 피하려고 |
| `flatten_node.py`의 `Flatten`, `pick`, 새 함수 `hunt`, `approved`, `one`, 파라미터 `find` | `Flatten(OneStroke)`. `pick`은 늘 정해진 자리 | `Flatten(CameraPick)`. `find:=true`면 처음: 찍는 자리에서 깊이로 대략 찾기 → 바로 위 182 mm → 색으로 다시 찾기 → (`each:=true`면 그림을 보여 주고 승인) → 잡기. 다시 쥘 때: 꽂은 자리 바로 위에서만 다시 찾기 → 잡기. 승인하지 않으면 스크래퍼 위 182 mm에 멈춘 채 끝냄. 못 찾으면 정해진 자리에서 대신 잡지 않고 멈춤 | 사용자 요청. 기본값 `false`는 2026-12-25 사용자에게 제안한 설계(실제 로봇 시험을 통과할 때까지 꺼 둠) |
| `flatten_node.py`의 `approved(text, high=True)` | 늘 `check(holding)`. 182 mm 미만이면 멈춤 | 스크래퍼 바로 위의 물음에서만 `high=False`. 승인을 기다리는 동안 1 mm 넘게 옮겨졌는지는 그대로 봄 | 2026-12-24 실기에서 182 mm로 보낸 로봇이 181.15~182.34 mm로 읽혔음(표본 5,489개 중 53%가 182 미만). 그대로 두면 잡기 전에 거짓으로 멈춤 |
| `test/test_grasp.py` F7-1 | 10번 찾은 자리 차이 1 mm 미만 | 0.3 mm 미만 | 홈의 앞뒤 여유가 약 0.6 mm(도면 검사 0.50 통과, 0.65 걸림). 1 mm로는 통과해도 홈에 안 맞을 수 있음 |
| `test/test_pick_node.py`의 `Dock` | 홈 앞뒤 여유 1.0 mm. 세계를 바꿀 수 없음. `look`을 바꿔 끼움 | 0.5 mm. 지형과 로봇 값을 받음. `search`를 바꿔 끼움. F7-7 전체 실행은 앞뒤 1 mm 대신 홈 판정(`got`)을 봄 | 도면 검사와 같은 여유. `test_camera_pick.py`가 같은 세계를 씀 |
| `test/test_flatten_node.py`의 `run` | 시험용 세계는 `Robot`만 | `kind`(세계), `more`(더 줄 파라미터)를 받음. 주지 않으면 같음 | F7-9 |
| 새 파일 `test/test_camera_pick.py` | 없음 | F7-9 7개. `Bench`: 받침과 인도가 다 있는 세계(받침 쪽에서는 손잡이 영상, 인도 쪽에서는 인도 영상). 꽂으면 스크래퍼가 다른 자리에 앉게 할 수 있음 | 아래 결과 |
| [pick-test.md](../parts/flatten/pick-test.md), [design.md](../parts/flatten/design.md) | F7-1 1 mm. F7-8까지. 모듈 1~3은 "쓸기에는 아직 연결하지 않음". 예외처리 "모두 구현 예정". 파일 문단에 "`flatten_node.py`는 아직 없음" | F7-1 0.3 mm, F7-8 앞뒤 0.5 mm, F7-9와 F7-10 추가. 쓸기에서 카메라로 잡기, 실제 로봇에서 켜는 명령. 모듈 1~3과 예외처리(못 찾음, 크게 벗어남)는 구현됨으로. 파일 문단 정정 | 위 변경. 팀 노션 03-6에는 아직 F7-1 1 mm로 적혀 있음 |

### 확인한 것

로그 `cobot2_ws/log/camera_pick_20261225`(이 PC. 아직 `flatten-log`에 올리지 않음). 실제 로봇은 움직이지 않았습니다.

| 확인 | 결과 | 로그 |
| --- | --- | --- |
| 코드 전에 실제 자료로: 12-24 실기의 찍는 자리에서 받침이 보이는지 | 기록 8개 중 찍는 자리에서 시작한 5개 모두 손잡이 가운데가 (813, 590) 화소, 찾는 범위가 x 731~895, y 509~672 화소(화면 1280×720) | `before.log` |
| 같은 실제 사진(바로 위, 12-24 10:34)에 `pick`을 두 가지로 주고 찾기 | 시험에 쓴 `pick`과 코드 기본 `PICK`(0.7 mm, 1.2° 다름)의 잡을 자세 차이 0.03 mm, 0.06°. 높이와 기울기(z, B, C)가 같으면 `pick`의 x, y, A는 잡을 자세를 거의 바꾸지 않음. 찾는 범위의 가운데, 20 mm와 10° 한도, 기록의 "원래 자리에서"는 `pick` 기준 | `near_real.log` |
| F7-1(0.3 mm), F7-2, F7-6 | 20개 통과 | `grasp1.log` |
| F7-9 | 7개 통과 | `camera4.log` (앞의 `camera1~3.log`는 아래 고친 시험의 실패 기록) |
| 시험 전체 | 194개 통과, 8개 건너뜀(이 환경에 PyTorch 없음: `test_ppo.py` 5, `test_sand_torch.py` 3). 시작과 끝의 코드 지문 `fdac091e1799` | `all.log` |
| F7-8(`pick_test`, 두산 가상 로봇) | 다시 하지 않음. `pick_test`는 `camera_pick.py`로 옮긴 같은 코드를 쓰고, 같은 찾기·잡기를 F7-10이 두산 가상 로봇에서 씀 | |
| F7-10, 두산 가상 로봇 | **합격(4차, 14:39~14:52).** 3번 실행에서 잡기 6/6번 홈 안(처음 3번, 다시 쥐기 3번). 홈 가운데에서 가장 크게 벗어난 값은 앞뒤 0.14 mm(한계 0.5), 좌우 0.06 mm, 0.42°(한계 3). 3번 모두 다시 쥘 때 꽂은 자리 바로 위에서만 찍음. 받침 둘레 안에서 182 mm 아래로 옆으로 간 이동 0개. 스크래퍼가 없으면 3번 찍고 이동 명령 0개, 종료 코드 1. 시작과 끝의 코드 지문 `fdac091e1799` | `virtual/run_sh.log`, `virtual/run.log`, `virtual/report.md`, [그림](../parts/flatten/evidence/20261225-camera-pick-virtual.png) |

- F7-10은 네 번째 실행으로 판정했습니다(원본 `virtual/try1~3`). 1차: 시작 자세를 실제 로봇 값과 0.5 mm로 비교해 시작 전에 멈춤(가상 로봇은 같은 관절 각도의 찍는 자리가 3.6 mm 다름) → 시작할 때 읽은 자세와 비교하게 고침. 2차: 다른 세션의 시험과 CPU가 겹쳐 가상 로봇이 준비 이동에 60초 동안 답하지 않음 → 다른 pytest가 끝나기를 기다리고 준비가 실패하면 실행하지 않게 고침. 3차: 잡기 6/6번, 다시 쥐기 3/3번이었으나 판정 스크립트가 같은 폴더에 간격 측정 노드가 남긴 `run.log`를 읽어 다시 쥠을 보지 못하고 불합격으로 판정 → `robot.csv`가 있는 flatten 폴더를 읽게 고침. 세 번 모두 고친 것은 시험 도구이며 패키지 코드는 같음(지문 `fdac091e1799`).
- F7-9를 만들며 고친 시험 두 가지(코드는 바꾸지 않음): 반납 자리를 기울어진 공구 좌표에서 비교해 0.085 mm(5 mm × sin 0.98°) 어긋나 보였음 → BASE 좌표로 비교. "받침 둘레에서 182 mm 아래로 옆으로 가지 않음"을 지나간 모든 점으로 봤더니 아래 기존 동작에 걸림 → 받침 둘레 안에서 오간 이동만 봄.
- **기존 동작(이번에 바꾸지 않음):** 쓸기 시작점이 먼 쪽 끝이면 `stroke_node.go`가 받침 위 182 mm에서 먼 쪽 끝의 낮은 높이(`top`, 예 148.5 mm)까지 곧게 내려가며 옆으로 움직입니다. 시험에서 받침 위(Y -190 아래)를 지나는 동안 179.67 mm까지 낮아졌습니다. 정해진 자리에서 잡던 이전 코드도 `dock(70)` → `sweep`의 `go`로 똑같이 움직입니다. 반납하러 받침으로 올 때도 같습니다.

### 함께 옮길 항목

- `camera_pick.py`는 `grasp.py`, `gap_node.py`(`STILL`, `picture`), `height_map.py`, `height_map_node.py`(`log`, `read_pose`), `stroke_node.py`를 씁니다. `pick_node.py`, `lower_node.py`(`TOUCH`), `flatten_node.py`가 `camera_pick.py`를 씁니다. 네 파일을 함께 옮깁니다.
- `test_camera_pick.py`는 `test_flatten_node.py`, `test_pick_node.py`, `test_grasp.py`, `world.py`, `dock_scene.py`, `scene.py`를 씁니다.
- 위 "로컬 작업 경로 이전" 표의 `pick_node.py` 38줄은 `camera_pick.py` 38줄로 옮겨졌습니다(내용 같음).
- `flatten`의 `held:=true`로 이어서 할 때, 카메라로 잡았으면 `pick`에 그 실행 `run.log`의 "잡을 자세"를 줍니다. 주지 않으면 정해진 자리에 꽂으려 합니다.
- `find:=true`는 압축 영상을 받지 않습니다. `/camera/aligned_depth_to_color/image_raw`가 나와야 합니다.
- F7-10 시험 도구(`run.sh`, `virtual_flatten.py`, `setup_virtual.py`, `virtual.launch.py`, `report.py`)는 저장소 밖 로그 폴더 `virtual/`에 있습니다. `virtual_flatten.py`는 이 패키지의 `test/`를 가져다 씁니다.

### 남은 일

- 실제 로봇에서 F7-1(0.3 mm), F7-3, 그다음 `flatten`을 `find:=true each:=true`로 실행. 통과하면 `find` 기본값을 `true`로 바꿈
- `stroke_node.go`가 받침 위에서 182 mm 아래로 내려가며 옆으로 움직이는 것을 그대로 둘지 결정(위 기존 동작)
- 롤러 충돌 방지(팀 노션 03-10, design.md 안전기능)는 아직 없음
- 잡은 폭 기준 19.6 ± 2 mm와 실제 폭 18.1~18.6 mm(12-24 실기 12번): 하한까지 0.5 mm
- `grasp.SEEN`은 사진 한 장으로 구한 임시값
- 팀 노션 03-6의 F7-1 기준(1 mm)은 팀 문서라 고치지 않음

## 2026-12-27 닿음 판정 힘과 재파지 규칙

| 파일 | 이전 | 현재 | 이유 |
| --- | --- | --- | --- |
| `paving_flatten/camera_pick.py`의 `TOUCH` | 5.0 N | 15.0 N | 12월 26일 정상 잡기에서도 4.6~4.8 N이 나오고 5 N 정지가 반복됨. 센서 오류로 본다는 사용자 결정 (원인은 미확정) |
| `paving_flatten/flatten_node.py`의 `grasp`, `stable_tilt`, `one`, `hunt` | 날이 5° 넘게 돌아간 것이 두 번 확인되면 반납 후 다시 쥠 | 다시 쥐지 않음. 잰 날끝 자리와 각도로 맞추고 벽 간격 검사. 각도가 두 번 불일치하면 쥔 채 정지 | 사용자 결정. 12월 26일에 이 반납이 재파지 힘 정지로 이어짐 |

잡기 하강, 복귀, `lower_test`가 같은 `TOUCH` 값을 씁니다. 함께 옮길 시험은 `test/`의 `test_pick_node.py`, `test_lower_node.py`, `test_flatten_node.py`, `test_camera_pick.py`입니다. 관련 시험 6개 파일 168건 중 167건 통과. 실패한 F7-9는 재파지까지 하강 2회를 기대하던 시험 값이어서 1회로 고쳤고, 해당 파일 14건을 재시험해 모두 통과했습니다. 패키지 빌드와 설치본 대조도 통과했습니다. 기록은 실기 PC의 `c1_logs/precheck/20261227_touch15_no_regrasp/`에 있습니다. 두 변경 모두 실기에서는 아직 확인하지 않았습니다. 관련 시험 6개 파일 168건은 격리 도메인의 모의 로봇에서 통과했습니다(전체 실행 167건 통과 + 기대값 1건 수정 후 `test_camera_pick.py` 14건 재실행). 빌드한 설치본이 소스와 같은 것을 확인했습니다. 근거는 `precheck/20261227_touch15_no_regrasp/`입니다.

### 간격 측정 중 자세 변화 한도

13:57 실기(`flatten/20261227_135708_538047`)에서 스크래퍼를 잡은 뒤 첫 쓸기 전에 "촬영 중 그리퍼 자세가 달라짐"으로 정지했습니다. 사진을 찍는 동안의 검사(`gap_node.STILL` 0.1 mm)는 통과했고, 계산이 끝난 뒤 읽은 자세가 촬영 때와 0.373 mm 달랐습니다. 12월 26~27일 실기 80번에서도 촬영 뒤 최대 0.461 mm 변했습니다. 원인은 확인하지 않았습니다.

| 파일 | 이전 | 현재 |
| --- | --- | --- |
| `paving_flatten/flatten_node.py`의 `grasp` | 측정 전후 0.1 mm, 0.1° | `DRIFT` 1.0 mm, 0.5° |

`gap_node.STILL`은 그대로입니다. `test_flatten_node.py` 31건 통과. 실기에서는 아직 확인하지 않았습니다. 기록은 `precheck/20261227_settling_limit/`에 있습니다.

### 첫 쓸기의 추가 파임

14:09 실기(`flatten/20261227_140918_961474`)의 첫 쓸기에서 자갈이 날끝 계획보다 3.24 mm 더 파이고 최대 차이가 6.26 → 11.42 mm로 커졌습니다. 그리퍼는 명령한 높이로 갔습니다. `31e87ff`에서 추가 파임(`dig`)의 시작값이 0이 되어 날을 그만큼 낮게 보낸 것이 원인입니다. 학습은 2.9 mm에서 시작합니다.

| 파일 | 이전 | 현재 |
| --- | --- | --- |
| `paving_flatten/flatten_node.py`의 `loop` | `dig` 0에서 시작 | 학습과 같은 `sand_sim.Params.dig` 2.9 mm에서 시작 (2026-12-27 사용자 결정). 첫 측정 뒤 잰 값의 평균을 쓰는 것과 상한 3.8 mm는 그대로 |

실기에서는 아직 확인하지 않았습니다. 기록은 `precheck/20261227_dig_training_start/`에 있습니다.

### 날 각도 검사 제거

팔이 멈춰 있는데도 사진마다 읽은 날 기울기가 크게 흔들려 실기가 두 번 끊겼습니다.

- 14:12 (`flatten/20261227_140918_961474`): 약 +8°와 -8°로 갈림. 위에서 본 날은 앞뒤 어느 쪽으로 기울어도 윤곽이 비슷합니다.
- 14:41 (`flatten/20261227_143822_567668`, `max_strokes` 3): -2.9~-15.6°로 흩어짐. `dig` 2.9 시작으로 두 번 쓴 뒤였고, 추가 파임은 2.28, 3.00 mm로 쟀습니다. 평균 차이 2.50 → 1.39 → 0.89 mm, 최대 차이 6.64 → 5.90 → 5.82 mm.

기울기는 쓸기 높이에 쓰지 않고 벽 간격과 날끝 맞추기에만 씁니다. 벽에 닿지 않을 만큼만 알면 되므로 정확히 맞히려 하지 않습니다.

| `paving_flatten/flatten_node.py` | 이전 | 현재 (2026-12-27 사용자 결정) |
| --- | --- | --- |
| `grasp` | 사진 80%가 1.5° 안으로 맞아야 함. 아니면 재촬영하고, 또 안 맞으면 쥔 채 정지 | 한 번 찍어 가운데 사진의 날끝을 씀. 각도 검사와 재촬영 없음 |
| `sweep`의 벽 간격 | 고른 날끝 하나로 계산 | 사진들 중 가장 좁은 값(`tips`). 옮겨도 1 mm보다 좁으면 그 쓸기를 건너뜀 |
| `sweep`의 자리 맞추기 | 0.5 mm 안으로 맞을 때까지 최대 5번 | 한 번 옮긴 뒤에는 `LOOSE` 2.0 mm 안이고 벽 간격이 1 mm 이상이면 끝. 12월 26일에 5번 옮겨도 맞지 않은 쓸기가 4번 있었음 |
| 벽이나 날을 찾지 못함 | 두 번 찍고 쥔 채 정지. 갓 잡은 뒤 벽만 못 찾으면 다른 쓸기 | 다른 쓸기를 고름. 네 개 모두 안 되면 반납하고 VIEW로 돌아가 끝남 |

촬영 전후로 팔이 움직였거나, 그리퍼 폭이 스크래퍼 폭이 아니거나, 힘 한도 초과, 도착 실패, 그리퍼 무응답이면 그대로 그 자리에 정지합니다. 실기에서는 아직 확인하지 않았습니다. 기록은 `precheck/20261227_no_angle_check/`에 있습니다.

### 사진별 벽 간격 검증

`codex/flatten-tolerance`는 `flatten`의 `93d9fc8`에서 분기했습니다. 앞서 수정한 12개 파일을 `f84d237`에 그대로 보존한 뒤 F15-14를 추가했습니다. 현장에서 개별 각도를 판독할 필요가 없도록 날끝과 벽 사이의 간격으로 쓸기를 판단합니다. 기울기 추정은 날의 형상을 계산할 때 계속 사용합니다.

| 항목 | 이전 동작 | 변경과 확인 기준 |
| --- | --- | --- |
| `gap_node.py`, `flatten_node.py` | 대표 사진의 벽 하나에 모든 날끝을 대조 | 사진마다 같은 장에서 찾은 날끝과 벽을 한 쌍으로 사용. 시작점과 끝점의 네 벽 간격 중 하나라도 1 mm 미만이면 그 자리에서는 내리지 않음. 보정 목표 2 mm, 벽을 피하는 이동까지 합쳐 계획 대비 최대 5 mm. 대표 그림도 선택한 사진에 그림 |
| `Flatten.grasp` | 촬영 중 움직임과 로봇 자세 조회 실패도 다음 쓸기로 넘어갈 수 있음 | 두 경우 모두 동작 중단. 사진이나 벽, 날을 얻지 못한 경우에는 자세와 그리퍼 폭을 확인한 후 다른 후보를 시도 |
| `Flatten.sweep` | 마지막에 이동을 생략해도 다음 보정 목표로 파임 계산 | 실제로 명령한 두 끝점과 마지막 대표 날끝으로 XY 경로 추정. 이 경로와 전후 높이 지도로 추가 파임을 계산. 실제 접촉 위치를 직접 측정한 값은 아님 |
| `Flatten.run` | 계획 전용 모드에 `held:=true`를 함께 주면 반납 경로 진입 가능 | `go:=false`와 `held:=true` 조합은 시작 전에 거절. 모의 로봇과 그리퍼 동작 명령 0건 |

**검증 결과** · 패키지 빌드와 소스·설치본 대조 완료. 설치본으로 `test_flatten_node.py` 35건, `test_camera_pick.py` 14건, `test_gap.py`·`test_gap_node.py`·`test_gripper.py` 합계 60건을 통과했습니다. 힘 기준과 모델 가중치는 이번 수정에서 바꾸지 않았습니다. [세부 결과와 한계](../parts/flatten/verification.md#2026-12-27-사진별-벽-간격과-파임-경로)

## 2026-12-26 실기와 변경 기록

기준 `459b046` → 구현·시험 `31e87ff`. 목표는 lower 구역의 스크래퍼 평탄화입니다. **v1 확정은 보류합니다.** 실기 도중 코드가 바뀌었고 최종 재파지 판정은 아직 실기에서 확인하지 않았습니다.

### 준비와 현장 조건

- 기존 작업 폴더에 미커밋 변경 3개가 있어 첫 점검을 중단하고 그대로 보존했습니다. 같은 커밋을 `flatten_v1`에 별도 복제했습니다. ROS 도메인 10에서 `ws_cobot2`의 `paving_flatten`만 빌드하고 설치 경로와 PyTorch를 확인했습니다. 이전 작업 폴더를 가리키는 `real_ppo/env.sh`는 쓰지 않았습니다.
- 함께 준비할 입력은 `real_ppo/ppo_best.pt` (`ce585aa6a350c0a8`), `real_ppo/bed_final4.json` (`690a39b6a5fa9df2`), `T_gripper2camera.npy` (`a6cd780222106d78`)입니다. 괄호는 SHA-256 앞 16자리입니다. 저장소의 `bed_lower.json`과 현장 위치가 다릅니다.
- TCP `GripperDA_v1` 228 mm, 자동 대기, 작업자가 확인한 속도 비율 100%. 작업자가 로봇과 그리퍼를 조작했습니다. 롤러 충돌은 프로그램이 검사하지 않습니다. `pick`과 `view`는 [잡기 문서](../parts/flatten/pick-test.md#실제-로봇에서-실행하기)의 값, `blade_side`는 [−0.3, −2.5] mm입니다.
- 최초 VIEW 오차 최대 0.002°, 확인된 칸 100%, 벽 위치 차이 [−0.461, −0.257, +0.205] mm. 첫 지도 최대 편차 12.91 mm, 별도 계획 촬영 12.89 mm, 쓸기 후 예상 12.60 mm. `go` 없이 계획 생성까지 확인했습니다.
- 오후에 벽 위치 차이가 3회 연속 한도를 넘어 `one_stroke/20261226_145751_657556`에서 중심 X +0.19 mm, Y +1.31 mm, 회전 −0.40°로 보정했습니다. 작업자가 그림을 확인한 뒤 이 실험에만 `bed_found.json`을 썼습니다. 원본은 유지했습니다. 15시 02~03분 세 번은 다른 기능에서 쓰던 옆보기 자세여서 쓸기 전에 중단했습니다. 다른 제어 중지와 VIEW 복귀 후 시작했습니다.

### 달라진 동작

경로는 `ws_cobot2/src/paving_flatten/paving_flatten/` 기준입니다. 함께 옮길 시험은 같은 패키지의 `test/`에 있습니다.

| 파일 | 이전 | 이번 변경과 근거 |
| --- | --- | --- |
| `grasp.py` | 깊이와 색 영상에 같은 치수 적용, 한 장 기준 `SEEN=(-0.1, 0.8, 1.5)` | 깊이 23.6 × 30.0 mm 유지, 색 경계 22.9 × 29.0 mm. 정위치 10회로 `SEEN=(-0.303, 0.972, 3.193)` 보정. [F7-1 결과](../parts/flatten/pick-test.md#2026-12-26-실기) |
| `pick_node.py`, `camera_pick.py`, `stroke_node.py` | 기본 단계별 질문, 마지막 45 mm 하강 10 mm/s | 모드 생략 시 이동 없이 종료. 접근·잡기·공중 진단·점검 후 복귀 분리. 출발 자세 저장, 중단 시 정지 요청 우선. 잡기 하강 5~10 mm/s 선택. 깊이 진단은 목표 Z에 적용하지 않음 |
| `flatten_node.py` | 최대 15회 고정 | `max_strokes` 1~15, 기본 15. 카메라 잡기와 재파지에 `descent_speed` 적용, 기본 10.0 mm/s. 실기는 5.0 mm/s. 기본 `find=false`, `each=true` 유지 |
| `walkway.py` | 배율 오차가 있어도 도면 중심에서 돌기 탐색 | 직전 단계의 배율로 영상 탐색 중심만 보정. 도면과 보여야 할 돌기 수 유지, 이웃 돌기와 탐색 범위가 겹치면 거절. F8-1 저장 사진에서 기존 성공 14/14 유지, 중단 자료 0/10 → 10/10 |
| `choose.py`, `flatten_node.py` | 3.2 mm 가상 관측 3회, 하한 2.5 mm, 원래의 틈 포함 | F15-11 초기 0 mm, 전후 지도에서 실제로 낮아진 칸만 반영, 상한 3.8 mm 유지 |
| `gap_node.py`, `flatten_node.py` | 대표 사진 한 장에서 5° 초과 시 재파지 | F15-12 촬영 묶음의 일관성 확인 후 같은 자세에서 재촬영. 두 번 일치할 때만 회전으로 재파지. [판정과 한계](../parts/flatten/design.md#2026-12-26-쓸기와-재파지-검증) |

### 실기 기록

최대 편차는 `planner.score(plan_z)`의 두 번째 값입니다. 각 행은 별도 실행이며 첫 두 행은 같은 지형입니다. 폴더는 실기 PC의 `c1_logs/flatten/` 기준입니다.

| 시작 폴더 | 처음 → 마지막 (mm) | 반납 뒤 (mm) | 완료 횟수 | 경과 | 종료와 판정 |
| --- | --- | --- | --- | --- | --- |
| `20261226_150616_690413` | 12.90 → 8.13 | 8.12 | 7 | 8분 08초 | 코드 1. 8회차 벽 돌기 인식 실패로 후보 4개 모두 거절 |
| `20261226_153332_635293` | 8.20 → 2.63 | 2.65, 추가 2.77 참고 | 8 | 7분 36초 | 코드 0. 횟수 상한 도달, 평평함 미달 |
| `20261226_155753_507100` | 13.26 → 8.47 | 안 함 | 4 | 4분 44초 | 코드 1. 5회차 전 회전 판정으로 반납, 다시 잡는 중 힘 정지 |

첫 7회 뒤 벽 인식 코드를 바꾸고 남은 8회를 새로 시작해 파임 추정도 초기화됐습니다. 8회 뒤 반납과 VIEW 복귀, 폭 49.8 mm를 확인했습니다. 재촬영 두 번의 벽 편차가 각각 −2.08, −1.95 mm로 ±1.5 mm를 벗어났습니다. 작업자가 벽 위 소량 유출을 확인했고 지도상 적치 추정량은 0.24 mL입니다. 벽 밖 유출량과 사람 개입 여부는 확인하지 못했습니다.

마지막 실행은 파임 추정 수정 후, 재파지 판정 수정 전입니다. 최대 편차는 13.26 → 12.73 → 11.26 → 8.89 → 8.47 mm로 줄었습니다. 벽 위 적치 추정량은 0.31 mL입니다. 5회차는 계획만 만들었습니다. 마지막 지도는 `map_4/map.png`입니다.

### 근거와 남은 일

- 비식별 측정표와 그래프는 `flatten-log` 브랜치의 `flatten_log/c1_logs/20261226-review/`에서 확인할 수 있습니다. 현장 PC의 `c1_logs/precheck/` 아래 `20261226_121023_207138`, `20261226_121219_395911`, `20261226_121643_130571`에 초기 중단과 준비 기록이 있습니다. 잡기 기록은 [F7 실기](../parts/flatten/pick-test.md#2026-12-26-실기)에 정리했습니다.
- `sweep_real/20261226_145419_980443`과 `sweep_real/20261226_153214_831791`에 전후 지도, 계획, 비교, 로봇 상태와 손목 영상이 있습니다. 두 실행의 높이 변화는 두 번째 폴더의 `comparison/both_runs.png`에 있습니다. 쓸기 본 실험에 HD 웹캠은 쓰지 않았습니다. `wall_review/20261226_151858_7k69DLqF`에 벽 인식 비교를 보존했습니다.
- F7-7 복귀 변경 때 모의 시험 285건, F15-11 변경 때 CPU·GPU 포함 295건, F15-12 최종 관련 시험 113건이 각각 통과했습니다. 시험 집합이 겹칩니다. 시험이 첫 출력 폴더를 실기 폴더로 간주해 실패한 기록을 보존하고 `robot.csv`가 있는 폴더로 고친 뒤 재시험했습니다. 최종 패키지 빌드와 설치본 대조를 통과했습니다.
- 잡기 때 힘 변화 5 N, 폭 검사, 벽 간격, 밀림량과 넘침 기준을 유지했습니다. 재파지 하강 중 힘 변화와 벽 위치 편차의 원인, 파임 가정별 밀림량을 추가 확인해야 합니다. F7-3 변형 10회 미완료. F8-4 틈새 게이지 실측, 최종 판정 변경 뒤 실기, F11-2 동일 코드 세 지형, v1 태그와 `find` 기본값 변경은 안 함.

## 2026-12-28 · 쓸기 기본 속도 30 mm/s

브랜치 `codex/flatten-tolerance` · 기준 `d3fed8d8095e` · 사용자 요청에 따라 단일·연속 쓸기의 기본 속도를 맞췄습니다.

- `ws_cobot2/src/paving_flatten/paving_flatten/stroke_node.py`의 `OneStroke.sweep`에서 `self.move(b, 10, rest)`의 10을 `self.sweep_speed`로 바꾸고 `OneStroke.sweep_speed = 30.0`을 추가했습니다. 기존 미커밋 변경인 `flatten_node.py`의 `Flatten.execute_stroke`는 이미 기본 30 mm/s였습니다. `sweep_speed`(10.0~30.0 mm/s)와 `test/test_flatten_node.py`의 F21 검증을 유지했습니다.
- 변경 구간의 속도 10 → 30 mm/s, 기존 두 배 계산식으로 가속도 20 → 60 mm/s². 회전 없는 150 mm 이동의 제한시간은 35 → 15초입니다. 자갈 진입 2 mm/s, 상승 50 mm/s, 힘 변화 정지 기준(단일 30 N, 연속 20 N)은 유지했습니다.
- 위 단일 쓸기 변경과 기존 연속 쓸기 파라미터·F21 시험 및 [one-stroke.md](../parts/flatten/one-stroke.md)와 [design.md](../parts/flatten/design.md)의 연속 쓸기 설명을 함께 옮기고 `paving_flatten`을 다시 빌드합니다.
- SWEEP-30 소스·설치본 비교 통과. ROS 2 시험용 서비스에서 F5-2·3, F15-1·4, F21-1·2 10건 통과. 실기 접촉력·정지 거리·파고든 깊이는 미확인입니다. 로컬 기록 `C_1_flatten_repair/log/sweep_all_20261228_135430/C_1_flatten_tolerance/`의 `before.log`, `after.log`, `build.log`, `installed.log`, `ros_test.log`.
- 빌드 뒤 작업 트리에 추가된 `robust_loop`도 같은 `sweep`으로 보냅니다. 이 변경은 빌드와 위 ROS 시험에 포함되지 않았습니다. 현재 소스에서 SWEEP-30을 다시 실행해 설치본과 두 쓸기 요청이 동일함을 확인했습니다(`current.log`).

## 2026-12-29 · flatten-v1 PPO 부분 관측과 5회 주기 재촬영

### F24-5 · rolling 작업 구간 속도

기준은 `c83ce48`에 위 작업 트리의 rolling 구현을 적용한 상태다. 사용자가 지정한 선속도를 적용하기 위해 `ws_cobot2/src/paving_flatten/paving_flatten/flatten_node.py`에서 `sweep`의 시작점 상공 이동과 `rolling_loop`의 촬영 위치 복귀를 `ROLLING_AIR` 100 → 200 mm/s로, `execute_stroke`의 날 하강을 `ROLLING_DOWN` 2 → 10 mm/s, 상승을 `ROLLING_UP` 50 → 200 mm/s로 변경했다. 기존 가속도 계산에 따라 각각 400, 20, 400 mm/s²로 요청한다. 쓸기 30 mm/s, 힘 정지 20 N, 집기·반납과 다른 모드는 유지한다. 시작 로그에 속도 네 가지를 추가했다.

함께 옮길 파일은 같은 패키지의 `test/test_rolling_node.py` 및 `docs/parts/flatten/design.md`, `verification.md`다. F24-5는 두 번의 쓸기와 촬영 위치 복귀에 전달한 모의 MoveLine 요청을 확인한다. 실기 도달 속도와 힘·정지 거리, 고속 구간의 관측률은 미검증이다. 근거는 `C_1_flatten_repair/log/rolling_speed_20261229_1802/`에 남겼다.

### F24-1~4 · 부분 관측과 재계획

기준은 `flatten-v1`의 `c83ce48`이다. 파트1에서 전체 촬영 위치로 돌아가는 횟수를 줄이면서 쓸기마다 지형과 보정값을 갱신하기 위해 추가했다. 기존 `adaptive`와 `robust`의 기본 설정과 공용 ROS 인터페이스는 유지한다.

| 옮길 파일 | 변경 전 | 변경 후와 이유 |
| --- | --- | --- |
| `ws_cobot2/src/paving_flatten/paving_flatten/flatten_node.py` | PPO는 매회 VIEW 복귀, 최대 15회 | 새 `mode:=rolling` 선택 시 기본·최대 10회. 시작·5회마다·종료·관측 부족·평탄 확인 때만 전체 촬영. 중간에는 직전 상승 자세와 실제 자세를 대조하고 기존 파지·경로 한도·승인·힘 검사 후 한 번씩 실행 |
| 같은 폴더 `rolling.py` | 이동 지도는 다음 후보 예비 선택용 | 쓸기 진행률로 예측 갱신, 정지·이동 모두 304×80 mm, 2 mm 격자, 4 mm 여백. 상승 후 0.5초 이내에 새 프레임 필요. 같은 쓸기에서 0.3초 이내의 유효 관측만 사용 |
| 두 파일의 파임 처리 | 기존 방식에서 낮아진 양을 보정값으로 사용 | 새 모드에서는 `cut_depth`로 근거를 확인한 뒤 전후 실측에서 0~3.8 mm를 0.1 mm씩 비교. 기존 틈과 파임을 구별한다. 초기 2.9 mm, 유효값 누적평균, 근거 부족 시 유지. 다음 후보를 높이까지 새로 선택 |
| `ws_cobot2/src/paving_flatten/test/test_rolling.py`, `test_rolling_node.py` | 전용 시험 없음 | F24-1~3, 합성 지형·부분 관측·10회 일정·조기 재측정·목표 자세·힘 초과·계획 전용 |
| `docs/parts/flatten/design.md`, `verification.md` | 위 모드 설명 없음 | F24 입력과 판정, 증거와 한계. 모델 가중치 변경 없음 |

이 변경은 위 파일을 함께 옮기고 `ws_cobot2`에서 `colcon build --packages-select paving_flatten` 후 `source install/local_setup.bash`로 적용한다. 기존 PPO 명령에 `-p mode:=rolling -p max_strokes:=10 -p pipeline:=false`를 사용한다. `go:=false`는 첫 계획까지만 확인한다. `each` 기본값은 true다. 부분 관측에는 기존 깊이 카메라 토픽과 공장 보정값이 필요하다. 실기에서 유효한 관측량과 가림, 최종 평탄도는 확인하지 않았다. [검증 결과](../parts/flatten/verification.md)와 [지도 기록](../parts/flatten/design.md)을 참조한다.

### RTX 4060 추가 학습 인계

기준 `c83ce48`에는 별도 학습 지시문과 rolling 구현이 없었다. [PPO_4060.txt](../parts/flatten/PPO_4060.txt)를 이 절의 F24 파일과 함께 전달한다. 별도 학습 작업 트리에서 기존 정책의 가중치를 읽고 시작하도록 했다. 정책과 보조망은 기존 `origin/flatten-log`의 `flatten_log/c1_logs/real_ppo/ppo_best.pt`와 `flatten_log/ppo_server/left/net.pt`를 사용한다. 두 파일의 SHA-256은 지시문에 기록했다.

새 실험의 합격 기준은 2.0 mm 이하, 상한은 10회다. 연석 위 적치와 끝 더미 벌점, 부분 관측 기반 파임 추정은 4060에서 구현하고 검증할 학습 과제다. 기존 실기용 `planner.LIMIT` 1.5 mm, `STOP` 1.45 mm, 가중치 및 학습 코드는 그대로 둔다. 실행 로그와 모델 파일은 이 커밋에 포함하지 않는다.
