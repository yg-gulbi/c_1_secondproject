# 06-3 보수 대상 판정

[검사와 보수](repair.md) · [ycs 변경 기록](../../branches/ycs.md) · 코드 [`repair_judge.py`](../../../ws_cobot2/src/paving_inspect/paving_inspect/repair_judge.py) · 허용값 [`repair_judge.yaml`](../../../ws_cobot2/src/paving_inspect/config/repair_judge.yaml)

칸별 측정 결과를 받아 다음 네 가지 중 하나와 근거를 돌려줍니다. 로봇을 움직이지 않으며 아직 검사 노드에 연결하지 않았습니다.

| `verdict` | 뜻 | 다음 단계 (P-2와 합의 필요) |
| --- | --- | --- |
| `PASS` | 합격 | 모든 칸이 합격이면 완료 |
| `RECHECK` | 측정이 불확실함 | 그 칸을 다시 측정 |
| `REPAIR` | 결함 확인 | 07 부분 보수 |
| `HOLD` | 다시 재도 불확실하거나, 보수한 뒤에도 불합격 | 작업자 확인 |

## 판정 순서

1. 측정 실패, 두 점 중 하나만 빈 칸, 두드린 뒤 측정 무효 → `RECHECK`
2. 접촉과 영상 결과가 서로 다름 → `RECHECK`
3. 블록 없음 → `REPAIR` (`MISSING`)
4. 허용값을 분명히 넘음 → `REPAIR` (`MISALIGNED`, `STEP_HIGH`, `STEP_LOW`, `TILT`)
5. 넘은 것은 없지만 허용값 경계 안 → `RECHECK`
6. 나머지 → `PASS`

재측정을 `max_recheck`(2)번 했는데도 불확실하면 `HOLD`입니다. 이웃 칸과 차이가 크면 둘 중 기준 높이에서 더 먼 칸만 보수 대상으로 봅니다.

## 결과 형식

```json
{"cell_id": 5, "verdict": "REPAIR", "defects": ["STEP_LOW"],
 "evidence": [{"rule": "tolerance", "value": -2.4, "limit": 1.5, "source": "probe"}],
 "attempt": 1, "repaired": false, "accepted": false, "ref_z_mm": -11.0}
```

- **재검사에는 첫 검사의 `ref_z_mm`를 넘겨야 합니다.** 일부 칸만 다시 재면 평균이 달라져 불량이 합격으로 보일 수 있습니다. 빠뜨리면 오류를 냅니다.
- `accepted`는 작업자가 승인한 칸입니다. 판정은 바꾸지 않고 표시만 합니다.

## 1차 실물 CSV 재판정

2026-12-11~15 검사 CSV 16개, 75칸을 기록된 기준 높이로 다시 판정했습니다. 모두 손끝 측정이며 롤러 기록은 없습니다. 과거 데이터 재생이므로 2차 실기 결과가 아닙니다.

| 기준 | 기록과 같음 | 다른 칸 |
| --- | --- | --- |
| 검사 당시 허용값 | 74/75 | 한 점만 빈 칸으로 잰 1칸이 불합격 → 재측정 (의도한 변경) |
| 현재 허용값 (±1.5, 기울기 2.0, 이웃 2.0 mm) | 70/75 | 위 1칸, 허용값이 ±2.0이던 12-12 기록의 합격 4칸 → 보수 |

```bash
cd ws_cobot2/src/paving_inspect
PYTHONPATH=../paving_common:. python3 -m paving_inspect.repair_replay --limits config/repair_judge.yaml <검사 CSV...>
```

## 정해야 할 값과 한계

- `band_mm`, `agree_mm`, `angle_deg`는 0(꺼짐)입니다. 롤러 반복 오차, 깊이 측정 오차, 06-2 각도 측정이 있어야 정할 수 있습니다.
- 허용값은 1차 값이며 2차에서는 팀이 확정하지 않았습니다.
- 평균과 비교하므로 바닥 전체가 같이 내려간 것은 찾지 못합니다.
