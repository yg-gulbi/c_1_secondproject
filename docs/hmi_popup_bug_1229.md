# HMI 알람 팝업이 안 뜨던 버그 (2026-12-29)

## 한 줄 요약
② 바닥 평탄화를 **3D 화면으로 보면서 다지면** 그림에서 오류가 나고, 그 뒤에 있던 알람 처리가 빠져 팝업이 안 떴다.

## 증상
- 작업 노드는 알람을 보냈고 DB(`alarms`)에도 남았는데, HMI 는 처리한 기록이 없다 (팝업도, 위쪽 알람 칸도 갱신 안 됨).
- HMI 는 꺼지지 않고, 상태 글자("알람")는 바뀐다.
- 비상정지·정지 버튼은 그대로 동작했다.

| 시각 | HMI 가 놓친 알람 |
|---|---|
| 15:39 | `FLAT_CHECK` 평탄화·다지기 뒤 확인 |
| 16:01 | `ROBOT_FAULT` 두산 안전 정지 |
| 16:10, 16:11 | `GRIP_FAIL` 다짐판을 거치대에 넣다 걸림 |

15:06 까지의 알람은 정상으로 처리됐다.

## 원인
1. `flat_v2.TampTrack`(`0316199` 에서 추가)은 상태의 `done` 에 **두드린 개수(숫자)** 를 넣는다.
2. `sand_view.tamp_heights` 는 `done` 을 다짐판 노드가 보내던 **자리별 목록** 으로 읽는다.
   첫 자리를 지나 `done` 이 1 이상이 되면 오류가 난다. 0 일 때는 넘어간다.
   ```
   sand_view.py  tamp_heights:  for d in st.get("done") or []:
   TypeError: 'int' object is not iterable
   ```
3. `hmi_main.refresh` 는 `update_flat` → `update_place` → `update_robot` → `update_alarm` 순서라, 앞에서 멈추면 알람 처리까지 못 간다. 0.2초마다 똑같이 반복된다.
4. 이 PC(우분투)는 apport 가 파이썬 오류를 받아서 HMI 가 안 꺼지고 터미널에만 찍힌다. 그래서 눈에 안 띄었다.

2D 화면에서는 이 오류가 나지 않는다.

## 재현
1. ② 화면을 3D 로 바꾼다.
2. 다짐판으로 두 자리 넘게 다진다.
3. 그 상태에서 알람을 낸다 → 팝업이 안 뜬다.

16:05 실행의 계획·지도·관절값을 DB 에서 꺼내, 화면 없이 띄운 HMI 에 넣어 재현했다.

## 고치는 방법
**1) `paving_hmi/sand_view.py`: 목록일 때만 읽기** (`tamp_heights`)
```python
done = st.get("done")
for d in done if isinstance(done, list) else []:
```
같은 파일 `_tamp_sig` 의 `len(st.get("done") or [])` 도 숫자면 오류가 나므로 `str(st.get("done"))` 로 바꾼다.

**2) `paving_hmi/hmi_main.py`: 알람을 그림보다 먼저** (`refresh`)
```python
self.update_alarm(s["alarm"], self.inspect_ask_alarm())
for f, x in ((self.update_stages, s), (self.update_flat, s), (self.update_place, s), (self.update_robot, s),
             (self.update_notice, s.get("notice"))):
    try:
        f(x)
    except Exception as e:
        if self.changed(f"draw_error_{f.__name__}", repr(e)):
            at = traceback.extract_tb(e.__traceback__)[-1]
            self.log("ERROR", f"화면 그리기 오류 ({f.__name__}, {os.path.basename(at.filename)}:{at.lineno}): {e!r}")
```
맨 위에 `import traceback` 이 필요하다. 이제 그림 하나가 멈춰도 알람은 뜨고, 오류는 HMI 기록에 남는다.

## 확인
- 같은 실제 값으로 2D·3D 모두 팝업이 뜬다. 일부러 다른 그림에 오류를 넣어도 뜬다.
- HMI 시험 모두 통과 (`test_flat_v2_view.py`, `test_alarm_first.py` 에 새 시험).
- 실제 로봇을 켠 상태에서는 아직 확인 전.

## 현재 상태
- `jhkzzinmak` 에 반영함: CHAN `fbb8f38` 의 수정(위 방법을 `safe()` 로 넓힌 것)에, 알람보다 먼저 도는 화면(계획 답, 버튼, 적재대, 부분 보수, 단차)도 감싸는 것을 더함.
- `CHAN` 에는 적재대 등을 감싸는 부분이 아직 없다. `refresh` 에서 `update_stock` 등이 오류를 내면 팝업이 안 뜬다.
