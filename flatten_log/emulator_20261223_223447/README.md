# 두산 가상 로봇 시험 (2026-12-23 22:34~23:00, 도메인 99, 이 PC 안에서만)

| 파일 | 내용 |
|---|---|
| `virtual.launch.py`, `launch.log` | 가상 로봇(에뮬레이터 3.0.1) 실행. 23:00에 종료함 |
| `setup_virtual.py`, `start_pose.py` | TCP `GripperDA_v1` 228 mm 만들기, 찍는 자세로 이동 |
| `flange.py`, `.log` | 가상 로봇이 플랜지 각도를 틀리게 주는 것 확인 |
| `reach.py`, `reach_*.log` | F5-8. `reach_lower.log`의 106도 변화는 두 프로그램이 동시에 물어 답이 섞인 것. 혼자 다시 돌린 `reach_lower_alone.log`가 결과 |
| `virtual_world.py`, `run_f5_7.sh`, `f5_7/a`, `b`, `c` | F5-7 세 번. 요약 `f5_7/table.log`, `f5_7/fitted.log` |
| `f5_7/b_refused` | 벽과 5 mm가 안 되는 `act`를 넣어 움직이지 않고 끝난 기록 |
| `stop_test.sh`, `f5_7/stop_ignored`, `stop_int`, `stop_term` | F5-10. `stop_ignored`는 고치기 전 |
