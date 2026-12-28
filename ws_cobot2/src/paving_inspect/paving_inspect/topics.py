"""토픽 이름 (한 곳에서 관리). HMI(paving_hmi protocol.py, origin/chan)의 재고 노드 연동 규칙과 같은 모양:
파트별 노드가 요청 토픽을 받고, 결과 토픽(TRANSIENT_LOCAL depth 1)으로 상태 전체를 다시 보낸다."""
INSPECT_REQ_TOPIC = '/paving/inspect_request'       # 관제 → 검사: {"cells": [설치번호...] 생략시 전체, "tol": mm 생략시 yaml}
INSPECT_TOPIC = '/paving/inspect_result'            # 검사 → 관제: 상태 전체 (칸 측정·판정마다 + 1초마다)
INSPECT_DECISION_TOPIC = '/paving/inspect_decision'  # 관제 → 검사: {"id": ask id, "cell": 설치번호, "choice": ...}
INSTALL_TOPIC = '/paving/install_result'            # 설치 → 검사: {"cell_id": 설치번호, "status": PLACED|FAILED|SKIPPED}

# 예전 이름 (당분간 같이 받음 / 같이 보냄)
LEGACY_CMD_TOPIC = '/paving/cmd'                    # {"cmd": "inspect_decision", ...} (deprecated)
LEGACY_INSTALL_TOPIC = '/paving/install/result'     # (deprecated)
LEGACY_RESULT_TOPIC = '/paving/inspect/result'      # 칸별 이벤트 {"type": "cell"|"measured"|"need_decision"|"summary"} (기록·디버그용)

# 07 부분 보수 ↔ HMI (12-28 chan, 사용자 "b": 보수 노드가 상태를 보내고 HMI 가 시작을 요청)
REPAIR_REQ_TOPIC = '/paving/repair_request'         # HMI → repair_serve: {"cmd": "start", "area", "cell": 인도 안 설치번호, "pattern", "seq"} | {"cmd": "stop"}
REPAIR_TOPIC = '/paving/repair_state'               # repair·repair_serve → HMI: 상태 전체 (repair_hmi.py 주석)
