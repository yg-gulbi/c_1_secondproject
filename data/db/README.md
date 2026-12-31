# 작업 기록 DB 사본

`paving_20261231.db.xz`: 2026-12-31 13:56 에 뜬 `paving.db` 전체 (SQLite, 풀면 204 MB, 작업 101회). GitHub 의 파일당 100 MB 제한 때문에 압축했다.
HMI 가 쓰는 원본은 `~/ws_cobot_pjt/paving_logs/paving.db` 이고, 이 사본은 자동으로 바뀌지 않는다.

풀기 (저장소 맨 위에서. 원본 자리에 덮어쓰지 말 것):

    xz -dk data/db/paving_20261231.db.xz        # data/db/paving_20261231.db 가 생김 (.gitignore 로 커밋 안 됨)

사진과 지도 파일 (`~/c1_logs`, 12 GB) 은 들어 있지 않다. DB 의 path 칸은 그 PC 의 경로다.
