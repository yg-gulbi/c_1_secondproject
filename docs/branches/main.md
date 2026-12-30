# main · 2차 프로젝트 초기 구성

2026-12-23 · 2차 저장소 첫 커밋 전 · 구조 참고 [1차 초기 구성 fe588b1](https://github.com/yg-gulbi/Yarikkiri-Construction/tree/fe588b1) · 계산 기준 [1차 6764740](https://github.com/yg-gulbi/Yarikkiri-Construction/tree/67647404b5345a5641904ed2902ada42e3e504a1)

## 변경과 의존성

| 이전 상태 | 현재 위치와 변경 이유 | 함께 옮길 항목 |
| --- | --- | --- |
| 루트에 HTML 3개와 관리 기록 혼재 | [README](../../README.md)와 [실행 안내](../../READ_BEFORE_RUN.md)를 분리해 목적과 실행 조건을 먼저 안내 | [문서 목록](../README.md), [개발 기록](../development-evidence.md), `docs/images/` |
| 보도블록 포설 플로우차트 HTML | [system/flowchart.html](../parts/system/flowchart.html)로 이동. 4개 탭과 기존 분기 유지 | [운영 시나리오](../parts/system/operations.md), [전체 공정도 이미지](../images/flowchart.png) |
| 현장 사진 7장과 로봇 도식을 포함한 비교 화면 | [system/concept.html](../parts/system/concept.html)에서 사진 대신 공정 질문을 표시하고 도식을 확대하도록 변경. 외부 사진 파일과 팀 전용 링크는 배포본에서 제외 | 원본의 로봇 도식 7개를 `docs/images/01-plan.svg`부터 `07-repair.svg`까지 분리. 31개 목록과 후속 03-4 추가 시점 구분 |
| 루트 index.html, docs 아래 기술 문서 5개 | [flatten/height-profile.html](../parts/flatten/height-profile.html), 같은 폴더의 requirements, architecture, calculations, decisions, verification 문서로 재배치. 다른 PC에서도 참조 가능하도록 1차 경로 16개를 고정 버전 링크로 교체 | 같은 폴더의 `evidence/profile.csv`, [기존 화면](../images/height-profile.png)과 [검증 내역](../parts/flatten/verification.md) |
| evidence/replay.py에서 상위 폴더 구조를 가정 | [flatten/evidence/replay.py](../parts/flatten/evidence/replay.py)의 입력을 환경 변수 `C1_REPO`로 변경. 체크아웃 버전과 변경 상태를 검사 | 1차 소스 `6764740`, 측정 기록 `d3261d9`, Git과 GCC. 기본 60초, `--full` 240초, 시드 0과 120만 회 상한 유지 |
| 파트별 설명이 여러 파일에 분산 | [자재·포설](../parts/pick-place/placement.md), [검사·보수](../parts/inspect/repair.md), [중단·재개](../parts/hmi/resume.md)로 분리 | 전체 운영 시나리오와 대응하는 시험 사례 |
| 2차 개발 폴더 없음 | `ws_cobot2/{src,doc,tools}`, `ws_dsr/src`, `backend/app`, `frontend/{src,public}`, `docker`, `hardware/cad`, `sim_local` 준비 | 각 개발 영역의 안내 문서와 빈 폴더 유지를 위한 .gitkeep. 1차 제어기·드라이버 소스 미포함 |
| 운영 메타데이터, 브라우저 캐시, 원본 실행 기록이 공개 자료와 같은 경로에 존재 | 로컬 보관 폴더로 분리하고 .gitignore에 제외 규칙 추가 | 계정·환경 정보와 로컬 원본은 공개 파일에 포함하지 않음 |

## 검증 범위

1차 121회차 재생에서 13회 쓸기의 시작·끝 좌표와 높이, 순서가 일치했고 30점 CSV를 바이트 단위로 대조했습니다. 실제 카메라·로봇 연동과 2차 소프트웨어 구동은 미검증입니다. [재현 절차](../../READ_BEFORE_RUN.md)

공개 후보만 추출한 사본에서 README와 HTML 3개를 1440×960 및 390×844로 확인했습니다. 공정 7개 상세 보기와 도식 확대, 우선순위 9개 그룹, 공정도 4개 탭의 선택과 해제, 그래프의 이탈 5·4·4·8곳을 확인했습니다. 첫 화면 점검에서 공정도에 기본 아이콘 요청이 발생해 빈 아이콘을 내장했습니다. 도식 확대 창의 닫기 안내도 현재 표시 내용에 맞췄습니다.

로컬 main에 공개 후보를 선별하고 origin을 [2차 저장소](https://github.com/yg-gulbi/c_1_secondproject)의 SSH 주소로 설정했습니다. 이 기록은 최초 업로드 준비 시점을 기준으로 합니다.

## 1차 작업 규칙 이관

- 작업 규칙의 기준을 1차 자료에서 2차 설계문서로 변경했습니다. ROS 2 경로는 `ws_cobot1/`에서 `ws_cobot2/`로 바꾸고, 1차 드라이버가 설치돼 있다는 가정은 제거했습니다. 실행 로그와 브랜치 기록은 [2차 개발 기록](../development-evidence.md)의 해당 항목에 연결했습니다.
- [재생 명령](../../READ_BEFORE_RUN.md)은 기존의 시각·종료 코드에 더해 현재 디렉터리, 스크립트 위치와 `--full` 옵션을 기록합니다. 실행 위치를 추적하기 위해 예시 명령과 로그 설명을 함께 수정했습니다. 계산 코드와 기준 CSV는 변경하지 않았습니다.

## 2026-12-30 · 보도블록 포설과 보수 공정 설계 7단계

기존 첫 화면에서는 03·05·07 세 공정만 보였다. `docs/images/01-plan.svg`부터 `07-repair.svg`까지의 7개 원본과 `docs/parts/system/concept.html`의 공정명을 2초 간격으로 표시해 전체 순서를 보여 준다. 결함이 확인된 경우에만 부분 보수한다는 조건을 유지했다. 기존 SVG 3개와 상세 문서 링크는 포설 순서에 옮겼다. 설계 예시이며 로봇 동작과 검사 기준은 변경하지 않았다.

`README.md` 상단과 새 파일 `docs/images/paving-stages.gif`을 함께 반영한다. 950×390, 7프레임, 14초 반복. 이미지 전체 디코딩과 추가한 상대 경로를 확인했다.

## 2026-12-30 · 로봇팔 실물 시연과 자갈 높이 실측

- `README.md`의 첫 화면에 1차 스크래퍼 동작(왼쪽 55%)과 2차에서 실제 자갈을 촬영하고 측정한 높이 지도(오른쪽 43%)를 놓았다. 서로 다른 실험임을 표시했다. [1차 원본](https://github.com/yg-gulbi/Yarikkiri-Construction/blob/67647404b5345a5641904ed2902ada42e3e504a1/docs/images/demonstration/03-sweep.gif)을 `docs/images/first-project-sweep.gif`으로, [2차 12월 23일 측정 사진](https://github.com/yg-gulbi/c_1_secondproject/blob/10ff0f0a8dad1a5c15591a9aa1aab8c2028d61a2/docs/parts/flatten/evidence/20261223-lower-gravel.jpg)을 `docs/parts/flatten/evidence/20261223-lower-gravel.jpg`으로 복사했다. 두 파일은 원본과 바이트가 같다.
- 상단의 `docs/images/paving-stages.gif`과 설명은 ‘포설 순서’로 옮겼다. 기존 03·05·07 설명 그림과 링크는 같은 절의 펼침 영역에 유지했다.
- 1차 재생 결과만 있던 ‘검증 결과’에 [2차 실기 기록](https://github.com/yg-gulbi/c_1_secondproject/tree/10ff0f0a8dad1a5c15591a9aa1aab8c2028d61a2/flatten_log/c1_logs/flatten/20261224_211407_312691)을 구분해 연결했다. 12월 24일 `result_1.json`의 `flat_before[1]`과 `result_13.json`, `result_15.json`의 `flat_after[1]`을 소수점 둘째 자리로 표시했다. 쓸기 전 6.08 mm, 13회 후 1.23 mm, 15회 후 2.22 mm로 1.0 mm 목표 미달이다. 상단 사진과 다른 날의 시험이다.
- `README.md`, 이 문서와 실물 파일 두 개를 함께 옮긴다. 제어 코드와 장비 설정, 1차 재현 파일은 그대로 둔다.
