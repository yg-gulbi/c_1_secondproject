<div align="center">

# C-1 2차 프로젝트 문서

**전체 공정의 판단 조건을 확인한 뒤 해당 파트의 자료와 시험 근거로 이동합니다.**

[시작](#시작) · [구성](#구성) · [역할](#역할) · [검증](#검증) · [참조](#참조) · [FAQ](#faq)

</div>

## 시작

[운영 시나리오](parts/system/operations.md)에서 7개 공정과 작업자 개입 조건을 읽습니다. PC에서 [공정도](parts/system/flowchart.html)를 열면 각 단계의 연결과 예외 분기를 확대할 수 있습니다.

[![계획과 자재 확인, 바닥 준비와 포설, 검사와 부분 보수](images/flowchart.png)](images/flowchart.png)

## 구성

| 파트 | 읽을 자료 | 핵심 질문 |
| --- | --- | --- |
| 시스템 | [공정 비교](parts/system/concept.html) · [운영 순서](parts/system/operations.md) · [TCP 228 mm 전환](parts/system/tcp-228.md) | 어느 시점에 작업자의 판단이 필요한가? |
| 평탄화 | [요구사항](parts/flatten/requirements.md) · [1차 코드와 변경 후보](parts/flatten/architecture.md) · [검토 이력](parts/flatten/decisions.md) | 깊이 영상이 가려지면 어느 지점을 다시 측정하는가? |
| 자재·포설 | [블록 공급과 배치](parts/pick-place/placement.md) · [적재대 비전](parts/pick-place/rack-vision.md) | 재고가 불확실하거나 블록이 어긋나면 언제 멈추는가? |
| 품질 검사 | [검사와 보수](parts/inspect/repair.md) | 측정 불확실과 실제 결함을 어떻게 구분하는가? |
| 작업자 화면 | [중단과 재개](parts/hmi/resume.md) | 보수 직후 중단됐다면 어디서 다시 시작하는가? |

## 역할

| 개발 자료 | 대응 시험 | 남길 근거 |
| --- | --- | --- |
| 기능별 판단 조건 | 단위시험 | 입력값, 예상 분기, 실제 결과 |
| 카메라·로봇·기록 사이의 연결 | 통합시험 | 같은 작업 ID의 영상, 상태 변화와 판정 |
| 중단·재개를 포함한 공정 순서 | 시스템시험 | 중단 전후 칸 번호, 미완료 단계와 재실행 횟수 |
| 작업자가 확인할 결과 | 인수시험 | 독립 측정값, 최종 합격 여부와 개입 내역 |

## 검증

[평탄화 그래프](parts/flatten/height-profile.html)에서 X 600 mm를 가려 보세요. 기준 범위 밖으로 분류됐던 5곳 중 1곳이 보간 후 정상으로 표시됩니다. [30점 데이터](parts/flatten/evidence/profile.csv) · [계산식](parts/flatten/calculations.md) · [시험 기록](parts/flatten/verification.md)

## 참조

[프로젝트로 돌아가기](../README.md) · [실행 전 안내](../READ_BEFORE_RUN.md) · [개발 기록 원칙](development-evidence.md) · [main 변경 내역](branches/main.md) · [CHAN 변경 내역](branches/CHAN.md)

## FAQ

<details>
<summary><b>실제 로봇으로 확인한 항목은 무엇인가요?</b></summary>

실측값은 1차 프로젝트의 121회차 기록에서 왔습니다. 2차에서 다시 확인한 항목은 수치 계산과 문서 화면입니다. 2차의 카메라 측정, 보수 동작, 중단 후 자동 재개는 설계 단계입니다.

</details>
