<div align="center">

# C-1 · 보도블록 포설과 부분 보수

**블록을 놓기 전에는 깊이 영상으로 모래면을 확인하고, 포설 후에는 결함이 있는 칸과 이웃 칸을 함께 검사하는 시스템을 설계합니다.**

<kbd>협동로봇 2차</kbd>　<kbd>설계 단계</kbd>　<kbd>RealSense</kbd>　<kbd>ROS 2 Jazzy</kbd>

[빠른 시작](#빠른-시작) · [포설 순서](#포설-순서) · [검증 결과](#검증-결과) · [폴더 안내](#폴더-안내) · [FAQ](#faq)

<a href="docs/images/first-project-sweep.gif"><img src="docs/images/first-project-sweep.gif" width="55%" alt="1차 실물 시연에서 로봇팔이 스크래퍼로 노란 골재를 밀어 펴는 장면"></a>
<a href="docs/parts/flatten/evidence/20261223-lower-gravel.jpg"><img src="docs/parts/flatten/evidence/20261223-lower-gravel.jpg" width="43%" alt="2차 실험에서 카메라로 촬영한 자갈과 같은 영역의 높이 지도. 가운데 자갈을 걷어낸 부분이 파란색으로 보인다."></a>

**왼쪽 · [1차 실물 시연](https://github.com/yg-gulbi/Yarikkiri-Construction#readme)**　로봇팔이 스크래퍼로 골재를 펴는 모습<br>
**오른쪽 · [2차 실측](https://github.com/yg-gulbi/c_1_secondproject/blob/10ff0f0a8dad1a5c15591a9aa1aab8c2028d61a2/docs/parts/flatten/height-map.md#실제-자갈-측정)**　자갈을 걷어낸 가운데 부분이 높이 지도에서 파란색으로 보입니다.

[공정별 비교](docs/parts/system/concept.html) · [전체 공정도](docs/images/flowchart.png) · [30점 측정 데이터](docs/parts/flatten/evidence/profile.csv)

</div>

## 빠른 시작

저장소 루트에서 아래 명령을 실행하면 **현장 작업과 로봇 동작을 비교하는 화면**이 열립니다. 로봇이나 카메라 연결은 필요하지 않습니다.

```bash
xdg-open docs/parts/system/concept.html
```

다른 운영체제에서는 내려받은 HTML 파일을 브라우저로 직접 엽니다. GitHub에서 바로 읽을 때는 [운영 시나리오](docs/parts/system/operations.md)를 이용하세요.

| 보고 싶은 내용 | 열 파일 | 확인할 동작 |
| --- | --- | --- |
| 작업자와 로봇의 역할 | [공정 비교](docs/parts/system/concept.html) | 단계별 설명과 세부 기능 우선순위 확인 |
| 작업을 멈추거나 재개하는 조건 | [공정도](docs/parts/system/flowchart.html) | 여섯 번째 탭에서 보수 직후의 재개 지점 확인 |
| 높이 측정 한 곳이 가려진 경우 | [평탄화 그래프](docs/parts/flatten/height-profile.html) | ‘실측 30점’과 ‘X 600 가림’ 비교 |

## 포설 순서

<div align="center">

<img src="docs/images/paving-stages.gif" width="860" alt="포설 계획, 자재 확인, 평탄화, 다짐, 블록 포설, 품질 검사와 결함 확인 시 부분 보수까지 일곱 공정의 설계 예시">

<sub>7개 공정의 설계 예시입니다. 부분 보수는 검사에서 결함이 확인된 경우에만 수행합니다.</sub>

</div>

<details>
<summary><b>평탄화·포설·부분 보수 상세 보기</b></summary>

<div align="center">

<a href="docs/parts/flatten/height-profile.html"><img src="docs/images/03-flatten.svg" width="30%" alt="스크래퍼로 모래면을 쓸고 높이를 다시 측정하는 구상"></a>
<a href="docs/parts/pick-place/placement.md"><img src="docs/images/05-place.svg" width="30%" alt="기존 블록에 맞춰 다음 블록을 내려놓는 구상"></a>
<a href="docs/parts/inspect/repair.md"><img src="docs/images/07-repair.svg" width="30%" alt="문제가 생긴 칸의 블록을 들어 올려 부분 보수하는 구상"></a>

**03 평탄화**　→　**05 블록 포설**　→　**07 부분 보수**

</div>

</details>

| 단계 | 처리할 일 | 다음 단계로 넘어가는 조건 |
| --- | --- | --- |
| 01 계획 · 02 자재 확인 | 작업 범위와 블록 순서를 정하고 사용할 수 있는 수량을 확인합니다. | 배치 승인 후 자재가 충분해야 합니다. 부족하면 보충하고, 수량이 불확실하면 다시 확인합니다. |
| 03 평탄화 · 04 다짐 | 한 번 쓸 때마다 공구를 치우고 모래면을 다시 측정합니다. | 높이와 평탄도 기준을 만족하면 다지고, 다짐 완료를 확인합니다. |
| 05 포설 · 06 품질 검사 | 계획한 칸에 블록을 놓고 위치와 단차를 검사합니다. | 측정이 불확실하면 재측정합니다. 전체 칸이 합격하면 결과를 저장합니다. |
| 07 부분 보수 | 누락·틀어짐·단차에 따라 보수하고 이웃 칸까지 재검사합니다. | 접근이 어렵거나 재검사에 실패하면 작업을 보류합니다. |

<details>
<summary><b>전체 공정과 판단 조건 펼치기</b></summary>

[![자재 보충, 평탄화 반복, 재측정과 부분 보수 분기를 포함한 전체 시스템 설계](docs/images/flowchart.png)](docs/images/flowchart.png)

[단계별 동작과 예외 처리](docs/parts/system/operations.md) · [중단과 재개](docs/parts/hmi/resume.md)

</details>

## 검증 결과

### 2차 실물 평탄화 시험

2026년 12월 24일에 로봇팔로 자갈을 15회 쓸었습니다. 블록 폭 단위로 평균 높이를 구해 가장 높은 곳과 낮은 곳의 차이를 비교했습니다. **13회 후 1.23 mm**로 가장 평평했고, 두 번 더 쓸자 2.22 mm로 다시 벌어졌습니다. 목표인 1.0 mm 이내에는 도달하지 못했습니다.

| [쓸기 전](https://github.com/yg-gulbi/c_1_secondproject/blob/10ff0f0a8dad1a5c15591a9aa1aab8c2028d61a2/flatten_log/c1_logs/flatten/20261224_211407_312691/map_0/map.png) | [13회 후](https://github.com/yg-gulbi/c_1_secondproject/blob/10ff0f0a8dad1a5c15591a9aa1aab8c2028d61a2/flatten_log/c1_logs/flatten/20261224_211407_312691/map_13/map.png) | [15회 후](https://github.com/yg-gulbi/c_1_secondproject/blob/10ff0f0a8dad1a5c15591a9aa1aab8c2028d61a2/flatten_log/c1_logs/flatten/20261224_211407_312691/map_15/map.png) |
| ---: | ---: | ---: |
| 6.08 mm | 1.23 mm | 2.22 mm |

[회차별 측정 기록](https://github.com/yg-gulbi/c_1_secondproject/tree/10ff0f0a8dad1a5c15591a9aa1aab8c2028d61a2/flatten_log/c1_logs/flatten/20261224_211407_312691) · [장비 설정과 시험 조건](https://github.com/yg-gulbi/c_1_secondproject/blob/10ff0f0a8dad1a5c15591a9aa1aab8c2028d61a2/docs/branches/flatten.md#기준이-된-실험)

### 1차 작업 기록을 이용한 오프라인 분석

아래 표는 1차 기록을 이용한 분석입니다. 2차 카메라의 절대 정확도와 전체 시공 시간은 이 분석에서 평가하지 않았습니다.

| 질문 | 확인한 결과 | 해석 |
| --- | --- | --- |
| 평탄화 시간 중 측정에 얼마나 걸렸나? | 121회차에서 1,073.643초 중 789.709초, 약 73.6% | 촬영과 재측정 시간을 포함해 개선 폭을 검증해야 합니다. |
| 한 지점이 가려지면 결함을 놓칠 수 있나? | X 600 mm에서 실측 11.311 mm, 보간 8.066 mm | 높이 차이 3.245 mm로 인해 범위를 벗어난 한 곳이 정상으로 표시됐습니다. |
| 같은 입력으로 쓸기 계획이 재현되나? | 탐색 120만 회에서 13회 쓸기의 순서 및 좌표 일치 | 시간 제한에 따라 탐색이 먼저 끝나면 경로가 달라질 수 있습니다. |

[측정값과 계산식](docs/parts/flatten/calculations.md) · [시험 조건과 한계](docs/parts/flatten/verification.md) · [재현 방법과 옵션](READ_BEFORE_RUN.md)

## 폴더 안내

| 위치 | 담당 범위 | 현재 상태 |
| --- | --- | --- |
| [docs](docs/README.md) | 시스템·평탄화·포설·검사·작업자 화면 | 설계, 인터랙티브 자료, 1차 데이터 분석 |
| [ws_cobot2](ws_cobot2/README.md) · [ws_dsr](ws_dsr/src/) | 2차 ROS 2 패키지와 외부 로봇 드라이버 | 작업자 화면·자재 수량 확인 패키지 (CHAN), 드라이버 미포함 |
| [frontend](frontend/README.md) · [backend](backend/README.md) | 작업자 화면, 공정 이력과 검사 결과 | 역할과 시험 사례 정리 |
| [docker](docker/README.md) | 서비스 실행 환경 | 구성 범위 검토 |
| [hardware/cad](hardware/cad/) · [sim_local](sim_local/) | 기구 도면과 로컬 시뮬레이션 | 폴더 준비 |

## FAQ

<details>
<summary><b>이 저장소만으로 로봇을 구동할 수 있나요?</b></summary>

현재 실행할 수 있는 항목은 설계 검토 화면 세 개와 1차 기록 재생 코드입니다. 재생에는 [1차 저장소](https://github.com/yg-gulbi/Yarikkiri-Construction)의 지정된 버전이 필요합니다. 2차 제어 노드와 드라이버는 아직 포함하지 않았습니다.

</details>

<details>
<summary><b>공정 비교 화면과 운영 시나리오의 기능 수가 왜 다른가요?</b></summary>

비교 화면은 초판 31개 기준입니다. 이후 운영 시나리오에 03-4 모래 보충·제거량 계산이 추가돼 32개가 됐습니다. [변경 배경](docs/parts/flatten/decisions.md)을 확인하세요.

</details>
