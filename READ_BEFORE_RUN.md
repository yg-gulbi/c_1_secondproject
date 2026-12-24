# 실행 전 안내

[프로젝트 개요](README.md) · [파트별 문서](docs/README.md) · [시험 근거](docs/parts/flatten/verification.md)

**로봇과 HMI 실행 명령어:** [ws_cobot2/doc/run.md](ws_cobot2/doc/run.md)

## 설계 화면 열기

세 화면은 데이터를 파일에 포함하고 있습니다. 저장소를 내려받아 아래에서 필요한 명령 한 줄만 실행합니다. 웹 서버, ROS, 로봇, 센서가 필요하지 않습니다.

```bash
xdg-open docs/parts/system/concept.html
xdg-open docs/parts/system/flowchart.html
xdg-open docs/parts/flatten/height-profile.html
```

Ubuntu 외 환경에서는 브라우저의 파일 열기로 같은 경로를 선택합니다. 그래프 아래의 Markdown과 CSV 링크를 사용하려면 해당 폴더 구조를 유지합니다.

## 1차 평탄화 계획 재생

Python 3, Git, GCC가 있는 Linux에서 수행합니다. [재생 코드](docs/parts/flatten/evidence/replay.py)는 1차의 계산 모듈과 기록만 사용합니다. 실행 중 임시 폴더에서 C 모듈을 빌드하며 ROS나 로봇에 연결하지 않습니다.

1. 2차 저장소 루트에서 1차 이력을 가져옵니다. 아래 명령은 별도의 임시 폴더를 만들어 기존 1차 작업을 그대로 둡니다. 이미 해당 버전의 로컬 저장소가 있다면 그 경로를 `C1_REPO`에 지정하고 2단계부터 진행합니다.

```bash
export C1_REPO="$(mktemp -d)/Yarikkiri-Construction"
git clone --no-checkout https://github.com/yg-gulbi/Yarikkiri-Construction.git "$C1_REPO"
git -C "$C1_REPO" switch --detach 67647404b5345a5641904ed2902ada42e3e504a1
git -C "$C1_REPO" cat-file -t d3261d9669b47d6ae080d0ca2bf77752fc00aeb5
```

2. 마지막 출력이 `commit`인지 확인합니다. 아래 명령은 스크립트 사본을 실행해 저장소의 [기준 CSV](docs/parts/flatten/evidence/profile.csv)를 보존합니다. 실행 위치와 종료 코드는 로그에 남습니다.

```bash
run_dir="$(mktemp -d)"
cp docs/parts/flatten/evidence/replay.py "$run_dir/"
(
  date --iso-8601=seconds
  printf 'cwd=%s\nscript=%s\noption=--full\n' "$PWD" "$run_dir/replay.py"
  python3 -B -u "$run_dir/replay.py" --full
  result=$?
  date --iso-8601=seconds
  echo "exit=$result"
  exit "$result"
) > "$run_dir/replay.log" 2>&1
echo "$run_dir/replay.log"
grep -E 'same_as_record|single dropout|exit=' "$run_dir/replay.log"
cmp docs/parts/flatten/evidence/profile.csv "$run_dir/profile.csv"
```

3. `exit=0`은 계산 완료를, `same_as_record True`는 13회 쓸기 계획의 일치를 뜻합니다. `cmp`가 출력 없이 성공하면 30점 CSV의 모든 바이트가 같습니다. CSV만 일치해도 쓸기 계획은 달라질 수 있습니다.

| 설정 | 값 | 확인 사항 |
| --- | --- | --- |
| `C1_REPO` | 1차 Git 저장소 루트 | 코드 `6764740`, 기록 `d3261d9`. 계산 패키지에 로컬 변경이 있으면 중단 |
| 옵션 없음 | 탐색 제한 60초 | 실행 환경에 따라 반복 수와 계획이 달라질 수 있음 |
| `--full` | 탐색 제한 240초 | 최대 1,200,000회. 컴파일 등 부가 시간은 별도 |
| 출력 | 스크립트 옆 `profile.csv` | 직접 실행하면 같은 이름의 파일을 덮어쓰므로 위 절차에서는 임시 폴더 사용 |

실제 로봇 운전, 카메라 보정, API 및 컨테이너 기동은 이번 재현 범위에 포함되지 않습니다.
