# 사용: t.sh 이름 pytest인자...   로그는 이름.log
L=$(dirname $(realpath $0)); cd ~/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten; source ~/cobot2_ws/log/lower_test_20261224_1553/virtual/env.sh; n=$1; shift
( date '+%F %T 시작'; python -m pytest -q -rs -p no:cacheprovider "$@"; date '+%F %T 끝' ) > $L/$n.log 2>&1; tail -45 $L/$n.log
