# 사용: t.sh 로그이름 pytest인자...   이 PC 안(도메인 99)에서만 돈다
L=$(dirname $(realpath $0)); W=/home/yg-gulbi/cobot2_ws/C_1_flatten_merge/ws_cobot2/src/paving_flatten; cd $W
source /home/yg-gulbi/cobot2_ws/log/lower_test_20261224_1553/virtual/env.sh; export PYTHONPATH=$W:$PYTHONPATH PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=2; n=$1; shift
{ date '+%F %T 시작'; echo "HEAD $(git rev-parse --short HEAD) + $(git rev-parse --short origin/flatten-ppo), 코드 $(cat paving_flatten/*.py test/*.py setup.py | sha1sum | cut -c1-12), 도메인 $ROS_DOMAIN_ID"
python -c 'import paving_flatten.stroke_node as s; print(s.__file__)'; python -m pytest -q -rs --tb=short -p no:cacheprovider "$@"; r=$?; echo "종료 $r"; date '+%F %T 끝'; } > $L/$n.log 2>&1; exit $r
