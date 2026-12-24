# 합친 코드의 전체 시험. 묶음마다 로그 하나. 가상 로봇 시험이 도는 동안에는 계산만 하는 시험만 돌린다 (겹치면 시험용 로봇의 응답이 2초를 넘는다)
L=$(dirname $(realpath $0)); W=/home/yg-gulbi/cobot2_ws/C_1_flatten_merge/ws_cobot2/src/paving_flatten; T="bash $L/t.sh"; cd $W; bad=0
declare -A G=([flatten]="flatten_node" [stroke]="stroke_node gap_node height_map_node" [lower]="lower_node" [pick]="pick_node" [calc]="gap grasp gripper height_map sand_sim" [torch]="ppo sand_torch")
files() { for x in ${G[$1]}; do echo test/test_$x.py; done; }
diff <(for g in "${!G[@]}"; do files $g; done | sort) <(ls test/test_*.py | sort) || { echo "빠지거나 겹친 시험 파일이 있음"; exit 1; }
$T calc $(files calc) & bash $L/torch.sh & wait
until grep -q ' 끝$' $L/virtual/all.log; do sleep 3; done
for g in flatten stroke lower pick; do $T $g $(files $g) & done; wait
for g in calc torch flatten stroke lower pick; do echo "$g: $(grep -E '[0-9]+ (passed|failed|error)' $L/$g.log | tail -1) | $(grep '^종료' $L/$g.log) | $(grep -oE '코드 [0-9a-f]{12}' $L/$g.log)"; grep -q '^종료 0' $L/$g.log || bad=1; done
echo "지금 코드 $(cat paving_flatten/*.py test/*.py setup.py | sha1sum | cut -c1-12)"; echo "$([ $bad = 0 ] && echo 모두 통과 || echo 실패 있음)"; exit $bad
