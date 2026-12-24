cd $(dirname $(realpath $0)); source env.sh; rm -rf $1; python3 start_pose.py; python3 -B virtual_pick.py $1 $2 > $1.log 2>&1; echo "code $?" >> $1.log
