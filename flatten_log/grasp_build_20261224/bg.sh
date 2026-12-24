L=$(dirname $(realpath $0)); setsid bash $L/t.sh "$@" > /dev/null 2>&1; tail -30 $L/$1.log | cut -c1-300
