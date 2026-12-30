source env.sh
set -e
python3 tools/score.py "$@"
if test "$1" = --quick;then shift;fi
python3 tools/events.py "$@"
python3 tools/stats.py
python3 tools/cross.py
