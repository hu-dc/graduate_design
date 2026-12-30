source env.sh
set -e
for i in {1..10};do
 while true;do
  for r in logs/*.ready; do
   test -f "$r" || continue
   n=$(basename "$r" .ready)
   if ! test -f logs/$n.packed;then break 2;fi
  done
  sleep 3
 done
 echo $(date) "$n"
 python3 scripts/pack.py $n >logs/$n.pack 2>&1
 python3 tools/body.py $n
 PYTHONPATH=../week21/scripts:$PYTHONPATH python3 scripts/leg.py $n >logs/$n.leg 2>&1
 touch logs/$n.packed
done
