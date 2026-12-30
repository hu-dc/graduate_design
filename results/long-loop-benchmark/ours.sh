source env.sh
set -e
for i in {1..10};do
 while true;do
  for r in logs/*.packed;do
   test -f "$r" || continue
   n=$(basename "$r" .packed)
   if ! test -f logs/$n.gdone;then break 2;fi
  done
  sleep 3
 done
 echo $(date) "$n"
 z=release/$n;d=inputs/${n}_l1;mkdir -p $z
 if ! test -s $z/est/scans.csv;then Q_HORIZONTAL=g ROS_DOMAIN_ID=173 python3 ../week21r/tools/ours.py "$d" "data/features/$n/observations_l1.bin" "$z/est" >logs/$n.g 2>&1;fi
 python3 tools/observed.py $z/est data/features/$n/legs.csv $d/cloud.bin $z >logs/$n.backend 2>&1
 touch logs/$n.gdone
done
