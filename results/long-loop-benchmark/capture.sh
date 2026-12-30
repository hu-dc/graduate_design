source env.sh
for n in "${@:2}";do
 seed=$(python3 -c "import json;print(json.load(open('configs/routes.json'))['$n']['seed'])")
 if ! test -d runs/$n;then python3 scripts/capture.py $n --domain "$1" --seed "$seed" >logs/$n.capture 2>&1;fi
 if grep -q '"reason": "complete"' runs/$n/completion.json;then touch logs/$n.ready;else echo "$n failure";fi
done
