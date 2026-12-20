source tools/final/env.bash
for arg in 'wall stockwall 0 0 90 15 450' 'custom raw15 0 0 90 15 450' 'custom kf01 1 0 90 15 450' 'custom fused01 2 0 90 15 450' 'custom push30 0 0.3 90 15 450' 'custom push10 0 0.1 90 15 450' 'custom fast01 0 0 90 12 700' 'custom away30 0 0.3 270 15 450' 'custom cross10 0 0.1 0 15 450' 'contact contact01 0 0 90 19 450' 'bridge bridge01' 'custom near02 0 0 90 12 450' 'custom near15 0 0 90 10 450';do
 set -- $arg
 if compgen -G "docs/final_results/*/$2" >/dev/null;then continue;fi
 export GZ_PARTITION=rovfinal_${$}_$2
 python3 tools/final/run.py "$@" >/tmp/$2 2>&1
 tail -3 /tmp/$2
done
