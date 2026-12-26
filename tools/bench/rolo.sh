# rolo.sh <out dir> <engines...>: pulls on a chassis dynamometer, last number of a= is the gear
o=$1; shift; mkdir -p $o build/stems; w=$((36/$#)); [ $w -gt 9 ] && w=9
for e in $@; do case $e in hayabusa) a="1150 1150 0 4"; r=250;; ls) a="650 650 0 4"; r=1130;; 2jz) a="700 700 0 5"; r=1130;; vtec) a="800 800 0 4"; r=1130;; ej25*) a="700 700 0 4"; r=1130;; *) a="900 900 0 4"; r=1130;; esac
(s=$SECONDS; ENGINE_SIM_STEMS=build/stems/$e.f32 ENGINE_SIM_ROLLERS=$r ENGINE_SIM_WORKERS=$w timeout 580 build/vs/Release/engine-sim-dyno.exe build/bench/$e.mr $a .87 $o/$e.wav > $o/$e.txt 2>&1; x=$?; python build/bench/microfones.py $e $o; echo "$e exit $x $((SECONDS-s))s: $(tr '\r\n' '  ' < $o/$e.txt | cut -c1-420)") & done; wait
