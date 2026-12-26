# lentas.sh <out dir>: starts, idles and revs every engine
export ENGINE_SIM_IDLE_LOG=1 ENGINE_SIM_WORKERS=4; mkdir -p $1
for e in "2jz 700" "ls 650" "ej25 700" "f136 900" "lfa 900" "hayabusa 1150"; do set -- $e $1; (timeout 280 build/vs/Release/engine-sim-dyno.exe build/bench/$1.mr $2 $2 0 0 .87 $3/$1_lenta.wav > build/bench/x_$1.txt 2>&1) & set -- $3; done; wait
for e in ls 2jz ej25 f136 lfa hayabusa; do echo "$e: $(grep map build/bench/x_$e.txt | awk '{printf "%s/%s ",$3,$6}' | cut -c1-330)"; echo "   rev: $(tr -d '\r' < build/bench/x_$e.txt | grep 'rpm$' | tail -1)"; done
for f in $1/*_lenta.wav; do python build/bench/lenta.py $f@2-9 2>&1 | tail -1; done; python build/bench/lenta.py build/ref/dyno_real/audio/610774.mp3@5-15 build/ref/dyno_real/audio/348430.mp3@5-15
