# curva.sh: torque, volumetric efficiency and burn per engine, one process per point, 4 cm cells
R=$PWD; X=$R/build/bench/dbg; J=24
export ENGINE_SIM_WORKERS=0
cd $R
pts() { e=$1; c=$2; shift 2; for r in "$@"; do echo "$e $c $r"; done; }
{ pts lfa 10 3000 5000 6800 8700; pts merlin 12 2000 3000; pts f136 8 3000 4500 6000 7500 9000; pts hayabusa 4 3000 5000 7200 9800; pts ls 8 2000 3000 4000 5200 6000; pts 2jz 6 2000 3000 4000 4800 5800; pts ej25 4 2000 3000 4000 4400 5600; } > $X/pts.txt
for t in $(cut -d" " -f1,3 --output-delimiter=_ $X/pts.txt); do : > $X/t_$t.csv; done
xargs -P $J -L1 bash -c 'o=$(ENGINE_SIM_TRACE=build/bench/dbg/t_$0_$2.csv timeout 110 build/vs/Release/engine-sim-dyno.exe build/bench/$0.mr $2 $2 100 '"${TRIM:-0}"' 0.87 2>/dev/null | tail -1 | cut -d, -f2,4,9); p=$(python '$R'/build/bench/pv.py $1 build/bench/dbg/t_$0_$2.csv 2>/dev/null | sed "s/.*VE/VE/;s/Pign.*CR/CR/;s/eff.*Pin/Pin/"); b=$(python '$R'/build/bench/burn.py build/bench/dbg/t_$0_$2.csv 2>/dev/null | sed "s/.*spark/spark/;s/end.*//"); echo "$0 $2 $o | $p | $b"' < $X/pts.txt | sort -k1,1 -k2,2n
