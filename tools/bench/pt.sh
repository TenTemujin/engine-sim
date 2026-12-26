# pt.sh [rpm] [engines...]: one point per engine with the P-V trace, 4 cm cells
R=$PWD; X=$R/build/bench/dbg; rpm=$1; shift
cp build/vs/Release/engine-sim-dyno.exe $X/; for v in lump coarse; do cp es/objects/objects.mr $X/$v/es/objects/; done
sed -i 's/input duct_length: 40.0 \* units.cm;/input duct_length: 0.0;/' $X/lump/es/objects/objects.mr
sed -i 's/input pipe_cell_size: 0.0;/input pipe_cell_size: 4.0 * units.cm;/' $X/coarse/es/objects/objects.mr
cd $X/coarse; for e in "$@"; do cp $R/build/bench/$e.mr build/bench/; ( o=$(ENGINE_SIM_TRACE=../$e.csv timeout 75 $X/engine-sim-dyno.exe build/bench/$e.mr $rpm $rpm 100 ${TRIM:-0} 0.87 | tail -1); echo "$e $o" ) & done; wait
cd $R; sort -u /dev/null; for e in "$@"; do c=4; case $e in 2jz) c=6;; ls|f136) c=8;; lfa) c=10;; merlin) c=12;; esac; python build/bench/pv.py $c build/bench/dbg/$e.csv; python build/bench/burn.py build/bench/dbg/$e.csv; done
