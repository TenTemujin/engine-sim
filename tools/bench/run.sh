# usage: run.sh <base|new>
cd "$(dirname "$0")/../.."; d=build/bench/$1
r(){ timeout 100 $d/engine-sim-dyno.exe build/bench/$1.mr $2 $3 $4 > $d/$1.csv 2> $d/$1.err; echo "$1 exit $?"; }
r ej25 2000 6000 1000 & r 2jz 2000 6000 1000 & r ls 2000 6000 1000 & r f136 3000 9000 1500 & r lfa 3000 9000 1500 & r merlin 1000 3000 500 & r hayabusa 3000 11000 2000 &
wait
