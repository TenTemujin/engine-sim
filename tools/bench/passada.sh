# usage: passada.sh <exe> <out dir>
g(){ s=$SECONDS; timeout 900 $1 build/bench/$3.mr $4 $4 100 0 0.87 $2/$3.wav > $2/$3.txt 2>&1; echo "$3 exit $? $((SECONDS-s))s: $(tr '\r\n' ' ;' < $2/$3.txt)"; }
g $1 $2 2jz 2000 & g $1 $2 ej25 2000 & g $1 $2 ls 1500 & g $1 $2 lfa 2500 & g $1 $2 f136 2500 & g $1 $2 hayabusa 3000 & wait
