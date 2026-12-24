S=/private/tmp/claude-501/s/230906596790/scratchpad; cd $S/h89; rm -rf npx; mkdir npx
job(){ p=$1; s=$2; n=$3; v=$4; o=npx/$p.$s; NP_DUMP=1 NP_STARTS=third nice ./vg-cli-np g7-cold-start $p --trials $n --base-seed $s ${v:+--in-view $v} --lamp random --out $o.json 2>&1 | grep "^NP" > $o.txt || echo FAILED $*; }
export -f job
{ for p in g7_dome_conveyor_wobble g7_snowflake_turntable_tilt g7_housing_turntable; do for k in 0 1 2 3 4 5 6 7; do echo $p $((2121000+k*50)) 50 0.75,0.9; done; for k in 0 1 2 3; do echo $p $((2123000+k*50)) 50; done; done
for k in $(seq 0 11); do echo g7_dome_conveyor_wobble $((2121400+k*50)) 50 0.75,0.9; done; } | xargs -P 4 -L 1 bash -c 'job "$@"' _
echo NPXDONE
