#!/bin/bash
# Paired A/B: every scenario repeat runs main and mine at the same time (same load).
SP=/tmp/claude-1000/s/493598951006/scratchpad; T=/home/jenusan/Downloads/IR_Group12_Fallback/handoff/tools/quick_sim_par.sh
OUT=$SP/cmp/runs; mkdir -p $OUT
JOBS=(S1:1 S1:2 S1:3 S6:1 S6:2 S6:3 S3:1 S3:2 S4:1 S4:2 S5:1 S5:2 overview:1 overview:2)
dom=70
run_pair() {  # scenario rep domainA domainB
  local s=$1 r=$2 limit=720; [ $s = overview ] && limit=1000
  bash $T $SP/cmp-main/parking_lot_sim $OUT/main_${s}_$r $limit $3 scenario:=$s > /dev/null 2>&1 &
  bash $T $SP/cmp-mine/parking_lot_sim $OUT/mine_${s}_$r $limit $4 scenario:=$s > /dev/null 2>&1 &
}
for ((i=0; i<${#JOBS[@]}; i+=2)); do
  for j in $i $((i+1)); do
    [ $j -lt ${#JOBS[@]} ] || continue
    IFS=: read s r <<< "${JOBS[$j]}"
    [ -f $OUT/mine_${s}_$r/2026*/result.json ] && [ -f $OUT/main_${s}_$r/2026*/result.json ] && continue
    run_pair $s $r $dom $((dom+1)); dom=$((dom+2)); [ $dom -gt 89 ] && dom=70
  done
  wait
  echo "$(date +%T) batch done: ${JOBS[$i]} ${JOBS[$((i+1))]}"
done
echo ALL DONE
