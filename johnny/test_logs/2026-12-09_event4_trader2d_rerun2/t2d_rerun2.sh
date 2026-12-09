#!/bin/bash
# trader2d held-out sweep (TASKS row 22), seeds 100-199, from the johnny/dev worktree; 4 workers (native sim runs beside it).
PY=/c/Users/jpgre/ETE-4851-Project/.venv/Scripts/python.exe
OUT=/c/Users/jpgre/ETE-4851-Project/johnny/test_logs/2026-12-09_event4_trader2d_rerun2
mkdir -p "$OUT"; cd /c/Users/jpgre/ETE-4851-devwt || exit 1
echo "source johnny/dev $(git log -1 --format='%h %s')" > "$OUT/_source.txt"
run() { name=$1; shift; s=$(date +%s); echo "== $name: realcar.py $* ($(date +%T))" | tee -a "$OUT/batch_console.txt"
  "$PY" simulation/trader2d/realcar.py --first-seed 100 --seeds 100 --workers 4 "$@" > "$OUT/$name.txt" 2>&1
  echo "   exit $? in $(( $(date +%s) - s )) s" | tee -a "$OUT/batch_console.txt"; }
run realcar_heldout_100-199 --modes car,car_drift4,car_creep,car_creep_blk
run realcar_traffic_heldout_100-199 --modes car_creep,car_creep_blk --traffic
date > "$OUT/_done.txt"
