#!/bin/bash
# EVENT 4 (Trader) in ONE command, one terminal (Friday 2026-12-11 14:05, Johnny):
#   bash ~/ETE-4851-Project/johnny/event4/trader.sh X Y HEADING_DEG
#     X, Y = the assigned base in metres from the field centre (+x east, +y north); HEADING_DEG: 0 = +x, 90 = +y, 180, -90.
# Car on its base, facing HEADING, BEFORE running this; hands off after. Does: sensors (LiDAR, no cameras), the Trader
# stack (e4_start.sh: camera seed OFF, blind dock ON, safety ON, exit by 3:00), then e4_go.sh, which asks y/n when
# everything is ready: y at the referee signal = armed + started at once. Ctrl+C = stop + disarm.
# Same overrides as e4_start.sh in front (E4_SAFETY=off, E4_LOCALIZE=false, E4_BLIND_DOCK=off, MATCH_FORCE=1, ...).
X=${1:?usage: trader.sh X Y HEADING_DEG}; Y=${2:?Y missing}; HDG=${3:?HEADING_DEG missing}; TAG=${4:-trader}
R=~/ETE-4851-Project
# One at a time (12-11 14:15: two trader.sh in two terminals killed each other's nodes -> planner never active).
OTHER=$(ps -eo pid=,ppid=,args= | awk -v me=$$ '$1!=me && $2!=me && $3=="bash" && $4 ~ /event4\/trader\.sh$/ {print $1}')
[ -n "$OTHER" ] && { echo "STOP: trader.sh is already running (pid $OTHER). Ctrl+C it first (or: kill $OTHER), then run this again."; exit 1; }
rm -f /tmp/e4_fresh
bash $R/johnny/stop_all.sh >/dev/null 2>&1
NO_DASHBOARD=1 NO_CAMERAS=1 bash $R/johnny/start_all.sh | grep -v dashboard
E4_CAMERA=${E4_CAMERA:-off} bash $R/johnny/event4/e4_start.sh "$X" "$Y" "$HDG" "$TAG" || { echo "ABORT: e4_start failed (nothing armed)"; exit 1; }
[ -f /tmp/e4_fresh ] || { echo "ABORT: the stack did not start (nothing armed)"; exit 1; }
exec bash $R/johnny/event4/e4_go.sh
