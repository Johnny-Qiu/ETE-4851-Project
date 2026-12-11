#!/bin/bash
# Pre-match check shared by the Event 3 and Event 4 run files (Friday 2026-12-11). Sourced, not run:
#   . ~/ETE-4851-Project/johnny/match_preflight.sh   -> returns 1 (caller aborts) if a hard check fails.
# Checks: Pi battery >= 30 % (Pi died at 4 % on 12-11 05:54), branch + commit, no leftover TRADER_ env, sensors up.
# Override a failed battery check only if the Pi is on a charger/power bank: MATCH_FORCE=1 bash <run file>.
R=~/ETE-4851-Project
_pf_fail=0
_pf_bat=$(timeout 10 python3 $R/johnny/diagnostics/ups_status.py 2>/dev/null)
_pf_pct=$(echo "$_pf_bat" | grep -o "Battery : *[0-9]*" | grep -o "[0-9]*$")
_pf_state=$(echo "$_pf_bat" | grep "^State" | cut -c11-)
echo "PREFLIGHT battery: ${_pf_pct:-??} %  ${_pf_state}"
if [ -z "$_pf_pct" ]; then
  echo "PREFLIGHT WARNING: could not read the UPS HAT (check by hand: python3 $R/johnny/diagnostics/ups_status.py)"
elif [ "$_pf_pct" -lt 30 ]; then
  if [ "${MATCH_FORCE:-0}" = 1 ]; then echo "PREFLIGHT WARNING: battery under 30 %, MATCH_FORCE=1 so going on"
  else echo "PREFLIGHT FAIL: battery under 30 % (a dead Pi mid-run can leave the motors running). Charge, or MATCH_FORCE=1 if on a power bank."; _pf_fail=1; fi
fi
echo "PREFLIGHT code: $(cd $R && git rev-parse --abbrev-ref HEAD) $(cd $R && git log -1 --format='%h %s' | cut -c1-70)"
[ -n "$(cd $R && git status --porcelain --untracked-files=no ros2_ws/src)" ] && echo "PREFLIGHT WARNING: uncommitted changes in ros2_ws/src (fine if on purpose)"
for v in $(env | grep -o "^TRADER_[A-Z_]*"); do unset "$v"; echo "PREFLIGHT: cleared leftover $v from this shell"; done
# start_all.sh starts the LiDAR driver a few seconds late: wait up to 20 s before failing (12-11 11:15, lines pasted together)
for _pf_i in $(seq 20); do pgrep -f "sllidar_node|rplidar_c1_node" >/dev/null && pgrep -f scan_filter_node >/dev/null && break; [ $_pf_i = 1 ] && echo "PREFLIGHT: waiting for the LiDAR driver + scan filter (up to 20 s)"; sleep 1; done
pgrep -f scan_filter_node >/dev/null || { echo "PREFLIGHT FAIL: scan_filter not running: bash $R/johnny/stop_all.sh; NO_DASHBOARD=1 bash $R/johnny/start_all.sh"; _pf_fail=1; }
pgrep -f "sllidar_node|rplidar_c1_node" >/dev/null || { echo "PREFLIGHT FAIL: LiDAR driver not running (start_all.sh)"; _pf_fail=1; }
[ $_pf_fail = 0 ]
