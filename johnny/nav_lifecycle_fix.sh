#!/bin/bash
# Nav2 startup self-fix for the Event 3/4 start files (2026-12-11 13:15). Run (not sourced) after events_car.launch.py:
#   bash ~/ETE-4851-Project/johnny/nav_lifecycle_fix.sh
# Why: 12-11 12:32 the lifecycle manager's change_state call timed out at startup, leaving /map_server 'inactive' and
# /planner_server 'unconfigured': no global costmap, so game_go never printed READY. Fixed then by hand with
# `ros2 lifecycle set`. This waits up to ~8 s for the lifecycle manager to bring both up, then brings up whichever is
# still down itself (configure, then activate), and returns once both are active (or after ~45 s, with a message).
source /opt/ros/lyrical/setup.bash
state() { timeout 6 ros2 lifecycle get "$1" 2>/dev/null | awk '{print $1}'; }
up() {   # node: configure if unconfigured, then activate if inactive
  local s; s=$(state "$1")
  [ "$s" = unconfigured ] && { echo "NAV FIX: $1 unconfigured -> configure"; timeout 15 ros2 lifecycle set "$1" configure >/dev/null 2>&1; s=$(state "$1"); }
  [ "$s" = inactive ] && { echo "NAV FIX: $1 inactive -> activate"; timeout 15 ros2 lifecycle set "$1" activate >/dev/null 2>&1; }
}
t0=$(date +%s)
while :; do
  M=$(state /map_server); P=$(state /planner_server)
  if [ "$M" = active ] && [ "$P" = active ]; then echo "NAV: map_server + planner_server active"; exit 0; fi
  el=$(( $(date +%s) - t0 ))
  if [ $el -ge 8 ]; then up /map_server; up /planner_server; fi
  if [ $el -ge 45 ]; then echo "NAV FIX: still not active after 45 s (map_server '${M:-none}', planner_server '${P:-none}'): run the start file again"; exit 1; fi
  sleep 1
done
