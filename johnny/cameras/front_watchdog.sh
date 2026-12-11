#!/bin/bash
# Front camera watchdog (Event 4 camera seed, 2026-12-11). The front N60 node hung twice on 12-11 morning (process
# alive, no frames, no log line) ~5-12 min after a start. This restarts the cameras FRONT ONLY (NO_REAR=1) like
# start_all.sh does, whenever the front node has not logged its 5 s fps line for 12 s. Stops by itself after MAX_S.
# Run: setsid bash front_watchdog.sh &   (e4_start.sh does this; pid in /tmp/e4_WD.pid)
R=~/ETE-4851-Project; LOG=~/logs/cameras.log; MAX_S=${MAX_S:-900}; T0=$(date +%s)
restart() {
  P=$(cat ~/logs/cameras.pid 2>/dev/null); [ -n "$P" ] && { kill -INT -- -$P 2>/dev/null; sleep 2; kill -TERM -- -$P 2>/dev/null; }
  pkill -f "mjpeg_camera.py" 2>/dev/null; sleep 1
  NO_REAR=1 setsid bash $R/johnny/cameras/start_cameras_wide.sh > $LOG 2>&1 < /dev/null & echo $! > ~/logs/cameras.pid
  echo "$(date +%T) front camera restarted ($1)"
}
[ "$1" = now ] && { restart "start"; sleep 8; }
while [ $(( $(date +%s) - T0 )) -lt $MAX_S ]; do
  sleep 3
  last=$(grep -h "mjpeg_camera_front\]: .* fps" $LOG 2>/dev/null | tail -1 | grep -o "\[[0-9]*\.[0-9]*\]" | head -1 | tr -d '[]' | cut -d. -f1)
  now=$(date +%s)
  if [ -z "$last" ] || [ $((now - last)) -gt 12 ]; then restart "no front frames for $(( now - ${last:-now} )) s"; sleep 8; fi
done
