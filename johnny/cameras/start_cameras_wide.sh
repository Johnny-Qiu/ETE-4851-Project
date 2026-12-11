#!/bin/bash
# Both NexiGo N60 cameras, wide FOV via MJPEG @30 + downscaled decode (mjpeg_camera.py, johnny/dev).
# Does NOT replace start_cameras_fast.sh: publishes on NEW topics, so old code keeps working:
#   /camera_wide/front/image_raw  (+ /compressed)    /camera_wide/rear/image_raw  (+ /compressed)
# Defaults: MJPEG 1280x720 @30, decoded at 1/2 -> 640x360 bgr8 (measured 2026-11-29: ~29.5 fps, ~25% core per camera). Override with env vars, e.g.
#   WIDTH=1024 HEIGHT=576 bash start_cameras_wide.sh
#   WIDTH=1920 HEIGHT=1080 SCALE=2 bash start_cameras_wide.sh   # -> 960x540
#   SCALE=1 bash start_cameras_wide.sh                          # full-size decode (more CPU)
# MJPEG sizes offered by the N60 (all @30/25/15): 320x240 480x272 640x480 800x600 1024x576 1280x720
#   1440x1080 1920x1080. Run only one camera script at a time (they open the same devices).
# EXPOSURE is in 100 us units (100 = 10 ms; 50 = 5 ms, less motion blur) or "auto".
HERE=$(cd "$(dirname "$0")" && pwd)
WIDTH=${WIDTH:-1280}; HEIGHT=${HEIGHT:-720}; FPS=${FPS:-30}; SCALE=${SCALE:-2}
ROTATE=${ROTATE:-0}   # both cameras mounted UPRIGHT since 2026-12-10 (final mount); ROTATE=180 for the old upside-down mount
EXPOSURE=${EXPOSURE:-100}; GAIN=${GAIN:-30}; BRIGHTNESS=${BRIGHTNESS:-128}
if [ "$EXPOSURE" != auto ] && [ "$EXPOSURE" -gt 330 ] 2>/dev/null; then
  echo "EXPOSURE=$EXPOSURE is longer than one 30 fps frame; capping at 330 (33 ms)"; EXPOSURE=330
fi
case "$FPS" in *.*) FPS_F=$FPS ;; *) FPS_F=$FPS.0 ;; esac
FRONT=/dev/v4l/by-id/usb-webcamvendor_NexiGo_N60_FHD_Webcam_Audio_Apr_21_2023-20:00:20-N60-video-index0
REAR=/dev/v4l/by-id/usb-webcamvendor_NexiGo_N60_FHD_Webcam_Audio_Sep_8_2023-18:48:27-N60-video-index0

source /opt/ros/lyrical/setup.bash

apply_controls() {  # device
  if [ "$EXPOSURE" = auto ]; then
    v4l2-ctl -d "$1" -c auto_exposure=0 -c gain="$GAIN" -c brightness="$BRIGHTNESS"
  else
    v4l2-ctl -d "$1" -c auto_exposure=1 && v4l2-ctl -d "$1" -c exposure_time_absolute="$EXPOSURE" -c gain="$GAIN" -c brightness="$BRIGHTNESS"
  fi
  echo "$(basename "$1" | cut -d_ -f6-7): $(v4l2-ctl -d "$1" -C auto_exposure,exposure_time_absolute,gain,brightness | tr '\n' ' ')"
}

PIDS=()
start_cam() {  # name device
  if [ ! -e "$2" ]; then echo "WARNING: $1 camera not connected ($2) - skipped"; return; fi
  if users=$(fuser "$(readlink -f "$2")" 2>/dev/null) && [ -n "$users" ]; then
    echo "ERROR: $1 camera is busy (PIDs:$users). Stop the other camera script first (Ctrl+C in its terminal)."; return
  fi
  python3 -u "$HERE/mjpeg_camera.py" --ros-args -r __ns:=/camera_wide/"$1" -r __node:=mjpeg_camera_"$1" \
    -p video_device:="$2" -p width:="$WIDTH" -p height:="$HEIGHT" -p fps:="$FPS_F" \
    -p decode_scale:="$SCALE" -p frame_id:=camera_"$1" -p rotate:="$ROTATE" &
  PIDS+=($!)
}
echo "Wide cameras: MJPEG ${WIDTH}x${HEIGHT} @${FPS}, decode 1/${SCALE}, rotate ${ROTATE}, exposure=$EXPOSURE gain=$GAIN brightness=$BRIGHTNESS"
start_cam front "$FRONT"
[ -z "$NO_REAR" ] && start_cam rear "$REAR"   # NO_REAR=1: front only (Event 4 camera seed, 12-11)
[ ${#PIDS[@]} -eq 0 ] && { echo "No cameras found"; exit 1; }
trap 'kill -INT "${PIDS[@]}" 2>/dev/null; wait' INT TERM
sleep 3   # let the nodes open the devices, then set controls
for d in "$FRONT" "$REAR"; do [ -e "$d" ] && apply_controls "$d"; done
wait
