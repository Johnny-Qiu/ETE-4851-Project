# opp4_n640: opponent detector weights for the Pi (J41 camera gate)

- Source: `C:\Users\johnn\Projects\_scratch\robot_detect\runs\detect\runs\opp4_n640\weights\best.pt` (YOLO11n, 640,
  classes stereo / shell / home_depot / case; training in ../../README.md), copied 2026-12-09.
- `best_ncnn_model/`: `yolo export model=best.pt format=ncnn imgsz=640` (robot_detect uv venv, Python 3.12,
  ultralytics), fp32, 10.5 MB. Load with `YOLO('johnny/perception/weights/opp4_n640/best_ncnn_model', task='detect')`.
- Rough CPU timing, desktop Ryzen 5 1600 while 8 trader2d bench workers were also running (pessimistic), 50 frames at
  640x480: NCNN 1217 ms/frame, PyTorch best.pt 565 ms/frame. NCNN's x86 path is not what the Pi uses: time it on the Pi.
- `best_ncnn_model_320/`: `yolo export model=best.pt format=ncnn imgsz=320` (same venv), 10.4 MB (J41 `camera_imgsz:=320`
  if 640 is too slow on the Pi). Desktop CPU, same load for both (trader2d bench workers running), 50 frames at 640x480:
  NCNN 320 99 ms/frame (10 fps) vs NCNN 640 244 ms/frame (4 fps). The 1217 ms above was under heavier load.
