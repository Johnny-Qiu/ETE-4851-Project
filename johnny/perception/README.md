# Opponent robot detector (Events 3 & 4)

YOLO11n trained to spot and name the other teams' robots on our camera. Classes:
`stereo`, `shell`, `home_depot`, `case`. Our own robot is not a class (it never sees itself); where it
appears in the footage it is left unlabelled, i.e. background.

Design: the LiDAR tracker stays the fast loop (10 Hz) and gives position/speed to MPPI; the camera detector says
which track is a robot and whose. It runs on the Pi CPU (NCNN export), separate from the LiDAR loop, so a slow or
missed camera frame never delays the LiDAR tracker.

## Pipeline (desktop GPU, not the Pi)

Large files live outside the repo:
- source media: `C:\Users\johnn\Videos\Robot Detection Training Pictures` (5 phone clips, LinkedIn screen
  recording, 14 photos; the zip there is a duplicate of the clips)
- work dir (frames, dataset, runs, Python env): `C:\Users\johnn\Projects\_scratch\robot_detect`
  (env: `uv venv` Python 3.12, `torch`/`torchvision` from the cu126 index (newest wheels dropped the GTX 1060),
  `ultralytics`, `opencv-python`, `pillow-heif`)

```
python extract_frames.py "<source media>" <work>/frames     # every 6th frame, near-duplicates dropped
python autobox.py <work>                                     # YOLO-World boxes -> detections.json
python build_dataset.py <work>                               # names by clip/side -> <work>/dataset (YOLO format)
python make_backgrounds.py <work> --per-frame 4              # robot-free patches from the clips
python synth_paste.py <work> <own camera bg dir> --high-backgrounds <work>/backgrounds --n 2000 --empty 0.25
yolo train model=yolo11n.pt data=<work>/dataset/data.yaml imgsz=640 epochs=60
```

`build_dataset.py` holds who-is-who per clip (checked by eye on crop sheets, 2026-12-07). New footage = add a
row there. Validation = last 20 % of each clip (frames next to each other are near-copies).

## Why the generated images

All opponent footage is filmed from standing height; our camera sits at bumper height. A model trained on the
real frames only scored mAP50 1.0 on held-out frames from the same clips, but drew 66 false boxes on 60
robot-free frames from our own camera (bushes, trees, bare pavement called "stereo"). `synth_paste.py` cuts each
robot out with SAM and pastes it onto our own camera frames using flat-ground geometry, plus empty frames, so the
model learns our viewpoint and what is not a robot.

## Results (2026-12-07, YOLO11n 640, desktop GTX 1060)

| Model | Val mAP50 / mAP50-95 (69 real frames) | False boxes on 30 held-out robot-free own-camera frames (conf 0.25) |
|---|---|---|
| real frames only (`baseline_n640`) | 1.000 / 0.915 | 28 boxes, 23 of 30 frames |
| + 2000 generated (`synth_n640`, stopped at epoch 51/60: PC low on memory) | 1.000 / 0.903 | **0** |
| **4 classes, our robot = background (`opp4_n640`, 60 epochs, current)** | **1.000 / 0.911** (P 0.994, R 0.995) | **0** |

The first two had a 5th class `ours`. `opp4_n640` per class mAP50-95: stereo 1.00, shell 0.78, home_depot 0.93,
case 0.94; it puts no box on our robot in any of the 164 frames it appears in (most are training frames).
Weights: `<work>/runs/detect/runs/opp4_n640/weights/best.pt` (5.4 MB, not in the repo).

Own-camera split: backgrounds = before_tape, bottom_rear, field_*; test = start_*, mid_ramp_* (never seen).
Not yet tested: a real opponent seen by our own camera (no such footage exists), and speed on the Pi.

Our camera frames used (johnny/race/frames/20261202) are night-only. The event is in daylight: daytime video from
our front camera at the event area is the most useful next data.
