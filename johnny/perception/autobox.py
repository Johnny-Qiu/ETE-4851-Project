"""Box every robot in <work_dir>/frames with YOLO-World (open-vocabulary, no training needed).

Usage:
    python autobox.py <work_dir>    # writes <work_dir>/detections.json

Class names are assigned afterwards by build_dataset.py (left/right per clip), not by this model.
Needs the desktop GPU env (torch cu126 + ultralytics); downloads yolov8x-worldv2.pt (~340 MB) once.
"""
import json
import pathlib
import sys

from ultralytics import YOLOWorld

PROMPTS = ["robot car", "rc car", "toy truck", "robot"]


def main():
    work = pathlib.Path(sys.argv[1])
    model = YOLOWorld("yolov8x-worldv2.pt")
    model.set_classes(PROMPTS)
    out = {}
    for f in sorted((work / "frames").glob("*.jpg")):
        r = model.predict(str(f), conf=0.15, verbose=False, imgsz=1280, agnostic_nms=True)[0]
        h, w = r.orig_shape
        boxes = r.boxes.xyxy.cpu().numpy().tolist()
        confs = r.boxes.conf.cpu().numpy().tolist()
        out[f.name] = {"w": w, "h": h, "boxes": [[*b, c] for b, c in zip(boxes, confs)]}
    (work / "detections.json").write_text(json.dumps(out))
    print(f"{len(out)} frames boxed")


if __name__ == "__main__":
    main()
