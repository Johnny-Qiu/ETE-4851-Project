"""Turn auto-detected boxes (detections.json from autobox.py) into a labelled YOLO dataset.

Usage:
    python build_dataset.py <work_dir>      # reads <work_dir>/frames + detections.json, writes <work_dir>/dataset

Who is who was checked by eye on per-clip crop sheets (2026-12-07). Tug of war: robots never swap sides,
so each clip (or frame range) has a fixed left and right robot. Single-robot frames use SINGLE.
Validation = last ~20 % of each clip by time (neighbouring frames are near-copies, so a random split would
leak).
"""
import json
import pathlib
import re
import shutil
import sys

# Our own robot is NOT a class: it never sees itself. Its boxes ("ours" below) are left unlabelled, so frames
# with it still train and it counts as background.
CLASSES = ["stereo", "shell", "home_depot", "case"]
IGNORE = "ours"
C = {n: i for i, n in enumerate(CLASSES)}
MIN_CONF = 0.3

# clip -> list of (first_frame, last_frame, left_class, right_class) for frames with two robots
PAIRS = {
    "IMG_3454": [(0, 99999, "stereo", "ours")],
    "IMG_8095": [(0, 99999, "case", "ours")],
    "IMG_8096": [(0, 99999, "stereo", "shell")],
    "IMG_8097": [(0, 99999, "home_depot", "case")],
    "IMG_8099": [(0, 99999, "ours", "case")],
    "Post_LinkedIn-Google": [(250, 375, "case", "home_depot"), (405, 640, "case", "ours")],
}
# clip -> list of (first_frame, last_frame, class) for frames with one robot
SINGLE = {
    "Post_LinkedIn-Google": [(250, 375, "case"), (730, 775, "shell"), (780, 840, "stereo"),
                             (850, 910, "home_depot"), (940, 1000, "case"), (1005, 1025, "ours")],
}
# Hand boxes for close-up photos YOLO-World missed: name -> [(class, x1, y1, x2, y2) as fractions]
PHOTOS = {
    "photo_case": [("case", .16, .18, .72, .89)],
    "photo_home_depot_1": [("home_depot", .04, .19, .96, .91)],
    "photo_home_depot_2": [("home_depot", .0, .07, .99, .89)],
    "photo_shell": [("shell", .14, .17, .89, .98)],
    "photo_shell_1": [("shell", .05, .26, .95, .97)],
    "photo_shell_2": [("shell", .10, .22, .91, .95)],
    "photo_stereo_2": [("stereo", .10, .12, .93, .91)],
    "photo_stereo_3": [("stereo", .07, .09, .94, .95)],
    "photo_stereo_4": [("stereo", .03, .05, .97, .94)],
    "photo_stereo_5": [("stereo", .20, .15, .86, .94)],
    "photo_stereo_6": [("stereo", .14, .22, .87, .94)],
    "photo_stereo_car": [("stereo", .06, .13, .97, .94)],
    "photo_IMG_8048": [("home_depot", .0, .0, .28, .25), ("stereo", .0, .44, .67, 1.0)],
}
# two-robot photo: use detector boxes, left/right
PHOTO_PAIRS = {"photo_home_depot_vs_case": ("case", "home_depot")}


def lookup(table, clip, idx):
    for row in table.get(clip, []):
        if row[0] <= idx <= row[1]:
            return row[2:]
    return None


def yolo_line(cls, x1, y1, x2, y2, w, h):
    if cls == IGNORE:
        return None
    x1, x2 = max(0, x1), min(w, x2)
    y1, y2 = max(0, y1), min(h, y2)
    return f"{C[cls]} {(x1 + x2) / 2 / w:.6f} {(y1 + y2) / 2 / h:.6f} {(x2 - x1) / w:.6f} {(y2 - y1) / h:.6f}"


def label_frame(name, v):
    """YOLO label lines for one image ([] = known robot-free / only our robot), or None = leave image out."""
    lines = _label_frame(name, v)
    return None if lines is None else [line for line in lines if line]


def _label_frame(name, v):
    stem = name[:-4]
    w, h = v["w"], v["h"]
    if stem in PHOTOS:
        return [yolo_line(c, a * w, b * h, x * w, y * h, w, h) for c, a, b, x, y in PHOTOS[stem]]
    boxes = sorted((b for b in v["boxes"] if b[4] >= MIN_CONF), key=lambda b: b[0])
    if stem in PHOTO_PAIRS and len(boxes) == 2:
        return [yolo_line(c, *b[:4], w, h) for c, b in zip(PHOTO_PAIRS[stem], boxes)]
    m = re.match(r"(.+)_(\d+)$", stem)
    if not m:
        return None
    clip, idx = m.group(1), int(m.group(2))
    if len(boxes) == 2 and (cls := lookup(PAIRS, clip, idx)):
        return [yolo_line(c, *b[:4], w, h) for c, b in zip(cls, boxes)]
    if len(boxes) == 1 and (cls := lookup(SINGLE, clip, idx)):
        return [yolo_line(cls[0], *boxes[0][:4], w, h)]
    return None  # unknown or ambiguous: leave out rather than teach a wrong label


def main():
    work = pathlib.Path(sys.argv[1])
    det = json.loads((work / "detections.json").read_text())
    out = work / "dataset"
    shutil.rmtree(out, ignore_errors=True)
    labelled = {k: lab for k, v in det.items() if (lab := label_frame(k, v)) is not None}
    # validation: last 20 % of each clip's frames; photos all train
    by_clip = {}
    for k in labelled:
        by_clip.setdefault(re.sub(r"_\d+\.jpg$", "", k) if not k.startswith("photo_") else "photos", []).append(k)
    val = set()
    for clip, names in by_clip.items():
        if clip != "photos":
            names.sort()
            val.update(names[int(len(names) * 0.8):])
    counts = {s: [0] * len(CLASSES) for s in ("train", "val")}
    for k, lab in labelled.items():
        split = "val" if k in val else "train"
        for d in ("images", "labels"):
            (out / d / split).mkdir(parents=True, exist_ok=True)
        shutil.copy(work / "frames" / k, out / "images" / split / k)
        (out / "labels" / split / (k[:-4] + ".txt")).write_text("".join(line + "\n" for line in lab))
        for line in lab:
            counts[split][int(line.split()[0])] += 1
    (out / "data.yaml").write_text(
        f"path: {out.as_posix()}\ntrain: images/train\nval: images/val\nnames:\n"
        + "".join(f"  {i}: {n}\n" for i, n in enumerate(CLASSES)))
    print(f"labelled {len(labelled)} / {len(det)} images")
    for s, c in counts.items():
        print(s, dict(zip(CLASSES, c)))


if __name__ == "__main__":
    main()
