"""Pull training frames from the opponent videos and photos (runs on the desktop, not the Pi).

Usage:
    python extract_frames.py <source_dir> <out_dir> [--step 6] [--max-side 1600]

- Videos: every <step>-th frame, skipping frames that barely changed (tug of war has long still spells).
- Photos (.jpg/.png/.heic): copied, scaled so the long side is <= max-side.
- Phone videos stored sideways (IMG_8096) are rotated using ROTATE below.
- The LinkedIn screen recording is cut to the frame ranges in RANGES (the rest is slides and team photos
  that are either useless or handled as stills).
Output: <out_dir>/<source-stem>_<frame>.jpg
"""
import argparse
import pathlib

import cv2
import numpy as np

VIDEO_EXT = {".mov", ".mp4", ".mkv"}
PHOTO_EXT = {".jpg", ".jpeg", ".png", ".heic"}
ROTATE = {"IMG_8096": cv2.ROTATE_90_COUNTERCLOCKWISE}
# Frame ranges to keep, by filename prefix (inclusive). Others: whole clip.
RANGES = {"Post _ LinkedIn": [(250, 640), (730, 1020)]}
SKIP = {"Photos-1-001"}  # zip duplicate of the IMG_ files


def scale(img, max_side):
    h, w = img.shape[:2]
    s = max_side / max(h, w)
    return cv2.resize(img, (int(w * s), int(h * s)), interpolation=cv2.INTER_AREA) if s < 1 else img


def keep(idx, ranges):
    return ranges is None or any(a <= idx <= b for a, b in ranges)


def changed(prev, cur, thresh):
    small = cv2.resize(cv2.cvtColor(cur, cv2.COLOR_BGR2GRAY), (96, 54)).astype(np.float32)
    if prev is None:
        return True, small
    return float(np.mean(np.abs(small - prev))) > thresh, small


def do_video(path, out, step, max_side, thresh):
    ranges = next((r for k, r in RANGES.items() if path.stem.startswith(k)), None)
    rot = ROTATE.get(path.stem)
    cap = cv2.VideoCapture(str(path))
    idx, prev, n = 0, None, 0
    tag = path.stem.replace(" ", "")[:20]
    while True:
        ok, fr = cap.read()
        if not ok:
            break
        if idx % step == 0 and keep(idx, ranges):
            if rot is not None:
                fr = cv2.rotate(fr, rot)
            fr = scale(fr, max_side)
            moved, small = changed(prev, fr, thresh)
            if moved:
                cv2.imwrite(str(out / f"{tag}_{idx:05d}.jpg"), fr, [cv2.IMWRITE_JPEG_QUALITY, 92])
                prev, n = small, n + 1
        idx += 1
    return n


def do_photo(path, out, max_side):
    if path.suffix.lower() == ".heic":
        import pillow_heif
        from PIL import Image

        pillow_heif.register_heif_opener()
        img = cv2.cvtColor(np.array(Image.open(path).convert("RGB")), cv2.COLOR_RGB2BGR)
    else:
        img = cv2.imread(str(path))
    cv2.imwrite(str(out / f"photo_{path.stem.replace(' ', '_')}.jpg"), scale(img, max_side))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("source")
    ap.add_argument("out")
    ap.add_argument("--step", type=int, default=6)
    ap.add_argument("--max-side", type=int, default=1600)
    ap.add_argument("--min-change", type=float, default=1.5, help="mean grey-level change to keep a frame")
    a = ap.parse_args()
    out = pathlib.Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    for p in sorted(pathlib.Path(a.source).iterdir()):
        if p.stem in SKIP:
            continue
        ext = p.suffix.lower()
        if ext in VIDEO_EXT:
            print(f"{p.name}: {do_video(p, out, a.step, a.max_side, a.min_change)} frames")
        elif ext in PHOTO_EXT:
            do_photo(p, out, a.max_side)
            print(f"{p.name}: photo")


if __name__ == "__main__":
    main()
