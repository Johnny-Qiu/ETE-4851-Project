"""Cut robot-free background patches (16:9) out of the opponent clips, for synth_paste.py.

Our own camera frames are night-only; IMG_3454 is daylight pavement, and the night clips add legs, shoes and
pavement seams the detector must learn to ignore. Patches never overlap a detected robot box (with margin).

Usage:
    python make_backgrounds.py <work_dir> [--per-frame 2]    # writes <work_dir>/backgrounds/*.png
"""
import argparse
import json
import pathlib
import random

import cv2

CLIPS = ("IMG_3454", "IMG_8097", "IMG_8099", "IMG_8096")  # pavement scenes (LinkedIn clip has watermark/UI)


def overlaps(a, b, margin):
    return not (a[2] + margin < b[0] or b[2] + margin < a[0] or a[3] + margin < b[1] or b[3] + margin < a[1])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("work")
    ap.add_argument("--per-frame", type=int, default=2)
    a = ap.parse_args()
    random.seed(0)
    work = pathlib.Path(a.work)
    det = json.loads((work / "detections.json").read_text())
    out = work / "backgrounds"
    out.mkdir(exist_ok=True)
    n = 0
    for name, v in sorted(det.items()):
        if not name.startswith(CLIPS) or int(name[-9:-4]) % 18:  # every 3rd kept frame is plenty
            continue
        img = cv2.imread(str(work / "frames" / name))
        h, w = img.shape[:2]
        boxes = [b[:4] for b in v["boxes"] if b[4] > 0.15]
        for _ in range(a.per_frame * 20):
            cw = random.uniform(0.35, 0.8) * w
            ch = cw * 9 / 16
            if ch > h:
                continue
            x, y = random.uniform(0, w - cw), random.uniform(0, h - ch)
            r = (x, y, x + cw, y + ch)
            if any(overlaps(r, b, 0.03 * w) for b in boxes):
                continue
            patch = cv2.resize(img[int(y):int(y + ch), int(x):int(x + cw)], (640, 360), interpolation=cv2.INTER_AREA)
            cv2.imwrite(str(out / f"bg_{name[:-4]}_{n}.png"), patch)
            n += 1
            if n % a.per_frame == 0:
                break
    print(f"wrote {n} background patches")


if __name__ == "__main__":
    main()
