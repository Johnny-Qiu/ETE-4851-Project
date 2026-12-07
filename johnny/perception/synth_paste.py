"""Make bumper-height training images by pasting cut-out opponents onto our own camera's frames.

The opponent footage is all filmed from standing height. Our camera sits near the ground, so the real
view in Events 3/4 is low and from the side, with the robot's base on the pavement below the horizon. This
script:
  1. cuts each labelled robot out of the dataset with SAM (box prompt -> mask), keeping only clean cut-outs;
  2. pastes 1-3 of them onto frames from our own front/rear cameras (johnny/race/frames), sized and placed
     with flat-ground geometry: base row = horizon + k * width (k ~ camera height / robot width);
  3. adds blur, brightness, noise and JPEG artefacts so they look like our 640x360 MJPEG stream.

Usage:
    python synth_paste.py <work_dir> <background_dir> [--n 1500]
Writes <work_dir>/dataset/images/train/synth_*.jpg and matching labels (train only; val stays real).
"""
import argparse
import pathlib
import random

import cv2
import numpy as np

OUT_W, OUT_H = 640, 360


def cutouts(work, min_px=60):
    """SAM masks for every labelled box big enough to cut cleanly. Returns [(cls, rgba)]."""
    from ultralytics import SAM

    sam = SAM("sam2.1_b.pt")
    res = []
    for lab in sorted((work / "dataset/labels/train").glob("*.txt")):
        if lab.name.startswith("synth_"):
            continue
        img = cv2.imread(str(work / "dataset/images/train" / (lab.stem + ".jpg")))
        h, w = img.shape[:2]
        rows = [list(map(float, l.split())) for l in lab.read_text().split("\n") if l.strip()]
        boxes, classes = [], []
        for c, x, y, bw, bh in rows:
            if bw * w >= min_px and bh * h >= min_px:
                boxes.append([(x - bw / 2) * w, (y - bh / 2) * h, (x + bw / 2) * w, (y + bh / 2) * h])
                classes.append(int(c))
        if not boxes:
            continue
        r = sam(img, bboxes=boxes, verbose=False)[0]
        if r.masks is None:
            continue
        for c, b, m in zip(classes, boxes, r.masks.data.cpu().numpy()):
            m = cv2.resize(m.astype(np.uint8), (w, h), interpolation=cv2.INTER_NEAREST)
            x1, y1, x2, y2 = map(int, b)
            mc = m[y1:y2, x1:x2]
            fill = mc.mean() if mc.size else 0
            if not 0.35 < fill < 0.95:  # mask missed the robot or swallowed the background
                continue
            ys, xs = np.nonzero(mc)
            mc = mc[ys.min():ys.max() + 1, xs.min():xs.max() + 1]
            crop = img[y1:y2, x1:x2][ys.min():ys.max() + 1, xs.min():xs.max() + 1]
            alpha = cv2.GaussianBlur(mc.astype(np.float32), (5, 5), 0)  # soft edge
            res.append((c, np.dstack([crop, (alpha * 255).astype(np.uint8)])))
    return res


def paste(bg, rgba, x, y_base, width):
    h0, w0 = rgba.shape[:2]
    height = max(4, int(h0 * width / w0))
    width = max(4, int(width))
    obj = cv2.resize(rgba, (width, height), interpolation=cv2.INTER_AREA)
    x1, y1 = int(x - width / 2), int(y_base - height)
    H, W = bg.shape[:2]
    ox1, oy1 = max(0, -x1), max(0, -y1)
    x1c, y1c = max(0, x1), max(0, y1)
    x2c, y2c = min(W, x1 + width), min(H, y1 + height)
    if x2c - x1c < 4 or y2c - y1c < 4:
        return None
    o = obj[oy1:oy1 + (y2c - y1c), ox1:ox1 + (x2c - x1c)]
    a = o[..., 3:4].astype(np.float32) / 255
    # match brightness of the patch it lands on
    region = bg[y1c:y2c, x1c:x2c].astype(np.float32)
    gain = np.clip((region.mean() + 1) / (o[..., :3].mean() + 1), 0.5, 1.6) ** 0.5
    rgb = np.clip(o[..., :3].astype(np.float32) * gain, 0, 255)
    bg[y1c:y2c, x1c:x2c] = (rgb * a + region * (1 - a)).astype(np.uint8)
    return x1c, y1c, x2c, y2c


def degrade(img):
    if random.random() < 0.5:
        k = random.choice([3, 5, 7])
        kern = np.zeros((k, k), np.float32)
        kern[k // 2] = 1 / k  # horizontal motion blur, as when driving fast
        img = cv2.filter2D(img, -1, kern)
    img = np.clip(img.astype(np.float32) * random.uniform(0.6, 1.3) + np.random.normal(0, random.uniform(2, 8), img.shape), 0, 255)
    ok, enc = cv2.imencode(".jpg", img.astype(np.uint8), [cv2.IMWRITE_JPEG_QUALITY, random.randint(40, 85)])
    return cv2.imdecode(enc, cv2.IMREAD_COLOR)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("work")
    ap.add_argument("low_backgrounds", help="our own bumper-height camera frames (horizon in view)")
    ap.add_argument("--high-backgrounds", help="patches filmed from standing height (make_backgrounds.py)")
    ap.add_argument("--n", type=int, default=1500)
    ap.add_argument("--empty", type=float, default=0.1, help="fraction of images with no robot")
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    random.seed(a.seed)
    np.random.seed(a.seed)
    work = pathlib.Path(a.work)

    def load(d):
        return [cv2.resize(cv2.imread(str(p)), (OUT_W, OUT_H)) for p in sorted(pathlib.Path(d).rglob("*.png"))]

    bgs = [(b, True) for b in load(a.low_backgrounds)]
    if a.high_backgrounds:
        bgs += [(b, False) for b in load(a.high_backgrounds)]
    cuts = cutouts(work)
    print(f"{len(cuts)} cut-outs, {len(bgs)} backgrounds")
    by_cls = {}
    for c, r in cuts:
        by_cls.setdefault(c, []).append(r)
    img_dir, lab_dir = work / "dataset/images/train", work / "dataset/labels/train"
    for i in range(a.n):
        bg, low = random.choice(bgs)
        bg = bg.copy()
        if random.random() < 0.5:
            bg = cv2.flip(bg, 1)
        # low camera: horizon in the top third. High patches: looking down, horizon above the frame.
        horizon = random.uniform(0.18, 0.34) * OUT_H if low else random.uniform(-0.6, 0.0) * OUT_H
        lines, placed = [], []
        count = 0 if random.random() < a.empty else random.choice([1, 1, 2, 2, 3])
        for _ in range(count):
            c = random.choice(list(by_cls))  # balance classes, not cut-out counts
            rgba = random.choice(by_cls[c])
            if random.random() < 0.5:
                rgba = cv2.flip(rgba, 1)
            width = random.uniform(18, 300) * (1 if random.random() < 0.8 else 1.6)
            if low:
                y_base = horizon + width * random.uniform(0.35, 0.8)
            else:  # looking down: any row, but keep most of the robot in frame
                y_base = random.uniform(min(width * 0.6, OUT_H * 0.5), OUT_H + 20)
            x = random.uniform(0, OUT_W)
            if any(abs(x - px) < (width + pw) / 2 for px, pw in placed):
                continue  # no overlap in this simple version
            box = paste(bg, rgba, x, min(y_base, OUT_H + 20), width)
            if box is None:
                continue
            placed.append((x, width))
            x1, y1, x2, y2 = box
            lines.append(f"{c} {(x1 + x2) / 2 / OUT_W:.6f} {(y1 + y2) / 2 / OUT_H:.6f} "
                         f"{(x2 - x1) / OUT_W:.6f} {(y2 - y1) / OUT_H:.6f}")
        cv2.imwrite(str(img_dir / f"synth_{i:05d}.jpg"), degrade(bg))
        (lab_dir / f"synth_{i:05d}.txt").write_text("\n".join(lines) + ("\n" if lines else ""))
    print(f"wrote {a.n} synthetic images")


if __name__ == "__main__":
    main()
