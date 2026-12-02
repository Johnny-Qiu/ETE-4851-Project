#!/usr/bin/env python3
"""Save one frame per MJPEG size from each N60 camera, stacked into one image to compare field of view.

    python3 snapshot_sizes.py            # writes ~/logs/fov_compare.jpg
Stop all camera scripts first (the cameras can only be opened by one program at a time).
Every frame is scaled to the same width, so a wider field of view shows up as things looking SMALLER.
"""
import glob
import os
import cv2
import numpy as np

SIZES = [(640, 480), (1024, 576), (1280, 720), (1920, 1080)]
OUT_W = 640
CAMS = {'front': '*Apr_21_2023*index0', 'rear': '*Sep_8_2023*index0'}  # front = LiDAR end (2026-12-02)


def grab(dev, w, h):
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    if not cap.isOpened():
        return None
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
    frame = None
    for _ in range(15):                     # let the camera settle after a mode change
        ok, f = cap.read()
        if ok:
            frame = f
    cap.release()
    return frame


rows = []
for name, pattern in CAMS.items():
    devs = glob.glob('/dev/v4l/by-id/' + pattern)
    if not devs:
        print(f'{name}: not connected'); continue
    tiles = []
    for w, h in SIZES:
        f = grab(devs[0], w, h)
        if f is None:
            print(f'{name} {w}x{h}: could not open (camera busy?)'); f = np.zeros((h, w, 3), np.uint8)
        print(f'{name} {w}x{h}: got {f.shape[1]}x{f.shape[0]}')
        t = cv2.resize(f, (OUT_W, round(OUT_W * f.shape[0] / f.shape[1])))
        cv2.putText(t, f'{name} {w}x{h}', (10, 35), cv2.FONT_HERSHEY_SIMPLEX, 1.1, (0, 0, 0), 5)
        cv2.putText(t, f'{name} {w}x{h}', (10, 35), cv2.FONT_HERSHEY_SIMPLEX, 1.1, (0, 255, 255), 2)
        tiles.append(t)
    hmax = max(t.shape[0] for t in tiles)
    tiles = [cv2.copyMakeBorder(t, 0, hmax - t.shape[0], 0, 4, cv2.BORDER_CONSTANT) for t in tiles]
    rows.append(np.hstack(tiles))
if rows:
    out = os.path.expanduser('~/logs/fov_compare.jpg')
    os.makedirs(os.path.dirname(out), exist_ok=True)
    cv2.imwrite(out, np.vstack(rows), [cv2.IMWRITE_JPEG_QUALITY, 85])
    print('Saved', out)
