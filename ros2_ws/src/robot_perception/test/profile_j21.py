"""Profile J21 seam contrast and detector time on a recorded camera batch.

Run with python profile_j21.py <dated-frame-directory> on the Pi for CPU timing.
The optional detector gate is the separate test_tile_seams.py regression.
"""
import argparse
import json
from pathlib import Path
import re
import time

import numpy as np

from test_lane import CONFIG, CameraModel, LaneDetector
from robot_perception.lane import cv2

FILENAME = re.compile(r'(.+)_(front|rear)_e(\d+)_g(\d+)\.png')


def sample_contrast(gray, camera, lane):
    """Luma at a fixed seam location versus its concrete shoulders."""
    if 'image_lines' in lane:
        rows = np.arange(camera.v0, min(camera.h, int(camera.horizon_row) + 165), dtype=np.float32)
        stats = []
        for slope, at_horizon in lane['image_lines']:
            xs = at_horizon + slope * (rows - camera.horizon_row)
            valid = (xs >= 5.) & (xs < camera.w - 5.)
            u = xs[valid, None] + np.array([-4., 0., 4.], dtype=np.float32)
            v = np.repeat(rows[valid, None], 3, axis=1)
            values = cv2.remap(gray, u, v, cv2.INTER_LINEAR).astype(np.float32)
            delta = np.minimum(values[:, 0], values[:, 2]) - values[:, 1]
            stats.append(contrast_stats(delta))
        return stats
    along = np.arange(.9, 3.5, .04, dtype=np.float32)
    heading = lane['psi']
    c, s = np.cos(heading), np.sin(heading)
    rows = []
    for boundary in (lane['left'], lane['right']):
        across = np.array([boundary - .06, boundary, boundary + .06], dtype=np.float32)
        x = along[:, None] * c - across * s
        y = along[:, None] * s + across * c
        u, v = camera.ground_to_pixel(x, y)
        inside = ((u >= 1) & (u <= camera.w - 2) & (v >= camera.v0) & (v <= camera.h - 2)).all(axis=1)
        if not inside.any():
            rows.append(None)
            continue
        values = cv2.remap(gray, u.astype(np.float32), v.astype(np.float32),
                           cv2.INTER_LINEAR).astype(np.float32)[inside]
        delta = np.minimum(values[:, 0], values[:, 2]) - values[:, 1]
        rows.append(contrast_stats(delta))
    return rows


def contrast_stats(delta):
    if not len(delta):
        return None
    return {'samples': len(delta), 'median_luma_delta': float(np.median(delta)),
            'fraction_at_least_4_levels': float(np.mean(delta >= 4))}


def profile(directory, repeat):
    if cv2 is None:
        raise RuntimeError('J21 profiling requires OpenCV')
    cameras = {name: CameraModel.from_config(CONFIG, name) for name in ('front', 'rear')}
    frames = []
    for path in sorted(directory.glob('*.png')):
        match = FILENAME.fullmatch(path.name)
        if not match:
            continue
        tag, name, exposure, gain = match.groups()
        img = cv2.imread(str(path))
        if img is None or img.shape != (360, 640, 3):
            raise ValueError(f'Expected upright 640x360 image: {path}')
        camera = cameras[name]
        detector = LaneDetector(camera, tile_seams=True)
        result = detector.detect(img)
        frames.append(dict(tag=tag, camera=name, exposure=int(exposure), gain=int(gain), img=img,
                           result=result, fit=detector.last, file=path.name))
    if not frames:
        raise ValueError(f'No J21 frames in {directory}')

    references = {}
    for frame in frames:
        fit = frame['fit']
        if not fit or fit['left'] is None or fit['right'] is None:
            continue
        key = frame['tag'], frame['camera']
        old = references.get(key)
        rank = fit.get('line_support_px', 0.), frame['result']['confidence']
        if old is None or rank > (old['fit'].get('line_support_px', 0.), old['result']['confidence']):
            references[key] = frame

    detectors = {name: LaneDetector(camera, tile_seams=True) for name, camera in cameras.items()}
    camera_times = {name: [] for name in cameras}
    full_pass_times = []
    for _ in range(repeat):
        sweep = []
        for frame in frames:
            name = frame['camera']
            begin = time.perf_counter()
            detectors[name].detect(frame['img'])
            duration = (time.perf_counter() - begin) * 1000
            camera_times[name].append(duration)
            sweep.append(duration)
        full_pass_times.append(float(np.mean(sweep)))

    rows = []
    for frame in frames:
        name = frame['camera']
        reference = references.get((frame['tag'], name))
        gray = cv2.cvtColor(frame['img'], cv2.COLOR_BGR2GRAY)
        ground = gray[cameras[name].v0:]
        details = {k: frame[k] for k in ('file', 'tag', 'camera', 'exposure', 'gain', 'result')}
        details['contrast_reference'] = reference['file'] if reference else None
        details['left_right_contrast'] = sample_contrast(gray, cameras[name], reference['fit']) if reference else None
        details['ground_clipped_fraction'] = float(np.mean((ground <= 3) | (ground >= 252)))
        rows.append(details)
    timing = {name: {'mean_ms': float(np.mean(values)), 'p95_ms': float(np.percentile(values, 95))}
              for name, values in camera_times.items() if values}
    average = float(np.mean(full_pass_times))
    return dict(frames=rows, detector_timing=timing, aggregate_detector_frames_per_s=1000 / average,
                scope='Detector CPU only. Contrast uses fixed fitted seam locations per pose and camera across the sweep.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('frames', type=Path)
    parser.add_argument('--repeat', type=int, default=15)
    args = parser.parse_args()
    if args.repeat < 1:
        parser.error('--repeat must be positive')
    print(json.dumps(profile(args.frames, args.repeat), indent=2))
