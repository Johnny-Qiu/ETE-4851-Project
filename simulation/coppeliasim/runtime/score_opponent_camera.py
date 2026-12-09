"""Score the C4 saved-frame range sweep with the opt-in ROS node's CPU backend."""
import argparse
import hashlib
import json
import os
import sys
from collections import defaultdict
from pathlib import Path

import cv2

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'ros2_ws/src/robot_perception'))
from robot_perception.opponent_detector import CameraProjection, YoloOpponentDetector


def iou(a, b):
    w = max(0., min(a[2], b[2]) - max(a[0], b[0]))
    h = max(0., min(a[3], b[3]) - max(a[1], b[1]))
    area_a = (a[2] - a[0]) * (a[3] - a[1])
    area_b = (b[2] - b[0]) * (b[3] - b[1])
    return w*h / (area_a + area_b - w*h) if w*h else 0.


def predictions(detector, frame, projection=None):
    boxes = []
    for box in detector.infer(frame):
        record = dict(xyxy=list(box.xyxy), label=box.label, confidence=float(box.confidence))
        if projection is not None:
            # Stationary fixture, evaluated at time zero just as an image callback would be.
            record['ground_measurement'] = projection.measure(box, 0.)
        boxes.append(record)
    return boxes


def read_frame(path):
    frame = cv2.imread(str(path))
    if frame is None:
        raise ValueError(f'Cannot decode {path}')
    return frame


def check_backend(detector, dataset):
    # A held-out labeled photo distinguishes a working backend from one returning no boxes.
    for annotation in sorted((dataset / 'labels/val').glob('*.txt')):
        labels = annotation.read_text().splitlines()
        if labels:
            break
    else:
        raise ValueError(f'No labeled validation photo in {dataset}')
    image = next((dataset / 'images/val').glob(annotation.stem + '.*'))
    frame = read_frame(image)
    h, w = frame.shape[:2]
    truth = []
    for line in labels:
        _, x, y, bw, bh = map(float, line.split())
        truth.append([(x-bw/2)*w, (y-bh/2)*h, (x+bw/2)*w, (y+bh/2)*h])
    boxes = predictions(detector, frame)
    overlap = max((iou(b['xyxy'], gt) for b in boxes for gt in truth), default=0.)
    if overlap < .5:
        raise ValueError(f'Positive control {image.name} failed: best IoU {overlap:.3f}')
    return dict(image=image.name, boxes=boxes, best_iou=overlap)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('manifest', 'weights', 'dataset', 'output'):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    detector = YoloOpponentDetector(str(args.weights), confidence=.25, imgsz=640)
    control = check_backend(detector, args.dataset)
    groups = defaultdict(lambda: dict(frames=0, hits=0, false_boxes=0))
    rows = []
    manifest = json.loads(args.manifest.read_text(encoding='utf-8'))
    cameras = {name: CameraProjection.from_config(ROOT / 'johnny/config', name)
               for name in ('front', 'rear')}
    for rec in manifest['records']:
        boxes = predictions(detector, read_frame(args.manifest.parent / rec['image']), cameras[rec['camera']])
        truth = rec['bbox_xyxy']
        overlap = max((iou(b['xyxy'], truth) for b in boxes), default=0.) if truth else 0.
        hit = overlap >= .5
        counts = groups[rec['range_m']]
        counts['frames'] += 1
        counts['hits'] += int(hit)
        counts['false_boxes'] += len(boxes) - int(hit)
        rows.append(dict(**rec, predictions=boxes, hit=hit, best_iou=overlap))
    summary = [dict(range_m=r, **g) for r, g in groups.items()]
    report = dict(job=os.getenv('SIMQ_JOB'), capture_job=manifest['queue_job'], weights=args.weights.name,
                  sha256=hashlib.sha256(args.weights.read_bytes()).hexdigest(),
                  confidence=.25, imgsz=640, device='cpu', iou_threshold=.5,
                  positive_control=control, summary=summary, records=rows)
    args.output.write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
    print(json.dumps(summary))


if __name__ == '__main__':
    main()
