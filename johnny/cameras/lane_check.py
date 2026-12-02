"""Run the Event 2 lane detector on saved frames or a video (no ROS) and write overlays.

    python3 lane_check.py --camera front frame1.jpg frame2.jpg
    python3 lane_check.py --camera rear clip.mp4 --every 5

Input must be the upright 640x360 image the camera node publishes (dashboard snapshots are). Prints the /race/lane
fields per frame; overlays go next to the input as *_lane.jpg (video: <name>_lane/NNNN.jpg).
Overlay: green = lane lines, blue = lane centre, red = tape, grey = top of the ground region used.
"""
import argparse
import sys
from pathlib import Path

import cv2

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'ros2_ws' / 'src' / 'robot_perception'))
from robot_perception.lane import CameraModel, LaneDetector  # noqa: E402


def fmt(r):
    t = '-' if r['tape_distance_m'] is None else f"{r['tape_distance_m']:.2f}"
    return (f"offset {r['lateral_offset_m']:+.3f} m  heading {r['heading_err_rad'] * 57.2958:+.1f} deg  "
            f"width {r['lane_width_m']:.2f} m  conf {r['confidence']:.2f}  tape {t}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('files', nargs='+')
    ap.add_argument('--camera', choices=['front', 'rear'], required=True)
    ap.add_argument('--config', default=str(ROOT / 'johnny' / 'config'))
    ap.add_argument('--focal', type=float, default=None, help='override focal_length_px (J19)')
    ap.add_argument('--every', type=int, default=1, help='video: process every Nth frame')
    a = ap.parse_args()
    det = LaneDetector(CameraModel.from_config(a.config, a.camera, focal_px=a.focal))
    for name in a.files:
        p = Path(name)
        cap = cv2.VideoCapture(str(p))
        frames = []
        if p.suffix.lower() in ('.jpg', '.jpeg', '.png'):
            frames = [(0, cv2.imread(str(p)))]
            out_dir = None
        else:
            out_dir = p.with_name(p.stem + '_lane')
            out_dir.mkdir(exist_ok=True)
        i = 0
        while True:
            if frames:
                k, img = frames.pop()
            elif out_dir is not None:
                ok, img = cap.read()
                if not ok:
                    break
                k, i = i, i + 1
                if k % a.every:
                    continue
            else:
                break
            if img is None:
                print(f'{p}: cannot read')
                break
            if img.shape[:2] != (360, 640):
                img = cv2.resize(img, (640, 360), interpolation=cv2.INTER_AREA)
            r = det.detect(img)
            print(f'{p.name}#{k}: {fmt(r)}')
            dst = (out_dir / f'{k:04d}.jpg') if out_dir else p.with_name(p.stem + '_lane.jpg')
            cv2.imwrite(str(dst), det.draw(img))
            if out_dir is None:
                break


if __name__ == '__main__':
    main()
