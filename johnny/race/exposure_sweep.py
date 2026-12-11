#!/usr/bin/env python3
"""Event 2 camera exposure sweep (never drives). Car parked on the race lane, cameras running (start_all / start_cameras_wide).

For each exposure/gain pair: set it live on both N60s with v4l2-ctl, wait for fresh frames, grab N frames per camera from
/camera_wide/<cam>/image_raw/compressed, run the real tile-seam LaneDetector on each, and report mean confidence, offset
spread, how often it detected, and the clipped fraction (the detector fails closed above 2 % of road pixels >= 252).
At the end it restores the starting settings and prints the best pair + the exact start line to use.

    python3 johnny/race/exposure_sweep.py                      # default sweep
    python3 johnny/race/exposure_sweep.py --pairs 30:30 50:30 75:30 100:30 50:60
"""
import argparse, json, subprocess, time
from pathlib import Path
import cv2, numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

REPO = Path.home() / 'ETE-4851-Project'
DEV = {'front': '/dev/v4l/by-id/usb-webcamvendor_NexiGo_N60_FHD_Webcam_Audio_Apr_21_2023-20:00:20-N60-video-index0',
       'rear': '/dev/v4l/by-id/usb-webcamvendor_NexiGo_N60_FHD_Webcam_Audio_Sep_8_2023-18:48:27-N60-video-index0'}


def ctl(dev, **kv):
    args = ['v4l2-ctl', '-d', dev]
    for k, v in kv.items():
        args += ['-c', f'{k}={v}']
    subprocess.run(args, check=False, capture_output=True)


def read_ctl(dev):
    out = subprocess.run(['v4l2-ctl', '-d', dev, '-C', 'auto_exposure,exposure_time_absolute,gain,brightness'],
                         capture_output=True, text=True).stdout
    return dict(l.split(': ') for l in out.strip().splitlines() if ': ' in l)


class Grab(Node):
    def __init__(self):
        super().__init__('exposure_sweep')
        self.frames = {'front': [], 'rear': []}
        self.want = 0
        for cam in self.frames:
            self.create_subscription(CompressedImage, f'/camera_wide/{cam}/image_raw/compressed',
                                     lambda m, c=cam: self.cb(c, m), qos_profile_sensor_data)

    def cb(self, cam, m):
        if len(self.frames[cam]) < self.want:
            img = cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_REDUCED_COLOR_2)
            if img is not None:
                self.frames[cam].append(img)

    def grab(self, n, timeout=8.):
        self.frames = {'front': [], 'rear': []}
        self.want = n
        t = time.time()
        while min(len(v) for v in self.frames.values()) < n and time.time() - t < timeout:
            rclpy.spin_once(self, timeout_sec=.1)
        self.want = 0
        return self.frames


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pairs', nargs='*', default=['20:30', '35:30', '50:30', '75:30', '100:30', '50:15', '50:60'],
                    help='exposure_time_absolute:gain (exposure in 100 us units: 100 = 10 ms)')
    ap.add_argument('--frames', type=int, default=15)
    ap.add_argument('--settle', type=float, default=1.5)
    ap.add_argument('--save', default='', help='folder to save one frame per setting (optional)')
    a = ap.parse_args()
    from robot_perception.lane import CameraModel, LaneDetector
    det = {c: LaneDetector(CameraModel.from_config(str(REPO / 'johnny/config'), c), tile_seams=True) for c in DEV}
    start = {c: read_ctl(DEV[c]) for c in DEV}
    print('start settings:', json.dumps(start))
    rclpy.init()
    node = Grab()
    rows = []
    try:
        for pair in a.pairs:
            exp, gain = (int(x) for x in pair.split(':'))
            for c in DEV:
                ctl(DEV[c], auto_exposure=1)
                ctl(DEV[c], exposure_time_absolute=exp, gain=gain)
            time.sleep(a.settle)
            node.grab(3, timeout=3.)            # flush frames taken before the change
            fr = node.grab(a.frames)
            res = {}
            for c, imgs in fr.items():
                confs, offs, clip, mean = [], [], [], []
                for img in imgs:
                    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
                    cm = det[c].cam
                    road = g[cm.v0:min(cm.h, int(cm.horizon_row) + 165)]
                    clip.append(float(np.mean(road >= 252)))
                    mean.append(float(road.mean()))
                    out = det[c].detect(img)
                    confs.append(out['confidence'])
                    if out['confidence'] > 0:
                        offs.append(out['lateral_offset_m'])
                res[c] = dict(n=len(imgs), conf=float(np.mean(confs)) if confs else 0., hit=float(np.mean([x > 0 for x in confs])) if confs else 0.,
                              off_sd=float(np.std(offs)) if len(offs) > 1 else None, off=float(np.mean(offs)) if offs else None,
                              clip=float(np.max(clip)) if clip else None, road_mean=float(np.mean(mean)) if mean else None)
                if a.save and imgs:
                    Path(a.save).mkdir(parents=True, exist_ok=True)
                    cv2.imwrite(str(Path(a.save) / f'{c}_e{exp}_g{gain}.png'), imgs[-1])
            score = sum(r['hit'] * r['conf'] for r in res.values()) - sum(5 * max(0., (r['clip'] or 0) - .01) for r in res.values())
            rows.append((score, exp, gain, res))
            print(f'exp {exp:4d} gain {gain:3d} | ' + ' | '.join(
                f"{c}: hit {r['hit']*100:3.0f}% conf {r['conf']:.2f} off {r['off'] if r['off'] is None else round(r['off'], 2)} "
                f"sd {r['off_sd'] if r['off_sd'] is None else round(r['off_sd'], 3)} clip {r['clip']*100 if r['clip'] is not None else -1:4.1f}% "
                f"mean {r['road_mean'] or 0:3.0f}" for c, r in res.items()), flush=True)
    finally:
        for c in DEV:      # restore the starting settings
            s = start[c]
            ctl(DEV[c], auto_exposure=str(s.get('auto_exposure', '1')).split()[0])
            if 'exposure_time_absolute' in s:
                ctl(DEV[c], exposure_time_absolute=str(s['exposure_time_absolute']).split()[0])
            ctl(DEV[c], gain=str(s.get('gain', 30)).split()[0], brightness=str(s.get('brightness', 128)).split()[0])
        node.destroy_node()
        rclpy.shutdown()
    best = max(rows)
    print(f'\nBEST: exposure {best[1]} gain {best[2]} (score {best[0]:.2f}); settings restored to the start values.')
    print(f'Use it: stop the cameras, then  EXPOSURE={best[1]} GAIN={best[2]} bash ~/ETE-4851-Project/johnny/start_all.sh')


if __name__ == '__main__':
    main()
