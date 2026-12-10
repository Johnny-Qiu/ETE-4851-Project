# Hunter cameras (match2d hunter_cameras via camera_gate), 200 paired seeds 9000-9199, LiDAR 12 m

    python bench.py simulation/match2d OUT 9000 200 off,cam12,cam8 tall 12

## tall Evader (this run, tall_9000.jsonl)
('tall', 12.0) n=200 off wins 91
  cam12: wins 91/200  gained 0 lost 0  p=1.000  mean time to win (both won) 82.4 vs off 82.4  cam tracks 0
  cam8: wins 91/200  gained 0 lost 0  p=1.000  mean time to win (both won) 82.4 vs off 82.4  cam tracks 0

## typical Evader (earlier partial run, typical_9000.jsonl)
('typical', 12.0) n=200 off wins 91
  cam12: wins 91/200  gained 0 lost 0  p=1.000  mean time to win (both won) 82.5 vs off 82.5  cam tracks 0
  cam8: wins 86/190  gained 0 lost 0  p=1.000  mean time to win (both won) 82.3 vs off 82.3  cam tracks 0

Camera-gate counts over the tall cam12 runs: lidar 1003, open_dropped 1113, occluded 46, hidden 0 -> 0 camera tracks in all 600 runs (gate needs confirm_s of repeated occluded detections; at 1 Hz per camera, 12 m, 20 % misses the Hunter almost never keeps a hidden Evader in view long enough).

## Rerun with camera_gate confirm_s 2.5 s (johnny/dev 42390b3), cam12 only, same seeds 9000-9199, off arms reused
('tall', 12.0) n=200 off wins 91
  cam12: wins 93/200  gained 2 lost 0  p=0.500  mean time to win (both won) 82.4 vs off 82.4  cam tracks 63
('typical', 12.0) n=200 off wins 91
  cam12: wins 93/200  gained 2 lost 0  p=0.500  mean time to win (both won) 82.5 vs off 82.5  cam tracks 54
Gate counts cam12 v2: tall lidar 1007 / open_dropped 879 / occluded 42 / far 237 / hidden 0 / two_robots 0, 63 ticks adding a camera track in 7 runs; typical lidar 985 / open_dropped 870 / occluded 32 / far 231 / hidden 0, 54 ticks in 6 runs.
