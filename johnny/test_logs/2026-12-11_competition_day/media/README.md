# Grass-filter video (presentation)

`grass_filter_side_by_side.mp4` (20 s, 2x speed) and `grass_filter_still.png`: the Hunter driving on the competition
grass, 2026-12-10 23:19:59-23:20:39 (bag `j30_20261210_225952`, seconds 1205-1245 from its start; private archive
`data/2026-12-11_competition_archive/bags_zst/`).

- **Left:** the raw LiDAR scan and the "robots" the tracker made from it: the LiDAR is rigidly mounted ~16 cm up with no
  suspension, so on grass bumps the scan plane tilts into the ground and draws a ring of grass ~4-5 m ahead. The tracker
  turned it into **36 "robots" on average**, and the Hunter (no filter that night) chased them.
- **Right:** the same scans through the IMU-aided scan filter (`robot_perception/scan_filter.py`, built that night, on the
  car from 12-11 as `/scan_filtered`): the predicted ground ring and blinking grass clumps are removed (orange); the tracker
  then sees **3.5 "robots" on average** (-90 %).

Honest labelling: both panels are an **offline replay of the recorded scans** with the car's own filter and tracker code
(`johnny/diagnostics/grass_filter_replay.py`, tracker settings of the 12-10 Hunter line). The 12-10 bag has no IMU topic,
so the filter's ground ring comes from its scan fit alone; on the car it also used the IMU tilt for bumps. Rebuild:
`python johnny/diagnostics/grass_filter_replay.py <bag dir> 1205 1245 out.mp4`.
