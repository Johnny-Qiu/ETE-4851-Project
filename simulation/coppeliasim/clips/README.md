# Demo clips (Event 3 Hunter)

`record.sh <sim-host> <scenario.json> <out.mp4>` runs one `event_match.py` match while `capture.py` films it
(1280x720, 10 fps of sim time, camera follows both cars), then `encode.py` edits it: 6x until 1:00, 3x until the
Evader flees, real time after, result held 15 s. `encode.py` expects a scenario with `deploy_points`
(e.g. `runtime/hunter_demo_post_hide.json`, branch sim/event3).

Demo only: rendering slows the sim below real time, so the harness timing gate fails. Finished videos go in
`simulation/match2d/videos/`.