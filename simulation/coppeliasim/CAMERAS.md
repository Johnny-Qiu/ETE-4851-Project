Camera lens positions and projection
===================================

`build_scene.py` loads `johnny/config/camera_geometry.json` and
`simulation/coppeliasim/config/camera_mounts.json`. The former remains owned by
the real-car side; it is read without editing. `--camera-geometry` and
`--camera-mounts` can select alternate explicit inputs. Invalid/missing inputs
fail rather than falling back to the old 10-degree / 70-degree placeholders.

Johnny's December 1 tape measurements, in base_link (metres):

| Lens | X | Y | Z | Down pitch | HFOV |
|---|---:|---:|---:|---:|---:|
| Front | +0.165 | 0 | 0.2032 | 6.76 degrees | 61.30 degrees |
| Rear | -0.110 | 0 | 0.2032 | 11.51 degrees | 61.30 degrees |

The height is exactly 8 inches. Pitches are derived from the shared horizon
rows (front 116, rear 70), image height 360 and focal length 540 px. HFOV is
`2*atan(640/(2*540))`, consistent with that same focal length. Output images are
upright 640x360. Focal length/FOV remain **provisional until J19**; these are
configured simulation projections, not new physical calibration results.

The saved AGV scene, CAD manifest and URDF camera transforms are synchronized.
`update_camera_mounts.py` can patch an existing stopped calibrated AGV scene
without rebuilding its plant. It verifies every non-camera object pose and
every shape's mass/static/respondable properties remain unchanged, then restores
the previously open saved scene. Its report records before/after scene hashes.
Earlier plant/runtime reports remain historical evidence for their recorded
scene hashes; full Nav2/native calibration was not rerun for this camera patch.

Tire edges and tape braking
==========================

Johnny confirmed that the rear lens is 11 cm behind center and the **actual tire
edge** defines clearance. The conflicting 22 cm gap is discarded. The measured
robot wheelbase/radius give rear edge X=-0.1665 m, so the rear lens-to-edge gap
is 0.0565 m. The standalone original CAD has a 230 mm wheelbase and its actual
mesh rear edge is -0.1689405 m; its embedded calculator uses its own 0.0589405 m
gap. No body length or wheelbase was stretched to accommodate the rejected gap.
The front gap is zero from Johnny's direct lens/front-edge measurement; the
standalone CAD tire outline differs from that tape measurement by about 4 mm.

`robot_navigation.race_braking` provides the pure brake calculation:

```
camera_trigger_m = stopping_distance_m + lens_to_edge_m + clearance_margin_m
edge_to_tape_m = tape_distance_m - lens_to_edge_m
brake = tape_distance_m <= camera_trigger_m
```

`tape_distance_m` remains lens-referenced, as published by the lane detector.
Adding the gap to that measured distance would delay braking incorrectly.
Choose the camera facing travel and a stopping distance for the current
speed/surface. Missing/nonfinite/negative gap inputs are rejected. This helper
does not choose a stopping distance or command the robot. The race runner is
still an Open task and must call this helper; the standalone WASD demo likewise
does not enable automatic braking or tape detection.

Checks: shared-projection/frame/offset unit tests, the navigation unit suite,
native sensor pose/FOV checks, forward LiDAR self-clearance and front/rear
rendered markers 1 m and 2 m from each lens. Rendered marker rows agreed with
the shared pinhole projection within one pixel. No hardware/ROS deployment or
physical stopping-distance validation was performed.
