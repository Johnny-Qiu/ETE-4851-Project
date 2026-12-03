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
does not choose a stopping distance or command the robot. The completed race
runner calls it and passed7/7 native-paced QA cases (RACE.md); the standalone WASD demo
does not enable automatic braking or tape detection.

Checks: shared-projection/frame/offset unit tests, the navigation unit suite,
native sensor pose/FOV checks, forward LiDAR self-clearance and front/rear
rendered markers 1 m and 2 m from each lens. Rendered marker rows agreed with
the shared pinhole projection within one pixel. No hardware/ROS deployment or
physical stopping-distance validation was performed.

Field markings and current native audit
======================================

`validate_field_cameras.py --port PORT --output DIR` performs a bounded native
audit on a dedicated stopped instance, stages the robot ephemerally1m from each
outer boundary, records both cameras, and restores the previous saved scene.
It never saves a scene or changes camera/plant/mesh files. It refuses an active
instance. Reports and upright PNGs are in reports/field_cameras/.

All14 checks PASS on the current Events scene: source camera fingerprints,
actual lens matrices/FOV/resolution, outer/inner visual rope meshes, no physical
rope wall, no fixture contacts, visible rope across640 image columns around
the projected rows(front218/rear173), saved-scene hash unchanged. Both images
were visually inspected. The audit transforms actual imported mesh vertices;
CoppeliaSim's internal oriented bounding-box frame can differ from shape axes.
The Events field contains both square outlines and crossing centre lines from
the supplied STL. Outer mesh extent +/-15.244m and top0.012m; inner extent
+/-7.620m and top0.006m, including builder's explicit2mm visual lift.

Those dimensions are source-asset/scenario geometry, not new field measurements.
Yellow is a visualization colour chosen by the builder; real rope colour,
diameter, grass texture and exposure need J14 footage. The separate Event2
course renders black start/turn/lane tape and concrete joints; native PNGs and
same-frame ROS lane/camera rates passed (RACE.md). Both sources retain actual
measured camera mounts and the same provisional J19 projection.

The real LaneDetector still misidentifies a transverse concrete joint as tape
in reports/race_camera_detector.json (front0.95m vs true3.83m). The failure and
Claude request remain explicit. Rendering availability does not establish real
rope/line perception accuracy or physical camera calibration. All55 original
plant calibration checks and later Nav2/race runtime tests were rerun after the
combined current scene changes; prior camera-only patch reports remain history.


Measured J19 refresh — 2026-12-02
================================

The current source supersedes the provisional camera numbers above: lens height
0.205 m, front X +0.170 m / horizon row 85, rear X -0.110 m / horizon row 114,
fx 440 px and fy 499 px at upright 640x360. Front tilt is 10.779 deg and rear
7.535 deg from those horizon/fy values. Front position and direct lens-to-edge
gap now follow camera_geometry.json; the rear tire edge still follows Johnny's
confirmed actual-wheel-envelope choice (0.0565 m lens gap from shared geometry).

CoppeliaSim natively renders square pixels. The saved native sensors render
with f=min(fx,fy); the bridge applies a centred affine crop/resample before
publishing bgr8. CameraInfo uses separate fx/fy. Ground-truth visibility uses
the calibrated horizontal AND vertical FOV, rather than assuming square pixels.
This is a pinhole approximation; lens distortion is unmeasured. The native sensor
preview is the wider render; the ROS image and saved validation PNGs are calibrated.

Camera-only patch evidence is reports/camera_mounts_j19.json. All non-camera
object poses, masses and respondable/static properties were checked unchanged.
The Events scene and URDF camera transforms were refreshed; the race scene was
rebuilt from it. Old camera/race reports remain historical. Fresh native road,
visibility, contact and rate checks are in reports/race_j19/race_course_native.json.

Native projection verification: validate_camera_projection.py rendered emissive
markers on four known camera rays across both sensors. Independent fx/fy pinhole
positions agree with calibrated pixels within 0.596 px. Evidence and images are
reports/race_j19/projection/. This verifies the rendering/conversion geometry;
it does not validate the real detector, distortion, ROS throughput or exposure.
