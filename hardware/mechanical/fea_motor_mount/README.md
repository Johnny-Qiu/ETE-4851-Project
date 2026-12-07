# V5 Motor Mount — FEA record

## 30-second summary (what to say)
"I ran a linear-static FEA of the 3D-printed ASA motor mount for the 50:1 tug motor. Worst case was gearbox-limit stall
torque (2.45 N·m) plus a 10 g bump on the motor. Bolts were modelled as clamped washer footprints and the rest of the
extrusion contact as compression-only. Because it's an FDM part, I modelled solid walls with soft infill, took the layer
orientation from the G-code, and checked the stress that pulls layers apart separately from von Mises. Peak is about
13 MPa von Mises and 6 MPa across the layers, at the lower edge of the 2 mm flange. Against roughly 40 / 20 MPa
strength that's a safety factor of about 3, with deflection under 0.4 mm."

## Software
- Custom Python voxel FEA (numpy, scipy sparse, pyamg), script `fea.py`. It is not a commercial, validated code.
- Elements: 8-node trilinear hexahedra (bricks) on a 0.5 mm voxel grid made from the STL. 138,436 elements and about
  480,000 DOF.
- Solver: conjugate gradient with an algebraic-multigrid preconditioner (rigid-body modes as near-nullspace). The
  outer loop handles contact.
- Why this approach: only an STL existed and there was no FEA licence. Voxel meshing works on any watertight STL, and
  it's the standard method in topology optimisation and micro-CT bone FEA.
- Checks done: reactions balance the applied load exactly (18.64 N); model mass 11.7 g vs slicer 10.8 g; screw bearing
  stress matches a hand calc (about 4 MPa).
- Not done: a benchmark against a textbook beam, and a mesh-convergence run. A SolidWorks cross-check is recommended.

## How this differs from typical structural FEA
| Typical structural (steel/concrete) | This part |
|---|---|
| Isotropic, homogeneous material | FDM print: solid walls + 15 % infill, and about half the strength across layers |
| Von Mises vs yield | Von Mises **plus** normal stress across the layers (build direction from the G-code) |
| Body-fitted tet/shell/beam mesh | Voxel bricks: stair-stepped surfaces, so corner stresses are approximate |
| Fixed supports | Clamped bolt footprints + compression-only contact (the part can lift off the extrusion) |
| Pressure / line loads | Remote load through a distributing coupling (RBE3) on the 6 motor screw bosses |
| Code loads (dead, live, wind) with code safety factors | Drivetrain physics (stall torque, shock g) with SF 3–4 for printed plastic |
| Yield-based metals | Polymer issues outside linear static: creep, heat, fatigue, delamination |

## Geometry (STL coordinates, mm; +Z up on the robot)
- 2020 extrusion occupies x [−20, 0], z [−20.8, −0.8], running along Y. The mount sits on its top face (z = −0.8) and
  side face (x = 0).
- Chassis bolts are M5 into T-nuts. Top: (−9.66, −25.19) and (−10.0, 9.0). Side: y = 11.07, z = −10.8.
- Motor flange is **2.0 mm** thick (measured in the STL and confirmed by the G-code), tilted 15° about Z.
- Motor screws: 6 × M3 on a Ø31 mm bolt circle. Motor-side face centre is about (17.17, 6.68, 18.5).
- Motor axis direction is (−0.259, 0.966, 0); the body is on the + side and is cantilevered with no rear support.
- Motor centre of mass (assumed 30 mm from the face) is about (9.4, 35.7, 18.5).
- Print orientation: lying on the big diagonal rib face. Build direction in STL coordinates is (0, 0.683, −0.731).
  Settings: PolyMaker ASA, 3 walls, 15 % adaptive cubic infill, 0.2 mm layers.

## Material (ASA; generic values, check the PolyMaker datasheet)
- E = 2200 MPa, ν = 0.35, ρ = 1.04–1.07 g/cm³.
- Strength about 40 MPa in the layer plane and about 20 MPa across layers (assumed).
- In the model, the outer 1.3 mm (3 walls) is solid and the interior is infill at 5 % of E. The 5 % is an estimate for
  15 % cubic infill.
- ASA heat deflection is about 95 °C, which is fine for a hot stalled motor.

## Constraints (boundary conditions)
1. Each M5 bolt: a Ø10 mm washer/T-nut footprint on the extrusion-contact face, fixed in all 3 DOF. This represents
   bolt clamp plus friction.
2. The rest of the bottom and side contact faces: frictionless and **compression-only**. Solved iteratively: release
   nodes in tension, re-engage nodes that penetrate. Two cases stopped at the 15-iteration cap.
3. No other supports. The extrusion is treated as rigid.

## Loads
- Motor: Pololu 37D 24 V 50:1. Stall is about 2.35 N·m at 25.2 V (6S full). Gearbox limits: 1.0 N·m continuous,
  2.45 N·m instantaneous.
- Load transfer: a distributing coupling (RBE3, equal weights) over the material within 3.3 mm of each of the 6 M3
  holes, through the flange thickness. Net force and moment are exact and the patch is not stiffened.

| Case | Load |
|---|---|
| A+ / A− | ±2450 N·mm about the motor axis (stall, both directions) |
| B | 10 g on a 0.19 kg motor: 18.6 N downward at the CG, which is 30 mm out from the face |
| C+ / C− | A± and B combined (worst case) |

The axle's 3.75:1 reduction comes after the motor, so it doesn't load the mount. A double cardan puts almost no side
load on the motor shaft, so the driveshaft was ignored.

## Results (stresses in MPa, averaged over a 1 mm sphere at each hotspot)
| Case | von Mises | Across-layer tension | CG deflection | Flange tilt |
|---|---|---|---|---|
| A± | about 8 | about 3–5 | 0.25 mm | 0.47° |
| B | about 6 | about 3.5 | 0.20 mm | 0.33° |
| C+ | **about 13** | about 5 | 0.40 mm | 0.59° |
| C− | about 11 | **about 6** | 0.18 mm | 0.54° |

- Single-voxel corner peaks reach about 20 MPa. These come from stair-stepping and singular corners.
- The hotspot is the flange's lower edge under the bottom two M3 screws, where it meets the block.
- Safety factor is about 3 on both checks. If the coarse mesh under-reads bending by 2×, it is about 1.5.
- Measured tug load (15 lbf) is about 20 % of this worst case.

## Limitations
- Linear static only: no creep, fatigue or thermal effects.
- Stiffness is modelled the same in every direction; only the strength check uses the layer direction.
- Infill is smeared into a uniform soft material.
- Only 4 linear bricks through the 2 mm flange; this is stiff in bending, so stress is likely under-read by 10–30 %+.
- Screw threads, clamp preload and the motor's own stiffness are not modelled. Material values are generic.

## Doing it yourself in SolidWorks Simulation
1. **Geometry**
   - Best: use the native CAD body.
   - Otherwise import the STL as a solid body (Open → STL → Options → Import as: Solid Body, units mm).
   - Faceted bodies mesh, but slowly.
2. **Study:** New Study → Static. Simulation needs the Premium or Simulation add-in (student licences include it).
3. **Material:** custom ASA with E 2200 MPa, ν 0.35, density 1070 kg/m³, tensile 40 MPa, yield 35 MPa.
   - For a layer-aware check, use Linear Elastic Orthotropic with a reference coordinate system whose Z is the build
     direction (0, 0.683, −0.731).
   - SolidWorks can't model infill; solid is fine for a first pass and slightly under-reads wall stress.
4. **Split lines:** draw Ø10 mm circles around each M5 hole on the contact faces and around each M3 hole on the
   motor-side face (Ø7 mm). These give the fixtures and loads exact patches.
5. **Fixtures**
   - Fixed Geometry on the 3 washer patches. Alternatively use Connections → Bolt → Foundation Bolt to a virtual wall.
   - Connections → Contact Set → **Virtual Wall** (rigid, no friction) on the remaining bottom and side contact faces.
     This is the compression-only support.
6. **Loads**
   - Reference coordinate system at the motor axis: origin at the face centre, Z along (−0.259, 0.966, 0).
   - External Loads → Remote Load/Mass → Load/Mass on the 6 M3 patches, connection type **Distributed** (equivalent
     to RBE3).
   - Case A: Moment 2450 N·mm about that Z. Run + and −.
   - Case B: Remote Mass 0.19 kg at (9.4, 35.7, 18.5), plus Gravity −98.1 m/s² in Z (10 g).
   - Case C: both together. The Load Case Manager runs all five.
7. **Mesh**
   - Curvature-based, high quality (2nd-order tets). Global size about 1.5 mm.
   - Mesh Control 0.4–0.5 mm on the flange and the flange-to-block edge, giving at least 4 elements through the 2 mm.
8. **Convergence:** halve the local mesh size and re-run until the hotspot stress changes by less than 10 %. Ignore
   single-element peaks at sharp re-entrant corners (stress singularities).
9. **Results**
   - von Mises and a Factor of Safety plot (max von Mises, limit 40 MPa).
   - Normal stress SZ in the build-direction coordinate system, compared to about 20 MPa: that's the layer-separation
     check.
   - Displacement at the motor CG.
10. **Expect:** von Mises about 10–15 MPa and layer stress about 5–8 MPa at the flange lower edge, CG deflection
    0.2–0.4 mm. If SolidWorks reads noticeably higher at the flange, trust it over the voxel model (finer, curved
    elements).
