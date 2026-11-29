# Competition worlds and prop library

`mongla_sim_worlds` owns the catalog. It reads SDF and resources from Git object `f836cf73d64e94b5533a92309b80c11890f2017e` in `archive/pixhawk-jetson`. The installed package contains the importer and identifiers, not a second copy of the old archive or its controller. No network model resolution or legacy code execution is needed.

| `course:=` | What loads |
|---|---|
| `pool_empty` | SAUVC sloped pool shell, without props |
| `sauvc26_qualification` | Start zone and qualification gate |
| `sauvc26_final` | Start zone, final gate, orange obstacle, bump flares and balls, target mat and four drums |
| `task_navigation` | Start zone, navigation gate and flare |
| `task_localization` | Three coloured flares and their balls |
| `task_target_acquisition` | Target mat and four drums |
| `robosub26_smoke` | Flat RoboSub pool shell, without props |
| `robosub26_full` | Gate, slalom, path markers, bins, target boards, pinger bodies, octagon and resupply items |
| `rs_task_gate` | Gate and exit path marker |
| `rs_task_slalom` | Three slalom props |
| `rs_task_bins` | Bins and approach path marker |
| `rs_task_octagon` | Octagon, resupply table and items |
| `rs_task_torpedo` | Survey/repair target board and pinger body |

Run `ros2 run mongla_sim_worlds course_catalog props` for the 26 available prop identifiers, including models not placed by a stock course. Props keep their instance names, ENU poses, visible geometry, materials and collision shapes. The default importer fixes every prop at its authored rest pose. [Opt-in RoboSub articulation](#opt-in-robosub-articulation) preserves selected gate and slalom joints; loose-object pickup, buoyant balls and pinger signals are not modeled. The archived water surface mesh, marine snow, FX sidecars, command systems, vehicle, DVL and buoyancy systems are not loaded. The retained swirled floor material is not a physics or image model of dynamic caustics. These are competition-inspired archived layouts, not official certification of dimensions, rules or optical conditions.

The modern plant is composed once. It keeps the archive vehicle's X/Y and orientation for named courses; apply the current profile's normal spawn Z independently so stock SITL admission stays meaningful. Do not change pressure or arm guards to rescue a course. The `gate` and `control` regression starts preserve their previous geometry, lighting, spawn and scoring. The fixture does not accept a competition layout.

## Opt-in RoboSub articulation

```bash
ros2 launch mongla_sim_bringup sim.launch.py profile:=pool_drive \
  course:=robosub26_full articulated_props:=true run_seconds:=6
```

The full course and `rs_task_gate` / `rs_task_slalom` admit only the anchored, limited gate and slalom mechanisms. Their pinned SDF retains inertials, collisions, world anchors, three gate revolute joints (two signs and a divider), and three universal joints per slalom instance. The importer verifies that every link reaches a fixed world anchor through a cycle-free joint chain. No legacy plugins or second plant are executed. Other props remain static. Unsupported courses reject the opt-in rather than silently returning a static layout.

DART validation used **1 N·m for 0.2 s at 5 ms steps** on the divider and one pipe axis in each of the three slalom instances, with gravity disabled to isolate the mechanics. The divider moved 0.130 rad and returned to 0.00045 rad after release. Each selected slalom axis reached its authored 1.20 rad stop and stayed there in the absence of gravity and spring return. Measured anchor drift was below 0.001 m. The omitted-load control produced no motion and correctly failed the same motion criterion. The installed full course also finished six simulated seconds with the four mechanisms admitted. Local evidence: `.local/articulation-install.MunXuT/`. This does not establish wet deflection, boat/prop contact, sign-hinge response, or both slalom axes' responses. Keep the static mode as the regression default.

Loose-object motion, pinger observations, optical effects and competition scoring are still separate behavior ports. Firing mechanisms and physical payload commands are not part of this world import.

## Provenance and redistribution

`course.json` records named prop placements, the original start and SHA-256 of each archive input. `assets.json` adds the installed URDF and final assembled world hashes. `.local/pool-run.*` contains the staged data; those assets and rendered captures are not release files by default. `model://` dependencies resolve only to pinned PNGs and the two pinned fixture OBJ meshes admitted by the importer. The pinned archive includes a notice for Microsoft Fluent Emoji under `models/robosub_textures/emoji/LICENSE`; that notice does not certify all composites, other artwork or the course package. Complete the rights and attribution review before bundling binaries, exact CAD, images or competition media. Keep the remote archive immutable.

## Verification

- The archive test suite checks inventory, all 13 staged layouts and all 26 prop models. It compares placements to the pinned inputs, verifies localized resource hashes and rejects noncatalog IDs, remote resources and sensors. A missing archive skips the archive-dependent tests; it is not a verified checkout.
- On 2026-11-29, thirteen installed `profile:=pool_drive run_seconds:=4` launches completed in serial with 80 samples each, all seven joint columns present, all demands zero, both ROS image streams and four Gazebo captures per run. Local evidence: `.local/competition-sweep.518cD6/`. This is **layout load and idle sensor** coverage, not thirteen firmware runs or perception missions.
- Opened whole-course RoboSub and SAUVC views and forward/downward task views. The original overhead framing clipped the length of both pools. The overview camera was rotated to fit the long axis across the image and raised; the subsequent SAUVC qualification and full RoboSub runs show all four walls and the vehicle at their authored starts. Geometry and onboard cameras were not altered by this framing change.
- See the [operator lab rehearsal](../operator-lab.md#observed-results) for real firmware-driven motion and pipeline limitations on named courses.
