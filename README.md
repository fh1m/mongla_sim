# Mongla_Sim

Mongla_Sim is the independent ROS 2 simulator for testing the seven-thruster Mongla AUV before pool trials. It owns the Gazebo pool, vehicle model, sensors and a virtual board that runs production Hengla control code. The production Mongla autonomy stack starts separately and attaches over explicit local interfaces. Standalone SITL has demonstrated normal operator control; full mission qualification, hardware-in-the-loop and wet calibration are not yet verified.

> **Development preview, not v1.** Use this for board-free integration, operator rehearsal and regression testing. The detection-driven mission and post-disarm surfacing gates have not passed. See [known issues](docs/known-issues.md) and [where the simulator falls short](docs/designs/preview-gap-audit.md).

## Workspace packages

| Package | Responsibility |
|---|---|
| `mongla_description` | Canonical model, xacro, meshes and seven named rotor joints |
| `mongla_sim_worlds` | Pinned SAUVC/RoboSub course and prop catalog; local, passive scenery materialization |
| `mongla_sim_bringup` | Gazebo plant, sensors, camera bridge, and supervised standalone SITL |
| `mongla_sim_lab` | Run status, local frame/GIF replay, and CPU/CUDA production perception attachment; stock Mongla owns commands |

**Start here:** [build and launch the pool](#drive-the-pool-simulation), [attach the production helm](#start-sitl-then-attach-mongla), then [open the operator lab](docs/operator-lab.md). For the workstation vision lane see [NVIDIA YOLO](docs/operator-lab.md#nvidia-workstation). The [competition catalog](docs/designs/competition-worlds.md) lists all supported layouts and prop behavior; the [open verification issues](docs/known-issues.md) distinguish development support from release gates. The archived Pixhawk/Jetson controller is never started by these packages.

## How the stack fits together

```mermaid
flowchart TD
    subgraph P[Production Mongla workspace]
        O[Operator CLI or mission] -->|ROS Move action| M[Mongla manager: only helm]
        V[Mongla camera, YOLO, flow and localization]
    end
    subgraph S[Independent Mongla Sim workspace]
        H[Host Hengla firmware] -->|Requested axes| A[Seven-station allocator]
        A -->|Expiring named RPM lease| G[Gazebo: water, course and seven-thruster URDF]
        G -->|Native IMU and pressure| H
    end
    M <-->|MAVLink on loopback TCP| H
    G -->|Forward and downward ROS images| V
    V -->|Observation only| B[Batighor on loopback]
    G -->|Withheld truth| E[Offline run scorer]
```

The manager is the only helm. The lab starts observers, not a second board client or a mission. Vision-driven control is a separate acceptance gate; the diagram does not claim that gate authority has been verified. [Interface contract](docs/designs/sim-mode-contract.md) · [Verification lanes](docs/designs/verification.md)

### Photos and drive replays

The lab indexes overhead, forward, downward and rotor close-up PNGs. After a run, turn an interval of those captures into a GIF without starting another simulator:

```bash
ros2 run mongla_sim_lab lab frames "$RUN" --camera overview
ros2 run mongla_sim_lab lab export-gif "$RUN" --camera overview --start 4 --end 18
```

`RUN` is the printed directory for a completed SITL run; choose the interval from its capture timestamps. SAUVC qualification and full RoboSub drive replays were generated and checked with the reviewed local Assembly 1 visuals. They are **opt-in local recordings**, not auto-playing README images: use the still PNGs if you prefer reduced motion. The exact CAD and the archived course artwork are not cleared for redistribution. See the [operator lab replay procedure](docs/operator-lab.md#run-and-inspect).

## Drive the pool simulation

Use a Git clone, not GitHub's source ZIP: the course importer needs the pinned legacy Git object. From the Mongla_Sim root, in Bash (no autonomy overlay or physical board). The tested host setup uses ROS 2 Humble, Gazebo Harmonic with DART/Ogre2, the Harmonic-compatible `ros_gz_bridge`, Python Gazebo bindings, Pillow, PyYAML, and `defusedxml` 0.7.1. The pinned legacy commit must be present as a local Git object; if it is missing, fetch the archive branch without checking it out.

```bash
mkdir -p .local
# Omit the fetch when this object is already available locally.
git cat-file -e f836cf73d64e94b5533a92309b80c11890f2017e^{commit} || \
  git fetch origin archive/pixhawk-jetson
source /opt/ros/humble/setup.bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 colcon build --base-paths src --packages-up-to mongla_sim_lab
source install/local_setup.bash
# Use system Gazebo bindings without inheriting user-site protobuf.
export MONGLA_SIM_PYTHON=/usr/bin/python3
"$MONGLA_SIM_PYTHON" -I -c 'import gz.sim8, gz.transport13, gz.msgs10.image_pb2, defusedxml, PIL, yaml'
ros2 launch mongla_sim_bringup sim.launch.py world:=pool_smoke profile:=pool_drive
```

If the import check fails only because `defusedxml` is unavailable in the system interpreter, install the approved package there or supply it in a `--system-site-packages` venv under `.local`. Set `MONGLA_SIM_PYTHON` to that venv's `bin/python` and repeat the import check. Do not activate the venv over `ros2` or override the host Gazebo protobuf dependency.

For package verification after sourcing Humble, run `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 colcon test --base-paths src --packages-up-to mongla_sim_lab --return-code-on-test-failure` and `colcon test-result --verbose`. The environment setting prevents unrelated user-installed pytest plugins from loading on Humble. Archive-dependent tests must run, not skip, to verify the course library.

The server starts idle and prints its private run directory. It loads the installed seven-station model in the archived RoboSub gate pool. In a second sourced shell, use **the directory printed by this launch**, not a previous run:

```bash
RUN=.local/pool-run.REPLACE_ME
ros2 run mongla_sim_bringup station_drive "$RUN/connection.json" axial=180 --seconds 4
ros2 run mongla_sim_bringup station_drive "$RUN/connection.json" axial=-180 --seconds 4
```

These are leased **simulated station RPM**, not firmware commands. Multiple `station=rpm` arguments are simultaneous. The sender releases demand on exit; a killed sender's demand expires after 0.35 s (polled every 10 physics steps). Rotor lag and hull inertia mean this does not stop the hull instantly. Stop the session with Ctrl-C in the launch terminal. `run_seconds:=20` ends after 20 simulated seconds instead. `connection.json`, `sensors.json`, `drive.csv`, raw image timestamp/hash receipts and four inspection views are under `$RUN`. Live ROS images: `/mongla_sim/cameras/{forward,downward}/image_raw`; external viewers need `ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp`. ROS cameras are the only bridged topics. The Gazebo IMU (100 Hz) and ideal absolute water pressure (20 Hz) stay on the run partition for a virtual board; they do not impersonate production telemetry. Use the separate `sitl` profile below for production commands.

`pool_drive` enables gravity, provisional neutral displacement/restoring and native Gazebo drag. Coefficients, waterline clipping, colocated sensor frames and RPM-to-force curves are model assumptions, **not wet calibration**. An axial command need not hold depth. No sea current, added-mass identification, firmware, mission or camera calibration is implied. Local pinned archive objects are required for the course; no exact CAD or uncleared textures are installed with the package.

### Choose a competition layout

```bash
ros2 run mongla_sim_worlds course_catalog
ros2 run mongla_sim_worlds course_catalog props
ros2 launch mongla_sim_bringup sim.launch.py profile:=pool_drive course:=robosub26_full run_seconds:=8
```

For firmware-driven operation, add `course:=sauvc26_qualification`, `course:=sauvc26_final` or another exact catalog ID to the SITL launch below. The competition layouts retain the archive's named placements, pool shells and passive collisions. Props are fixed at their authored rest poses by default. Add `articulated_props:=true` on a RoboSub gate or slalom layout to test the anchored joints (`robosub26_full`, `rs_task_gate`, or `rs_task_slalom`). This opt-in models joint limits and damping, not underwater prop forces or task scoring. Acoustic pingers, loose-object handling, competition disturbances and optical attenuation are not installed. `course:=gate` and `course:=control` remain regression starts, not aliases for the full competition layouts.

### Start SITL, then attach Mongla

The simulator starts the pool and waits for one local virtual-board client. The production manager is started separately. Neither terminal needs a USB board, vehicle network or operator deck file. Current support is one board connection per run; after disconnect, start a new run rather than reusing the endpoint.

**Prepare explicit build inputs.** Use a clean, pinned Hengla checkout under `.local`, and a second isolated firmware checkout containing the allocator candidate revision. Exact pins and the interface diagram are in the [Sim-mode contract](docs/designs/sim-mode-contract.md). The build does not alter either checkout. The C++ build needs Gazebo Transport 13 and Messages 10 development packages; candidate checking needs NumPy, SciPy and PyYAML. After building and sourcing Mongla_Sim as above:

```bash
cmake -S tools/firmware_probe -B .local/host-task-build -DFIRMWARE="$HENGLA_SOURCE"
cmake --build .local/host-task-build -j2
python3 -B tools/firmware_probe/check_allocator.py "$ALLOCATOR_SOURCE" --sitl
```

Use the `report.json` printed by the last command as `ALLOCATOR_REPORT`. It binds the candidate binary to the installed vehicle YAML and is rejected on a mismatch.

**Terminal A — simulator**

```bash
ros2 launch mongla_sim_bringup sim.launch.py profile:=sitl domain:=93 \
  host_board:="$PWD/.local/host-task-build/host_tasks" allocator_report:="$ALLOCATOR_REPORT"
```

Wait for `Virtual board endpoint:`. Set `RUN` to the printed run directory. `board.json` in that directory must show this run and `waiting_for_client`; `connection.json` has its DDS domain and camera topics. The listener is advertised after two continuous wall seconds of fresh camera receipts. This startup warmup does not extend the active 0.35 s station lease. Board sensor and wire validation occurs on attach. Do not reuse a copied endpoint from an earlier run.

**Terminal B — production manager.** Source Humble, Mongla_Sim (for the endpoint check), and your separately built, pinned Mongla overlay. Set `RUN` to the directory printed by Terminal A. In each client shell set the simulator's matching isolation settings, not the physical deck settings:

```bash
export ROS_DOMAIN_ID=93 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export SKIP_DEFAULT_XML=1 MONGLA_BRINGUP=none
unset ROS_DISCOVERY_SERVER FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
ENDPOINT=$(ros2 run mongla_sim_bringup virtual_board endpoint "$RUN") &&
  ros2 run mongla_manager auv_manager_node --ros-args -p "mav_device:=$ENDPOINT"
```

**Terminal C — operator.** Source the same production overlay and set the same DDS environment. Wait for fresh manager depth and the action server, then exercise normal commands:

```bash
ros2 run mongla_planner mongla arm
ros2 run mongla_planner mongla move_forward --duration 1 --gain 35
ros2 run mongla_planner mongla stop
ros2 run mongla_planner mongla move_back --duration 1.5 --gain 40
ros2 run mongla_planner mongla disarm
```

Inspect `$RUN/drive.csv` and `$RUN/virtual-board.*/allocated.csv`. The hull and rotor should reverse; demand should return to zero. Zero demand is not zero speed. End the session by stopping/disarming through the manager first, then Ctrl-C in Terminal B. The listener does not accept a second board client and the verified disarmed disconnect ends the simulation. On failed attach, stale sensors or board fault, stop the run and start over; never substitute a serial endpoint. `profile:=sitl` refuses the manual station tool. The [contract](docs/designs/sim-mode-contract.md) records which mission and optical gates remain open.

For a bounded `out_and_back` rehearsal, add `course:=control run_seconds:=112` to Terminal A and run `ros2 run mongla_planner mission out_and_back` in Terminal C **instead of** the manual arm/move sequence. `course:=control` moves the starting pose to a lane beside the gate and gives the longer return leg more room. It does not change the mission, firmware, or plant coefficients. After disarm and manager shutdown, let the simulator finish its requested window. Score clearance, actual motion and depth after disarm from the receipts; `complete OK` alone does not qualify the run. Use the default `course:=gate` for gate imagery and the bounded fixture.

### Bounded production-control regression

The production manager can arm and drive the pool through a loopback host build of Hengla. This developer check is **not** the standalone SITL service or a clean-clone operator install yet. It needs the pinned host build, checked allocator report and isolated production overlay described in the [Sim-mode contract](docs/designs/sim-mode-contract.md). Do not source the physical vehicle's overlay or deck configuration.

1. Launch the pool as above with `domain:=92 spawn_z:=-0.14 run_seconds:=35`. A deeply submerged spawn correctly fails the production surface-arm guard.
2. From a second Bash shell, source Humble and the isolated production overlay. With `RUN` set to the directory printed by launch and `ALLOCATOR_REPORT` set to the locally checked JSON report:

   ```bash
   python3 -B tools/firmware_probe/check_manager_attach.py "$RUN" --native-report "$ALLOCATOR_REPORT"
   ```

   The check launches the production manager on a fresh loopback port, observes a disarmed refusal, then requests arm, forward, stop, reverse, stop and disarm over `/mongla/move`. Confirm `output: virtual_plant` in `result.json` under the printed `manager-attach.*` directory; it requires signed joint and body motion as well as zero final demand. With no `--native-report`, this tool is a disarmed transport check only.
3. Inspect the current run's `overview-*.png`, `forward-*.png` and `downward-*.png` beside `drive.csv`; those files are recordings. For a live external view while running, use `GZ_IP=127.0.0.1 GZ_PARTITION="$(basename "$RUN")" gz sim -g`. On a memory-constrained machine, run one pool at a time and inspect saved views instead. Never start a second station writer during the rehearsal.

Verification on the installed stack:

```bash
"$MONGLA_SIM_PYTHON" -I src/mongla_sim_bringup/test/test_pool_drive.py
ros2 launch mongla_sim_bringup sim.launch.py profile:=fixture
# Intentional failure: prop spins, hull does not pass the gate.
ros2 launch mongla_sim_bringup sim.launch.py profile:=fixture omit_load:=true
```

The fixture is the older gravity-free surge regression, not the manual water plant. It verifies timestamped RGB pixels at ROS against native captures. The water test drives from a separate client, checks actual IMU/pressure observations, kills the sender and verifies the decaying rotor and coasting hull before reversing.

### Drive with a live Hengla shadow board

With the same overlays and interpreter as above, run this from the workspace root:

```bash
FW="$HENGLA_SOURCE"  # clean isolated Hengla at f1d3ba92
"$MONGLA_SIM_PYTHON" -I src/mongla_sim_bringup/test/test_pool_drive.py --shadow-firmware "$FW"
# Reuse both sensor streams from that completed drive for six command/refusal cases:
python3 -B tools/firmware_probe/run.py "$FW" --pool-run "$RUN"
```

The test starts the installed simulator and drives its named stations. Separately, the host board subscribes only to live Gazebo IMU and water pressure, advances unmodified `Task_MAVLink` and `Task_ControlLoop` on the sensor clock, and handles a bounded MOVE through its real UART parser. Its eight mixer outputs **only go into the trace**. A 100 ms buffer orders sensor arrivals; a stopped clock times out rather than free-running. Inputs enter after the sensor-task boundary using an assumed FRD mounting, not emulated sensor buses. This is not FreeRTOS timing, Pico/ESC execution, or firmware-driven motion of the seven-station hull. The replay checks actual terminal ACKs, signed mixer responses, no-IMU/disarmed and stale-pressure refusals, preemption and wire telemetry against input samples. Inspect `$RUN/inspection.jpg` alongside `drive.csv`, and `board-shadow.*/{report.json,forward/control.csv,forward/tx.tsv}`. Percent progress can regress on this firmware pin: use the terminal ACK, not the percentage, for completion.

### Drive the private CAD assembly in the gate pool

With the review generated by `tools/cad/check_shaft_lines.py`, pass its `animated.urdf` explicitly. From the same sourced shell:

```bash
ros2 launch mongla_sim_bringup sim.launch.py world:=pool_smoke profile:=pool_drive private_review_urdf:="$REVIEW"
# Or run the forward/reverse test with live board sensors in a fresh pool:
"$MONGLA_SIM_PYTHON" -I src/mongla_sim_bringup/test/test_pool_drive.py --private-review-urdf "$REVIEW" --shadow-firmware "$FW"
```

`REVIEW` must name the local file under `.local/private-cad/`. The run's `assembly.urdf` combines 65 stationary visuals and seven rotor meshes with the installed physics description. Joint frames must match; the CAD does not replace inertials, collisions or water coefficients. The URDF, mesh references and renders are private local evidence; do not distribute them. Without the argument the simulator still uses the portable proxy.

To compare allocations, run `python3 -I tools/firmware_probe/check_allocator.py "$SROT_CHECKOUT"` with a checkout containing PR #39's pinned Git objects. Pass the resulting `report.json` to `test_pool_drive.py --allocation-report "$REPORT" --allocation-mode baseline` and repeat with `candidate`. These are station-level simulation tests with synthetic force limits, not physical motor assignments.

## URDF preview

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths src --packages-select mongla_description
source install/local_setup.bash
ros2 pkg prefix mongla_description
ROS_LOG_DIR="$PWD/log/preview" ros2 launch mongla_description description_demo.launch.py rviz:=true
```

The preview is a dimensioned, credential-free approximation, not an export of the shared CAD. Each cyan propeller animates independently; a signed **fixture** RPM signal shows idle, spin-up, coast-down and reversal at visible speeds. The preview forces local-only ROS domain 173 and uses no vehicle connection. The body mass and rotor pivots are provisional. To verify the behavior while the preview runs: `python3 -B src/mongla_description/test/probe_demo.py`.

If you have a cleared local Assembly 1 STEP export, a separately reviewed local animated URDF can animate its seven CAD blade meshes in the same preview. It is opt-in and visual-only; CAD assets and captures are not part of the package.

Gazebo Harmonic is the first integration backend. `bash tools/backend_probe/run_gazebo.sh` renders and checks both camera streams. `python3 -I tools/backend_probe/probe_vehicle_wrenches.py` checks signed station loads through DART and emits an Octave-compatible trace. See the [pilot results](docs/designs/backend-pilot.md) for Stonefish's optical advantages, measured trade-offs, and what is unverified.

The original Pixhawk/Jetson simulator is preserved on [the `archive/pixhawk-jetson` branch](https://github.com/fh1m/mongla_sim/tree/archive/pixhawk-jetson), at `f836cf73d64e94b5533a92309b80c11890f2017e`. The new workspace reads pinned passive course resources but does not run that stack. Do not source the autonomy workspace to build the description package. End-to-end verification uses a separate build of the production autonomy code.

- [Source license and release scope](docs/release-scope.md)
- [Engineering rules](.claude/CLAUDE.md)
- [Verification and model design](docs/designs/verification.md)
