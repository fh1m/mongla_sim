# Backend pilot: choose Gazebo Harmonic on this Humble dev box

**Decision:** Gazebo Harmonic/DART + the installed Humble bridge is the first integration backend. Use one runtime dynamics owner and a separate Octave/MSS numerical oracle. Retain Stonefish as a comparison/reference for optics, not as a second runtime required by every mission. Neither camera fixture tests a calibrated water model or runs the vehicle controller.

## Evidence (2026-11-27 session)

Same fixed rig/target dimensions: gate ahead, stripe and crossbar below; two 1280×720 RGB8 cameras, 63.025° horizontal FOV, nominal 30 Hz and 500 Hz physics. RTX 2060 dev box. One six-second measurement per row; not a statistical performance claim. Gazebo headless EGL; Stonefish windowed low quality with its ocean enabled. Their graphics workloads are intentionally not identical. Measured receipt gaps include publishing, middleware and subscriber scheduling. No absolute optical-frame age can be inferred from these clocks.

| Path | Front wall Hz | Down wall Hz | Largest stamp gap (front/down) | Stamp basis |
|---|---:|---:|---:|---|
| Gazebo 8.15.0 → `ros_gz_bridge` | 30.30 | 29.95 | 34/98 ms | simulation |
| Gazebo → bridge → two unmodified Mongla `camera_node`s | 30.01 | 30.13 | 102/67 ms | camera-node ingress wall clock |
| Stonefish 1.6 → `stonefish_ros2` 1.6 | 24.32 | 30.14 | 67/50.3 ms | simulator node wall clock |

The probe requires correct image dimensions, byte stride, distinct nonconstant images and increasing stamps. Inspected all four backend images: target placement is consistent; Stonefish produces a hazy gate with particles and stronger color loss. That is a meaningful optical capability, not evidence its default Jerlov profile matches the pool. Gazebo's blue background is **not** underwater attenuation. A background-color option cannot substitute for range-dependent attenuation, backscatter or port geometry.

Gazebo's native hydrostatic sphere test recovered **+0.463008 m/s²** against **+0.463008 m/s²** Archimedes prediction. The Odometry `parameter_bridge` segfaulted after SIGINT on the first run; the numerical result survived but cleanup did not pass. A repeat with `bash tools/backend_probe/run_buoyancy.sh` passed both acceleration and teardown. One clean repeat does not explain or rule out the earlier crash. This is not evidence for this hull, added mass, free surface, actuator dynamics, or drag matching.

Stonefish core `e296941d93939f5a37bea6d7483da18b38f5be30` built on Jammy with `EMBED_RESOURCES=OFF` (ON failed compiling embedded resource access). Adapter `96f0cbbd28622b2fc4064702e4f5eebaf2ad310d` needed one local change: wrap `msg.header.stamp` in `rclcpp::Time()` before adding duration in the event-camera publisher (`ROS2Interface.cpp:697`). Actual color topic suffix is `/image_color`. Adapter SIGTERM shutdown threw `context cannot be slept with because it's invalid`. Do not present the release as a clean Humble drop-in or compare `node_wall` rate to simulated real-time factor.

## Reproduce

```bash
bash tools/backend_probe/run_gazebo.sh
bash tools/backend_probe/run_gazebo.sh .local/<isolated-copy>/autonomy/install
bash tools/backend_probe/run_stonefish.sh .local/<matched-local-stack>
```

`tools/backend_probe/dual_camera.sdf` and `.scn` are explicitly fixed-rig fixtures. Production run uses `camera_node` with explicit `source:=ros_topic`; it does not configure measured `CameraInfo`, load a model, run optical flow, feed the estimator or arm a controller. See `tools/backend_probe/buoyancy.sdf` and `probe_buoyancy.py` for the hydrostatics oracle; bridge `/backend_probe/buoyancy_odom@nav_msgs/msg/Odometry[gz.msgs.Odometry` in a unique Gazebo partition and local ROS domain 176. Raw images/logs are local ignored artifacts.

```bash
# Octave 6.4.0 verified using a workspace-local extracted runtime.
MSS_CHECKOUT=/path/to/pinned/MSS octave-cli --quiet --eval \
  'addpath("octave"); [n,total]=test("body_accel","quiet"); assert(n==total && total>0); check_mss(getenv("MSS_CHECKOUT"));'
```

MSS commit `526be1d21cd7d46f5d111295611fa44db8f70a8f`; 128 coupled-mass/tilted-attitude cases agreed with MSS `m2c` and `gRvect` to max absolute residuals **2.84e-14** and **1.24e-14**, respectively (transforming FLU/ENU to FRD/NED explicitly). This verifies equation terms, not Mongla coefficients or trajectory accuracy. No external Octave or MSS vehicle assets are needed by Gazebo at runtime.

## Vehicle-geometry wrench probe (2026-11-28)

`probe_vehicle_wrenches.py` generates a 500 Hz local-only, headless DART fixture from the canonical nominal mass/inertia approximation and seven shaft stations. It injects `F = ±2 d` N and `M = r × F` about the body origin through Gazebo's one-step `Link.add_world_wrench` API. The 16 cases are both signs on each station, neutral idle, and extra surge with a synthetic 3 kg `<fluid_added_mass>` entry. There is one immersed neutral-volume primitive, no other contacts, centered CG/CB, and no drag or current. This deliberate oracle is **not** a displacement, added-mass or thrust estimate for Mongla.

All 16 cases passed, including no force in the next step. Surge was **0.196078 m/s²** without added mass and **0.151515 m/s²** with the 3 kg addition, as expected from `2/10.2` and `2/13.2`. The retained CSV compared to independent Octave `body_accel` with max vector residuals **8.23e-15 m/s²** and **6.4e-07 rad/s²**. The `--omit-load` negative run failed on the first nonzero case as expected. Bounds (`1e-3 m/s²`, `1e-3 rad/s²`) cover finite-step body rotation without hiding an omitted or double load. The probe observed a complete one-step impulse in either of two consecutive post-update samples, never spread over both; do not assume those callbacks establish actuator/firmware phase ordering. For an integrated controller, record the actual command, injection, and state timestamps and revisit callback ownership explicitly.

```bash
python3 -I tools/backend_probe/probe_vehicle_wrenches.py
# Use the acceleration trace printed above.
TRACE_FILE=.local/vehicle-wrench.XXXXXX/accelerations.csv octave-cli --quiet --eval \
  'addpath("octave"); check_gazebo_wrenches(getenv("TRACE_FILE"));'
python3 -I tools/backend_probe/probe_vehicle_wrenches.py --omit-load  # must fail
```

This run checks body-frame station loads through a real rigid body; it does not use firmware or measured RPM. Directly injecting a wrench is appropriate for this oracle only. Next connect an explicit labeled simulated actuator model, verified output mapping, moving cameras and calibrated observations, with hardware and command discovery still disabled.

## Moving optics through production camera ingress (2026-11-28)

`run_gazebo.sh --moving <isolated-overlay>` generates a neutral body fixture with the same two camera mounts and targets as the fixed pilot. A synthetic **0.24 N** world +X load moves the nominal 10.2 kg body; no pose teleport, thrust curve, collision contacts, motor model, calibrated optical model, or firmware is in this run. Truth odometry is consumed only by the probe. Both raw image topics flow through unmodified Mongla `camera_node`s built at `b112893e`, using `source:=ros_topic`.

Two six-second runs displaced the body **0.441 m** with zero observed sway/heave and **0.0235294 m/s²** surge acceleration (analytic `0.24/10.2`). Both production outputs remained near 30 Hz (forward **29.98–30.32 Hz**, down **30.30–30.44 Hz**). Largest header gaps across runs were **97.76/86.97 ms** front/down with wall ingress stamps, not optical frame age. About **25%/15%** of the respective images changed by more than 12 of 255 in at least one channel. Opened first/last frames: the centered gate grows while the floor crossbar travels down the image, consistent with forward motion. This does not establish detector or optical-flow correctness. The repeat and a fixed-fixture rerun exited successfully with process-status checked teardown. First run images: `.local/gazebo-probe.cTfRxw/{forward,forward-last,downward,downward-last}.png`; repeat receipts are under `.local/gazebo-probe.fGn2ON/`.

```bash
bash tools/backend_probe/run_gazebo.sh --moving .local/<isolated-copy>/autonomy/install
```

## Production downward flow with a stale-depth control (2026-11-29)

```bash
bash tools/backend_probe/run_gazebo.sh --flow .local/<isolated-copy>/autonomy/install
```

The flow mode uses the moving fixture, adds a seeded nonperiodic floor, and derives ideal pinhole calibration from its SDF. The stock downward `camera_node` receives Gazebo frames through ROS, and the stock `flow_node` receives the routed images. The fixture publishes held-constant depth and zero gyro for a level surge trajectory, then stops only depth. Ground-truth odometry is score-only. The expected sign is forward, median absolute surge error must stay below 0.025 m/s, and median absolute sway below 0.015 m/s. After the depth grace period, the evaluator requires zero flow velocity messages, an explicit zero-quality refusal, and at least ten continuing routed image stamps. `medium:=air` disables water-lens assumptions intentionally: the fixture is an ideal pinhole, not calibrated underwater optics. The stock `ros_topic` camera source falls back to host arrival when it cannot interpret the simulator's acquisition clock; the fixture therefore does not measure photon-to-flow latency.

The first run (`gazebo-probe.Nw9CbB`) passed the original flow/stale-depth scorer (27 pairs, 0.0036 m/s median absolute surge error), but `parameter_bridge` aborted on shutdown with `corrupted double-linked list`. This was not a clean run. The runner now stops the Gazebo producer before destroying the bridge's transport subscriptions; it still rejects a nonzero teardown status rather than suppressing it. Three subsequent runs shut down cleanly. The strengthened scorer in `gazebo-probe.jvAXpa` matched 28 flow samples at 0.0036 m/s median absolute surge error. After the expiry grace it saw 34 routed camera stamps, zero velocity messages, and an explicit zero-quality refusal. The saved `downward-depth-expired.png` was opened and still shows the stripe and floor features. This completes the moving-fixture gate only: the next run must use live board depth and gyro, test yaw and sway, and compare the stock localization consumer to withheld truth.

## Reversal criteria and next gates

Revisit Stonefish if it sustains both held-out camera streams with bounded age and reproducible startup/shutdown, and improves the real detector/flow metrics enough to justify backend complexity. Re-test Gazebo in the actual integration workload: use one source of added mass, retain a separate displaced volume and CG/CB, and validate drag/trim with force/trajectory tests. Calibrate an optical pass for RGB attenuation and backscatter from held-out pool footage; test both cameras' refractive models independently. Connect true camera timestamp provenance across the existing production wall-clock fallback before using camera delay results in tuning. Then test signed thrust mapping, synthetic sensor freshness and transport via actual Hengla code; do not substitute simulator truth into ROS localization.

Sources: [Gazebo Harmonic/ROS installation](https://gazebosim.org/docs/harmonic/ros_installation/), [Gazebo DART added mass](https://github.com/gazebosim/gz-harmonic/blob/main/highlights.md), [Stonefish theory](https://stonefish.readthedocs.io/en/latest/theory.html), [Stonefish ROS 2 wrapper](https://github.com/patrykcieslak/stonefish_ros2), [MSS](https://github.com/cybergalactic/MSS), [refractive calibration](https://openaccess.thecvf.com/content/ICCV2025W/CVAUI%20%26%20AAMVEM/papers/Seegraber_A_Calibration_Tool_for_Refractive_Underwater_Vision_ICCVW_2025_paper.pdf).
