# Operator lab: run, drive, inspect, replay

Start with the [SITL setup](../README.md#start-sitl-then-attach-mongla). The simulation is the pool; the production `mongla` CLI is the helm. The lab never opens a board socket, publishes a demand or executes a legacy controller. It does not replace Batighor. Use one isolated DDS domain and a fresh run directory for every rehearsal. All examples below are board-free; do not source a physical deck or enable a remote station.

## Run and inspect

1. In the simulation terminal, append `course:=sauvc26_qualification run_seconds:=70` to the README's SITL command. Add `private_review_urdf:="$REVIEW"` only if the reviewed local Assembly 1 appearance exists. The private STL overlay changes visuals only; the installed canonical URDF still provides the seven joints and collision model.
2. When the listener is ready, copy its run directory into `RUN` and attach the stock manager from a separate shell. Use the checked endpoint command, not a port copied from a different run. In another shell, with the same domain and isolated Mongla overlay, run the README's stock arm/forward/stop/reverse/stop/disarm sequence. For a measured axial run use 6 s at gain 40 forward, then 6 s at gain 45 reverse. Do not substitute the manual station tool, which refuses SITL.
3. Check camera recency, board state, plant pose and each of the seven station samples. A recent image does not imply the board is armed or that the action succeeded. The terminal state, including loss of camera recency, remains visible after the simulation stops.

```bash
ros2 run mongla_sim_lab lab status "$RUN"
ros2 run mongla_sim_lab lab frames "$RUN" --camera overview
ros2 run mongla_sim_lab lab frames "$RUN" --camera rotor
```

`frames` indexes actual files by simulation acquisition time. Open the listed PNGs locally; these are saved captures, not live frames. `drive.csv` is the paired plant trace, `ros_frames.jsonl` records raw ROS delivery, and `virtual-board.*/` has the firmware/allocator/wire receipts. After the run ends, make a bounded GIF from that same capture index:

```bash
ros2 run mongla_sim_lab lab export-gif "$RUN" --camera rotor --start 4 --end 18
```

Pick `--start` and `--end` from the listed simulation stamps for the run. The command records capture timing at 640×360 or smaller, writes a new `rotor-replay.gif` inside the run, and refuses to overwrite it. `overview`, `forward` and `downward` are also available. This is a sparse replay, not a live video feed. The export does not publish ROS data or upload files. Keep exact CAD, competition artwork and derived footage under `.local` unless the source assets and the recording are cleared. The old browser's serial/ArduSub teleop, live prop editing, uploads, payload controls, dataset ZIP and score engine are not installed.

## Production camera, detector, flow and localization lanes

From a shell with the same isolated overlays and DDS environment as the manager, attach the installed preset after both cameras are fresh:

```bash
ros2 launch mongla_sim_lab perception.launch.py run:="$RUN" pool_depth_m:=1.6 viewer:=true
```

The preset refuses a stopped run, stale camera receipt, mismatched DDS domain or a shell without `MONGLA_BRINGUP=none`. It starts production camera ingress, YOLO, flow and localization, plus the optional loopback viewer. It does **not** start the manager or run a mission. Use `detectors:=false` to isolate flow and routing from inference. Use only trusted production model files; never pass an unreviewed checkpoint to the detector.

### NVIDIA workstation

CPU is the default so the launch is portable. On the tested Humble container, the RTX 2060 was visible to both Gazebo and the separate production vision Python. Verify the *production* interpreter, not `MONGLA_SIM_PYTHON` (which is isolated for Gazebo bindings):

```bash
nvidia-smi
/usr/bin/python3 -c 'import torch, ultralytics; print(torch.__version__, ultralytics.__version__); x = torch.ones((64,64), device="cuda:0"); print((x @ x)[0,0].item(), torch.cuda.get_device_name(0))'
ros2 launch mongla_sim_lab perception.launch.py run:="$RUN" \
  pool_depth_m:=1.6 detector_device:=cuda:0 viewer:=true
```

The verified workstation already had PyTorch `2.11.0+cu128`, Ultralytics `8.4.38` and a compatible driver (`615.78.08`). Nothing new was installed there. On another host, provide the compatible PyTorch CUDA build and Ultralytics in the runtime that owns `mongla_vision`; do not install CUDA/YOLO into the Gazebo interpreter or add them as mandatory simulator dependencies. Use an explicit `.pt` plus its sidecar. Explicit `cuda:N` requests fail if unavailable; the lab does not silently pick CPU, Hailo or another GPU. Confirm **both** `ready on cuda:0` messages and actual `/detections` arrays; GPU allocation or an empty array does not prove a correct detection.

Alternatively, debug each process separately using the commands below. Do not run both forms in the same domain. The required `.pt` and sidecar come from the pinned production vision install, not Mongla_Sim. Use the **full `.pt` filename**. On the tested revision, a bare model stem selected a sibling `.hef` even with `device_cls:=cpu`; both detectors then exited because Hailo was unavailable.

```bash
VISION=$(ros2 pkg prefix mongla_vision)/share/mongla_vision
MODEL="$VISION/models/sauvc_sim.pt"
test -f "$MODEL" && test -f "${MODEL%.pt}.yaml" || exit 1
ros2 launch mongla_vision vision_dual.launch.py \
  fwd_topic:=/mongla_sim/cameras/forward/image_raw \
  dwn_topic:=/mongla_sim/cameras/downward/image_raw \
  fwd_model:="$MODEL" dwn_model:="$MODEL" fwd_classes:=qual_gate \
  dwn_classes:=drum_red,drum_blue,drum_red_pinger \
  device_cls:=cpu paused:=false viewer:=false tracking:=false
```

```bash
ros2 run mongla_vision flow_node --ros-args \
  -p medium:=air -p pool_depth_m:=1.6 -p calibration:="$RUN/downward-pinhole.json" \
  -p estimate_time_offset:=false -p time_offset_s:=0.0 -p caustic_suppression:=false
# In another shell:
ros2 run mongla_localization localization_node
```

`medium:=air` means ideal pinhole intrinsics, not air physics. `1.6` m is the nominal SAUVC depth, not a per-position correction across the sloped floor. The live flow gets depth and IMU rates from the production manager, not Gazebo truth. The observer below records arrival clocks, both cameras, detector arrays (including empty ones), gyro, depth, quality, velocity and localization output. For each detection hypothesis it keeps pixel center, width, height and orientation in `bbox_px` alongside class and confidence, so a box can be checked against the actual target instead of counting class IDs. A DDS-only harness fed one empty and one known-box message and verified exact receipts in `.local/observer-box.yaOkP5/`; it did not run a detector, planner or plant. Start it before driving and let it finish or retain its partial recording with the reason.

```bash
# Use a new private receipt directory.
CAPTURE=$(mktemp -d "$PWD/.local/production-rehearsal.XXXXXX")
python3 src/mongla_sim_lab/test/observe_production.py "$CAPTURE/observations.jsonl" --seconds 60
# After the driving window, score only against withheld plant truth:
python3 src/mongla_sim_lab/test/score_live_flow.py "$RUN/drive.csv" "$CAPTURE/observations.jsonl"
```

The scorer takes near-level, powered truth every 0.20 simulated seconds when |surge| ≥ 0.07 m/s and lateral speed ≤ 0.03 m/s. It pairs the nearest valid flow observation within 0.15 s of the plant sample on the **host monotonic receipt clock**, counts missing observations against coverage, and separately scores sign and median absolute error. See the [acceptance bars](#axial-flow-acceptance-bars) for the per-direction criteria. It does not measure acquisition latency or reproduce the bench metric. Mongla's pinned `measured-bars.md`, §107, reports **98.5% of the taped distance** (median of three 30 cm lateral slides, with fitted de-rotation gains on a rigid board/camera rig held 0.445 m above the floor). That number is not frame coverage; the traces used only 44–47 of 113–168 intervals. No new physical slide was run here. For a direct comparison, reuse the pinned `tools/bench/flow_derot_ab.py --lateral` protocol with independently known travel, matching camera/gyro inputs and the same distance statistic. Do not copy the rig's fitted gains to another mount as calibration.

### Axial flow acceptance bars

Apply each bar in both powered directions. Every matched estimate must also have the correct sign. These are simulator acceptance decisions, not fitted calibration or bench-derived tolerances.

| Scorer constant | Value | Meaning |
|---|---:|---|
| `MIN_SAMPLES` | 10 | Minimum eligible truth samples per direction, so a momentary burst cannot pass. |
| `MIN_COVERAGE` | 0.98 | Minimum fraction paired on the host receipt clock; missing samples stay in the denominator. |
| `MAX_MEDIAN_ERROR_M_S` | 0.05 | Maximum median absolute surge error in m/s among matches. |

The [observed runs](#observed-results) include both a loaded CUDA pass and a loaded CPU failure. This narrow gate does not validate camera acquisition timestamps, sway, yaw, variable bottom depth, or wet scale.

## Batighor without another command owner

Use the existing, locally installed Batighor web assets. The lab's `serve_viewer` uses the pinned production HTTP application but supplies a loopback-only server before socket construction. Both the stock HTTP CLI and the default production bridge bind on all interfaces at the source pin; do not substitute them. The viewer preset starts both local services. For separate diagnostics, run in two shells with the same isolated domain:

```bash
ros2 run mongla_sim_lab serve_viewer --port 18096 --bridge-port 18796
```

```bash
ros2 run foxglove_bridge foxglove_bridge --ros-args \
  -p address:=127.0.0.1 -p port:=18796 -p 'capabilities:=[time]' \
  -p 'topic_whitelist:=[^/mongla/vision/.*image_raw$,^/mongla/vision/.*detections$,^/mongla/vision/.*flow_quality$,^/mongla/state$,^/mongla/odom$]'
```

Verify both sockets listen on `127.0.0.1`, then open `http://127.0.0.1:18096/` locally. Check the actual listeners with `ss -ltn`; the lab refuses an unverified production HTTP factory before opening a socket. The earlier local rehearsal used an isolated copy with a loopback patch and did not establish that a stock Batighor install binds locally. To verify transport without a browser, run `python3 src/mongla_sim_lab/test/check_viewer.py` with `websockets` 16 installed. The probe offers both protocol IDs used by the pinned Lichtblick bundle; the installed Foxglove 3.4.3 accepts `foxglove.sdk.v1`, not a legacy-only handshake.

Arm/stop/disarm remain stock CLI operations. For normal teardown, issue STOP and DISARM, verify their terminal responses, stop the manager, interrupt the lab's launch supervisor, then let a bounded simulation finish. In Bash automation, start the lab with `setsid env --default-signal=INT ros2 launch -n ... &` and send `kill -INT` to that launch PID. The `env` flag restores SIGINT when Bash starts an asynchronous command with SIGINT ignored; `-n` tells Humble launch to forward the signal to its children. Do not signal the entire process group first: an early child exit is an error by design. After a transport loss, preserve failure receipts and restart the run; do not reuse its endpoint or treat a broken socket as confirmed disarm.

## Observed results

| Installed rehearsal | Evidence | Result |
|---|---|---|
| Batighor from clean pinned Python source | `.local/batighor-clean.EPoGqp/`, `pool-run.nlawr4eb` | The imported production factory still requested `0.0.0.0`. With the installed simulator adapter the actual HTTP/Foxglove listeners were `127.0.0.1:18096` and `127.0.0.1:18796`. Fetched the HTML and received real forward/downward image payloads of 691,252/691,256 bytes. Lab and bounded no-client plant exited cleanly. Detectors were off; browser panel rendering was not observed. |
| SAUVC final, exact local appearance | `pool-run.r082cf8a` | Stock control drove axial joint **+106.5/−113.8 RPM** and world-X velocity **+0.313/−0.248 m/s**. Both routed cameras, stock flow (125 velocity messages), gyro/depth and localization output were observed. Both detector processes exited because a bare model stem selected Hailo; no inference claim for this run. |
| SAUVC qualification, exact local appearance | `pool-run.6ox7ijcy` | Stock arm, forward, stop, reverse, stop and disarm returned success. Joint **+113.8/−120.7 RPM**, world-X velocity **+0.399/−0.424 m/s**, disarmed disconnect and clean finite finish. Opened the full overview, rotor and both onboard views. The lab indexed 80 captures. |
| Full RoboSub, exact local appearance | `pool-run.wl1jtqe8` | Stock control drove the axial joint **+106.5/−113.8 RPM** and world-X velocity **+0.261/−0.216 m/s**; final demand zero on all seven stations, accepted wire disarm, disarmed disconnect and clean finite finish. An earlier immediate attach (`pool-run.0pawne7e`) failed closed with stale readiness before any stock move; the successful repeat waited two wall seconds of stable camera delivery. |
| Qualification, explicit CPU detectors | `pool-run.6ox7ijcy`, `.local/competition-stack.7XPmiy/` | Both real detectors ran, with **47 forward and 48 downward arrays, all empty**. The qualification gate was visually present ahead. Downward looked at the floor with no drums in view. Neither is a known-positive detector test or a successful perception mission. |
| Qualification, live optical flow | Same run | **1/28 forward (3.6%)**, **9/23 reverse (39.1%)** matched under the stated criterion; all ten matched estimates had the correct sign. Median reverse surge error was **0.070 m/s**. Quality was zero in 77 of 95 observed messages. **Failed** the local coverage/error gate. |
| Qualification, viewer and localization | `pool-run.6ox7ijcy` and `pool-run.lznm7jna` | Both routed streams were observed and Batighor HTML was fetched over loopback. The installed preset refused the wrong DDS domain; over the negotiated WebSocket it delivered a real forward image payload (691,252 bytes) and downward image payload (691,256 bytes). Stock localization emitted 552 odometry samples in the scored qualification run and reported loss/restoration of aiding. Browser panel rendering and localization accuracy were not scored. |

In the loaded qualification run, the observer saw about **3 Hz** per routed camera and up to **2.28 s downward / 3.12 s forward** between delivered images; the sampled gyro stream averaged **50 Hz**. The flow log often refused an interval with no matching gyro sample despite a live gyro stream. While gyro was still arriving, 34 of 104 observed downward camera stamps were more than 100 ms ahead of the newest gyro stamp already delivered to the observer; the largest lead was 1.28 s. This is consistent with production flow's 100 ms gyro hold guard, not proof of the exact samples available inside its callback. The camera falls back to wall arrival while the manager maps virtual board acquisition time; do not relax the guard or fit a fixed offset to this run. With detectors excluded (`pool-run.e1f3a82p`), both routed cameras delivered about **16 Hz**, both maximum gaps were **0.25 s**, and **0/410** downward stamps led a recently delivered gyro stamp by more than 100 ms (same observer calculation). The scored coverage rose to **28/28 forward and 24/24 reverse**, with every matched sign correct. Accuracy still failed: median absolute errors were **0.126 and 0.114 m/s**. During powered motion the loaded run advanced about **0.65 simulated s per wall s**, versus **1.00** without detectors. These two rehearsals differ in load and launch conditions; they show the faster run restored coverage, not that CPU inference is the only cause or that clocks are aligned by design.

A detector-free follow-up used a fixed lane approximation derived from the staged SDF, not fitted to flow. The `floor_neg` link has center X = −6.25 m, Z = −1.4 m, and pitch 0.0319891 rad. Its visible top is 0.010 m above the link plane in local coordinates. At the nominated lane reference X = −10.5 m, the visible floor is 1.254 m deep (the collision plane is 1.264 m deep). The lens is 0.090 m below the virtual pressure reference; because the pinned production mount offsets are unset, the trial used `pool_depth_m:=1.164` as an **effective lens-depth constant**. It is not the pool's physical depth, not suitable outside this lane, and not a replacement for a surveyed varying floor or an explicit extrinsics interface. The same stock forward/reverse sequence matched **31/31** and **22/22**, with all signs correct and median errors **0.0145 and 0.0220 m/s** (`.local/flow-lane-depth.g8niIq/`, `pool-run.23xnskzb`). This passes the local axial flow gate with inference excluded. Both viewer payloads arrived and all six lab subprocesses and the plant exited cleanly.

With **both CPU detectors active before arming** and the same lane-height setting, the stock drive and disarm completed, but only **10/32 forward and 7/23 reverse** flow samples matched (31.3% and 30.4%). All 17 signs were correct; median errors were **0.102 and 0.112 m/s**. Both detectors published 47 arrays, all empty. The forward/downward camera rates fell from **16.7/15.6 Hz** to **2.2/2.7 Hz**; downward gaps grew from **0.28 to 2.61 s**. Gyro delivery stayed at 50 Hz, but camera stamps led recently delivered gyro by over 100 ms in **46/107** loaded comparisons versus **1/298** without inference. Plant pace fell from about **1.00 to 0.60–0.61 simulated seconds per wall second** during the powered intervals. The raw ROS camera watcher, measured over the routed observation window for each camera, still received **12.3/12.7 Hz** under load (maximum gaps **0.168/0.174 s**), down from **19.9/20.0 Hz** without inference. Median raw stamp spacing remained 50 ms in simulator time. Slower Gazebo pacing explains much of the raw rate drop, but not the much larger raw-to-routed drop or multi-second routed gaps. The next comparison should count frames at the production camera publisher and the observer separately, to distinguish production ingress from DDS or observer scheduling before changing clock mapping or freshness limits. See `.local/flow-lane-full.f1BeQ6/` (`pool-run.xt0_qmq0`).

On the same SAUVC qualification lane, `detector_device:=cuda:0` with `pool_depth_m:=1.164` passed the **loaded workstation axial flow gate**: **30/30 forward and 23/23 reverse**, all signs correct, median errors **0.0120/0.0203 m/s**. Both production nodes logged PyTorch CUDA and FP16 using the same `sauvc_sim.pt` at confidence 0.45; `nvidia-smi` showed both detector PIDs (202 MiB each at the readiness snapshot). Forward/downward camera rates were **14.9/14.8 Hz**, maximum gaps **0.423/0.367 s**, and powered plant pace **0.998 sim s per wall s**. The run verified both viewer feeds, normal stock commands, board-confirmed disarm and clean teardown. The **423 forward and 395 downward inference arrays were all empty**, so this is not a detection-driven mission. Evidence: `.local/flow-lane-cuda.3s8nPr/`, `pool-run.lbx1atdt`. The CPU-only loaded configuration remains unqualified.

In a separate offline replay at the same 0.45 confidence floor, the pinned production YOLO backend ran `sauvc_sim.pt`, `sim_sauvc_v1.pt`, and `gate_sharks.pt` on unmodified captures. Neither SAUVC weight labeled the qualification gate in 20 frames. On 19 SAUVC final frames, the five `final_gate` candidate boxes from each weight were off the real gate; for example `forward-045.png` shows the gate near the image center, but the box spans x = 439–532 (right side). `gate_sharks.pt` emitted only `shaw_fish` candidates in 14 RoboSub frames, not `gate`. Counts alone therefore would not make a known-positive gate test. Evidence: `.local/gate-model-replay.jfVVQn/`. This gives the simulator-side baseline before testing motion and crossing.

A separate known-positive control used the production archive's **Mirpur `Sun_June_21`** `gate.mkv` and two same-venue negative clips, `torpedo.mkv` and `torpedo_1.mkv` (not the other Cockpit recording also named `gate.mkv`). The installed production `YoloDetector` ran `gate_sharks.pt` plus its sidecar, CUDA FP16 and the unchanged 0.45 floor. Every 50th frame in the first 1,200 was selected before inference. It found one gate in **24/24** positive frames (confidence **0.913–0.928**) and **0/24** frames in each negative clip contained a gate detection. The private contact sheets show boxes over the actual rectangular frame, not over lane ropes or the torpedo boards. This is a bounded reference check, not a new population-level false-positive rate. Evidence: `.local/gate-reference.DDiUs1/`; footage and crops stay local.

The real reference shows an underwater rectangular frame with a visible lower rail, a softened background and a visible water surface. The rendered RoboSub view shows a bright top bar, a hanging divider and two prominent sign faces, crisp tiles and no modeled water surface. That establishes an appearance difference, not which feature causes the miss. Keep the archived competition asset unchanged. In a first depth-only probe, two seven-second `rs_task_gate` runs from a fresh install held the same X/Y/yaw with zero station demand. The Z change from −0.82 to −1.15 m moved the top rail from about y=93 to y=56 in the 640×360 forward view; both views visibly contain the gate. The same detector returned no gate in either of two sampled frames per depth, nor in two samples from the separate empty course. The latter has a different X start and is not a pose-matched absent control. See `.local/gate-depth.6oa504/replay.json`. These few frames rule out neither pose nor optics generally; changing depth alone at this start did not recover detections.

A **fixed-pose appearance probe**, not a mission: local copies of the staged scene kept identical 6-DOF body pose and acquisition stamps. The variants were the original gate, gate entirely removed, a visual-only lower rail, and the original gate with its signs and divider hidden. The rendered images confirmed each intended change. The same pinned detector and 0.45 floor yielded **0/4** gate candidates in every variant. The first renderer preparation was discarded as an optics comparison because the hull dropped with no buoyancy callback; the scored repeat disabled gravity and verified the fixed pose. The retained images and exact scene copies are under `.local/gate-fixed-visual.2zRFIe/`. Neither silhouette change alone recovered a detection at this pose. Do not change the archived asset, lower thresholds or feed reference footage into the mission; next isolate underwater appearance and target scale with the same paired absence control.

The original background lab ignored SIGINT and required cleanup through the failure path. With explicit noninteractive SIGINT handling, the active-inference run shut down all eight lab subprocesses cleanly; so did the manager and the finite plant, after a board-confirmed disarmed disconnect. The overall verification returned 1 **because of the flow score**, not teardown. Separately, the unchanged fixture matched ten native/ROS image pairs, and a 12 simulated-second no-client SITL session reached `simulation_complete_without_client`. Both reaped the watcher and bridge (`.local/installed-regressions.asEhLo/`).
