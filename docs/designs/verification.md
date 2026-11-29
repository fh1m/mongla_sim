# Mongla_Sim verification contract

## What a run can prove

| Lane | What runs | What it cannot prove |
|---|---|---|
| Description | CAD transforms, URDF frames, joint motion | Physical polarity, controller behavior, or force |
| Controls | Pinned Hengla code and deterministic plant | Board scheduling, camera performance, or wet dynamics |
| Rendered system | Actual ROS consumers, camera streams, simulated firmware endpoint | Hailo timing on a workstation or real waterproofing |
| Pi replay | Production inference on the real Pi/Hailo path | Physical motion |
| Output-inhibited HITL | Embedded timing and transport on an operator-approved bench | Pool response or safe operation with energized actuators |

Every run must state its lane, inputs, pins, seed, observed output, failure cases and unexecuted gates. Record thresholds before tuning. Do not promote estimated coefficients to measured values or render output to a passing mission.

## Keep the operator contract in sync

The production workspace at `b112893e` uses three different checks for three different failures: `command_lint.py` resolves documented commands, `test_no_capability_is_unreachable_anywhere.py` finds capabilities with no production import or declared deferral, and `test_shipped_constants_match_the_ledger.py` checks selected code constants against evidence. Generated command pages have their own drift check. None of those checks alone proves a mission.

For this smaller workspace, the lab's [`operator_contract` test](../../src/mongla_sim_lab/test/test_operator_contract.py) checks relative links and headings in active docs and asks the **installed** ROS CLI for documented simulator executables and launch arguments. It also compares the [axial flow acceptance bars](../operator-lab.md#axial-flow-acceptance-bars) to the scorer. It does not check every shell example, external production verb, or semantic claim. Keep the evidence in the owning runbook/design, and link it rather than copying its results into a generated site.

A discovered executable or a static call site is not end-to-end wiring proof. For a new runtime capability, record its entrypoint, producer, consumer, observed output and a negative control. Use the existing evidence rather than treating this navigation table as another ledger:

| Installed ingress | Runtime wiring | Evidence and limit |
|---|---|---|
| `sim.launch.py profile:=sitl` | Production Move → manager → Hengla → allocator → expiring Gazebo station requests | [Normal operator control and injected interlock trip](sim-mode-contract.md#standalone-service-evidence); the passive-surface mission gate is separate. |
| `perception.launch.py viewer:=true` | Gazebo images → production ingress → Foxglove; lab wraps the pinned HTTP factory | [Both loopback sockets and binary image payloads](../operator-lab.md#observed-results); browser pixels and detection-driven control are unverified. |
| `sim.launch.py articulated_props:=true` | Pinned archive importer → staged mechanisms → DART | [Startup and applied/omitted torque](competition-worlds.md#opt-in-robosub-articulation); no wet contact claim. |

A missing consumer or unexecuted runtime test remains explicit in [known issues](../known-issues.md). Do not bring over production deployment hooks or use hardware to satisfy an installed-interface check.

## Model checks

- Body frame is FLU, ROS world ENU, optical frames x-right/y-down/z-forward. Convert units once. Keep the board's conventions explicit at the boundary; never fix a body-axis sign by reversing an unrelated rotor.
- Per station: `p_world = R p_part + t`, `d_world = R d_part`, `wrench_body = [d; (p - reference) × d] F`. Changing the chosen point along the shaft cannot change moment. A right-handed basis, unit direction, signed load and matching reference point are required. Scale torque rows by reciprocal reference length **only** when comparing rank/conditioning, not in physical dynamics.
- Physical response: start with `M ν̇ + C(ν)ν + D(ν_r)ν_r + g(η) = τ` for the stationary-water baseline, then verify the relative-current formulation against Fossen before enabling current. `M` includes rigid and added terms once; use measured/estimated CG and CB separately and positive definite inertials. Do not use shell solid volume or bounding-box volume for net displacement. Keep wet thrust separate from firmware demand and from rotor rendering.
- Numerical controls: zero wrench and stable attitude, equal/opposite force pair that produces a pure moment, pose-independent body wrench, free decay with no external input, positive/negative actuator tests, step-halving convergence, independent Octave/MSS comparison. Include a deliberately wrong sign or stale timestamp to show the evaluator detects it.
- Visual controls: overlay exact assembly and description from three views, check seven shaft locations (housing remains fixed), show forward/reverse/coast-down jointly with the signed RPM and wrench trace. Calibrate each camera's geometry against its own flat-port profile. Verify decoded front/down image frames, age/backpressure and real detector/flow outputs against held-out footage and truth. Do not apply Snell correction twice.

## Displacement and passive float validation

The [wall-clear control run](sim-mode-contract.md#wall-clear-control-course) rules out wall contact as a necessary cause of the post-disarm sinking. It does not identify real displacement. Keep the provisional model until subject to independent measurements; no power-on bench rehearsal is a substitute.

1. Weigh the completed, unpowered hull in its declared operating configuration, with ballast, seals, batteries, payload dummies and trapped/flooded spaces identified. Record uncertainty, trim references and the water density at the test site. Do not use STEP solid volume, an outer bounding box, or dry mass scaled to neutral by assumption.
2. In an operator-run, unpowered float test, use a tared restraint/load cell and record **signed** vertical restraint at several equilibrated immersions, including fully immersed. Report tare, fixture/cable buoyancy, bubbles, water ingress, pitch/roll and the measured immersion datum. With upward restraint positive, `F_restraint = mg − ρg V_sub(z)`. Derive the immersion curve and its uncertainty; do not treat the restraint reading alone as buoyancy. At free float, `V_sub = m/ρ`; at full immersion, an upward restoring reserve requires `ρ V_full > m` with an uncertainty margin. If the interval includes zero or the measured hull does not float shallow, keep that result and surface the vehicle/mission mismatch rather than making the simulator pass.
3. Hold out free-float depth and trim, plus upward and downward release trajectories observed with an independent depth/pose reference. Test equilibrium and heave decay against those releases, not against the mission that exposed the bug. A static curve validates net force, not drag, added mass, or center of buoyancy; use trim response and repeated free-decay trials to disambiguate, and keep unidentified terms provisional. Freeze model inputs and repeat the stock mission using the unchanged post-disarm checkpoint. Keep raw measurements local.

## Backend selection

The [backend pilot and decision](backend-pilot.md) records the measured result. Its original evaluation contract follows.

Pilot [Stonefish](https://stonefish.readthedocs.io/en/latest/theory.html) (geometry-derived marine forces, underwater rendering) versus locally installed [Gazebo Harmonic](https://gazebosim.org/docs/harmonic/ros_installation/) (existing Humble bridge and explicit coefficient control). Use the same course, motor/sensor profiles and recorded trajectories first; follow with closed-loop dynamics. Rank by steady real-time pacing on the RTX 2060, useful dual images through the actual ROS detector/flow path, quantitative dynamics agreement, and reproducible build/license status. A picture alone does not select a backend. Gazebo is the fallback if Stonefish cannot pass the clock/timing and graphics gates. Keep [MSS in Octave](https://github.com/cybergalactic/MSS) as an independent reference. Other candidates: [POSIM](https://github.com/IOES-Lab/POSIM) is on newer ROS/Gazebo; [HoloOcean](https://robots.et.byu.edu/holoocean/) warrants reconsideration if neither renderer reproduces useful optical behavior; [Isaac Sim](https://docs.isaacsim.omniverse.nvidia.com/latest/installation/requirements.html) exceeds the current GPU's published VRAM minimum. The [2025 comparison](https://discovery.ucl.ac.uk/id/eprint/10214438/) describes simulator features, not calibrated accuracy for this hull. See [refractive calibration](https://openaccess.thecvf.com/content/ICCV2025W/CVAUI%20%26%20AAMVEM/papers/Seegraber_A_Calibration_Tool_for_Refractive_Underwater_Vision_ICCVW_2025_paper.pdf) for why geometric ray fidelity and water appearance need separate checks.
