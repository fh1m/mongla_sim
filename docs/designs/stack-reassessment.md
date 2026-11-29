# Simulator stack reassessment — 2026-11-28

**Status: initial recommendation, not the final backend decision.** No new simulator benchmark, installation, board access, or backend migration in this review. Local runtime results are in [backend-pilot.md](backend-pilot.md); the evidence below does not turn fixture checks into wet validation.

## Recommendation and what would overturn it

- Keep Harmonic/DART as the single initial integration dynamics owner. On the existing Jammy/Humble machine it already runs two valid 720p streams through production ingress at ~30 Hz while moving, and signed force/torque and an added-mass case agree with an independent Octave check. The 30 Hz result is delivered rate, not capture age, and the dynamics case is a neutral synthetic fixture. No evidence yet supports using current, full added-mass coupling, or configured restoring/drag without separate tests.
- Prefer a side-by-side Noble/Jazzy + Harmonic smoke test before investing in more Humble compatibility shims if deployment parity is the priority. Humble/Fortress is the nominal pairing but would throw away the verified Harmonic baseline; Humble/Harmonic has a supported installation path but is non-default. Change packaging independently from dynamics. No migration in the protected repo.
- Give Stonefish a fair optical rematch, not co-ownership of physics. Reproduce a calibrated, timestamped trajectory once and replay it into both renderers. Compare optics against held-out real footage (known distance targets, texture, lighting, ports), production detector and flow, CPU/GPU load, frame age and gaps, and repeated teardown. Copying a color palette is not modeling refraction, distance-dependent attenuation or backscatter. A positive optics result can justify a separate replay lane; replacing the live integration backend would additionally require dynamics, timing, and setup parity. Earlier mode/quality differed and Stonefish's front stream reached 24.32 Hz plus teardown failure, so that pilot cannot rank universal fidelity.
- POSIM is a serious source of future sensor/world assets, not a demonstrated Humble drop-in. DAVE's Jazzy/Harmonic branch is a closer source for individual reusable plugins. HoloOcean is a serious perception/sonar or alternate custom-dynamics candidate, contingent on local build, GPU budget, timestamp and licensing checks. Isaac/MarineGym is not the default device path; current vendor requirements for Isaac 5.1/6.0 exceed the RTX 2060's 6 GiB, and MarineGym's RL throughput is not production control/vision interoperability. Webots has real immersion facilities but no evidence yet of lower integration cost or better optics. Keep Classic/UUVSim as historical references, not the runtime.
- Keep Octave/MSS independent, with one canonical set of provenance-tagged model inputs and matched trace outputs. A second runtime applying the same forces or a Python mock admitting firmware commands would defeat the comparison. ArduPilot/PX4 are useful precedents for host-build seams and clock ownership, not substitutes for Hengla. Emulation is a selective test tool, not a claim of real GPIO, RTOS core scheduling, DShot timing or wet thrust.

## Evidence and rejected extrapolations

| Source family and evidence | Decision relevance / limit |
|---|---|
| [Official ROS/Gazebo pairing](https://gazebosim.org/docs/latest/ros_installation/), [release table](https://gazebosim.org/docs/latest/releases/) | Jazzy/Harmonic is the standard pairing; Humble/Fortress is standard. Gazebo lists Fortress May 2027, Harmonic May 2029, Jetty May 2031. [ROS REP-2000](https://raw.githubusercontent.com/ros-infrastructure/rep/master/rep-2000.rst) independently lists Humble May 2027 and Jazzy May 2029; Jammy arm64 and Noble arm64 are respectively Tier 1. |
| [Harmonic highlights](https://github.com/gazebosim/gz-harmonic/blob/main/highlights.md), [added-mass issue](https://github.com/gazebosim/gz-sim/issues/1462), [current-relative theory](https://gazebosim.org/api/sim/10/theory_hydrodynamics.html), [maintainer backport post](https://discourse.openrobotics.org/t/buoyancy-and-hydrodynamics-improvements-across-gazebo/54407) | Use exactly one added-mass owner. The maintainer reports backports including Harmonic, but a branch merge or Sim 10 documentation does not prove what is in installed 8.15.0. Check installed behavior with fluid-relative and rotated coupled cases. [Issue #3530](https://github.com/gazebosim/gz-sim/issues/3530) is an ODE assertion on `main` that also reproduced before the suspected change, not evidence of a DART regression. |
| [Sim 8 Thruster API](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1Thruster.html), [Harmonic image bridge guide](https://gazebosim.org/docs/harmonic/migrating_gazebo_classic_ros2_packages/) | Compare the one-way image bridge if timing warrants it; units of thrust and angular velocity differ and the plugin alone is not a measured A2212/ESC model. |
| [Stonefish theory](https://stonefish.readthedocs.io/en/latest/theory.html), [ROS adapter](https://github.com/patrykcieslak/stonefish_ros2), [marine robotics Discourse](https://discourse.openrobotics.org/t/simulating-a-ros2-biomimetic-auv-gazebo-dave-or-stonefish/52325) | Geometry-driven buoyancy/drag and water optics are compelling. The documented added-mass approximation is not an arbitrary measured coupled matrix. Community field experience includes Gazebo tuning difficulty and ongoing Stonefish deployments, not controlled comparative numbers. |
| [HoloOcean Fossen API](https://byu-holoocean.github.io/holoocean-docs/v2.0.1/agents/docs/fossen-based-dynamics.html), [2.4.0 changelog](https://byu-holoocean.github.io/holoocean-docs/v2.4.0/changelog/changelog.html) | Custom dynamics is a credible route and not just builtin Unreal hydrodynamics. 2.4.0 (Nov 2026) reports new sonar, waves and ROS 2 sensor publishing. Version-match all APIs; these do not demonstrate the target GPU, image age or assets licensing. |
| [DAVE paper](https://arxiv.org/abs/2209.02862), [POSIM repository](https://github.com/IOES-Lab/POSIM), [migration announcement](https://discourse.openrobotics.org/t/introducing-posim-project-dave-ported-to-ros-2-lyrical-gazebo-jetty-and-www-posim-web-and-desktop-application-for-windows-linux-and-macos/59759) | New POSIM targets Lyrical/Jetty, not Humble. Do not assume the desktop offering and open-source repo have identical camera implementations or distribution terms. |
| [2025 comparative review](https://arxiv.org/abs/2504.06245), [URoBench](https://doi.org/10.1109/OCEANS51537.2024.10682284), [2026 seabed comparison](https://www.sciencedirect.com/science/article/pii/S0029801826029185) | Complementary literature: capability review, RL efficiency, and seabed locomotion respectively; none settles custom free-swimming controller or pool optical fidelity. The latter is a search/metadata lead, not independently reproduced results. |
| [NVIDIA requirements](https://docs.isaacsim.omniverse.nvidia.com/6.0.0/installation/requirements.html), [MarineGym](https://github.com/Marine-RL/MarineGym), [Webots Fluid](https://www.cyberbotics.com/doc/reference/fluid?version=R2021a), [Classic UUVSim](https://github.com/uuvsimulator/uuv_simulator), [NUS Unity simulator](https://github.com/org-arl/UWRoboticsSimulator), [UNav-Sim paper](https://arxiv.org/abs/2310.11927) | Alternatives are real but solve different problems: RL throughput, immersion, legacy models, or optical research. None has run this production stack. |
| [MSS](https://github.com/cybergalactic/MSS), [ArduPilot JSON SITL](https://github.com/ardupilot/ardupilot/blob/master/libraries/SITL/examples/JSON/readme.md), [PX4 modern Gazebo clock](https://docs.px4.io/main/en/sim_gazebo_gz/index), [Espressif matrix](https://github.com/espressif/esp-toolchain-docs/blob/main/qemu/README.md), [Wokwi Pico 2 support](https://docs.wokwi.com/parts/board-pi-pico-2) | Native host app plus injected plant is a proven pattern. Espressif QEMU lacks I²C in its documented matrix; Wokwi's Pico 2 omits some PIO instructions and a second core. No local firmware binary emulation parity proven. |
| [AQUALOC](https://www.lirmm.fr/aqualoc/), [FLSea](https://doi.org/10.1002/rob.70291), [rosbag2](https://github.com/ros2/rosbag2), [Reddit AUV discussion](https://www.reddit.com/r/ROS/comments/1v0d0qs/auv_simulator_suggestion/) | Public datasets provide robustness leads, not this lens/floor/lighting or independent pool ground truth. Rosbag timestamp support is distro-dependent and not capture age. Reddit was discoverable in search but direct fetch failed; no ranking relies on it. |

## Search ledger

32 public queries in the main pass (plus direct verification attempts; direct fetches not counted). Queries below are shortened for readability, in execution order. A search returning an inconclusive result was not treated as a verified claim.

1. Gazebo Harmonic Humble Jazzy official pairing
2. Harmonic DART added mass / Coriolis double counting
3. Sim 8 underwater thruster units / coefficient API
4. Gazebo relative current / graded buoyancy
5. DART velocity coupling issues
6. ros_gz image rate / EGL issues
7. Stonefish dynamics / Jazzy support
8. HoloOcean 2 Fossen Linux / ROS 2
9. Recent marine robotics simulator reviews
10. DAVE Harmonic migration
11. POSIM lineage and paper
12. Classic UUV Simulator archive / EOL
13. Isaac requirements / MarineGym
14. Webots marine immersion / ROS 2
15. UWSim / Unity / UNav-Sim distinctions
16. MSS license / Octave / companion Python simulator
17. ArduPilot external JSON physics and time
18. PX4 Gazebo clock and HIL boundary
19. Espressif QEMU and host apps / peripherals
20. Reddit and Discourse comparisons
21. URoBench scope and comparisons
22. Gazebo LTS release dates
23. ROS distribution dates and Ubuntu arm64 tiers (search inconclusive; verified in official REP repository instead)
24. MarineGym primary repository and provenance
25. Stonefish Humble timestamp error and shutdown
26. POSIM underwater shader distinction
27. Renode RP2350 PIO support (unconfirmed)
28. Wokwi RP2350 hardware support
29. rosbag2 distributed timestamps / loss counters
30. Tagged Gazebo 8.15.0 and hydrodynamics backport (inclusion unconfirmed)
31. BlueOS / ArduSub SITL and custom dynamics
32. Underwater monocular and visual-inertial datasets

## Field-proven patterns, and their limits

A second eight-query pass brings the main search count to **40** (CougUV HIL; Girona tank and harbor; MBARI Gazebo and Stonefish; field trials and ID; physics-grounded rendering; LRAUV field paper; BlueROV2 identified dynamics; underwater image formation).

- **MBARI/OSRF:** [LRAUV source](https://github.com/osrf/lrauv) and [Player et al.](https://arxiv.org/abs/2311.10377) demonstrate a Gazebo system that can run real controller code and supported development of a multi-AUV field experiment. They used environment data and reported a faster-than-real-time CI stress test, not a two-camera test or seven-propulsor calibration. Borrow the real-software seam and scenario replay, not Tethys coefficients or speed claims.
- **BYU CougUV:** [OCEANS 2025 HIL paper, §V](https://arxiv.org/html/2511.07687v1) fed synthetic sensor data into the real software and returned actuator outputs. It reports comparable depth response, weaker surface-heading agreement (partially emerged fin behavior was absent), and better submerged agreement. More than 50 simulated tuning runs do not imply 50 wet trials. Borrow explicit sensor rates/noise and sim-vs-field residuals; treat mismatch as evidence, not as an exception to tune away.
- **University of Girona:** [Stonefish docking paper](https://arxiv.org/abs/2603.12020) reports >90% in simulation and successful physical tank validation, with no numeric wet success rate in the abstract. [TWINBOT](https://dugi-doc.udg.edu/bitstream/10256/25575/1/trpr_20240709.pdf) reports the software architecture in sim and tank. [TRITON's harbor trial](https://pmc.ncbi.nlm.nih.gov/articles/PMC5087461/) is distinct, not Stonefish-to-sea proof. Stonefish deserves a full fair comparison, not dismissal because of the first local pilot.
- **Model identification:** [BlueROV2 benchmark](https://www.mdpi.com/2077-1312/10/12/1898) is a useful precedent for fitting a model to physical experiments and evaluating other runs; its coefficients are not transferable. For this hull, measure force vs signed RPM, then separate trim/restoring, free decay or powered steps, and held-out combined-axis motion before deciding whether the renderer or plant is the limiting error.
- **Optics:** [revised image formation](https://openaccess.thecvf.com/content_cvpr_2018/html/Akkaynak_A_Revised_Underwater_CVPR_2018_paper.html) separates direct attenuation and backscatter; [Sea-Thru](https://openaccess.thecvf.com/content_CVPR_2019/html/Akkaynak_Sea-Thru_A_Method_for_Removing_Water_From_Underwater_Images_CVPR_2019_paper.html) exploits known range. [OceanSim](https://arxiv.org/abs/2503.01074) and [2026 Stonefish extension](https://arxiv.org/abs/2608.26888) are promising sensor-grounded research leads, not verified drop-ins. Proposed capture: known-distance gray/color and geometric targets, logged exposure/white balance, fixed port and camera settings, a surveyed stationary control and repeatable forward/downward translation with independent reference; fit on one set of passes and score on held-out passes under changed range/lighting.

## Decision frontier

The owner selected firmware first over optics and clarified that the milestone serves the full stack: get the driven seven-propeller simulation running, reuse the earlier competition environments, then improve optical realism. Use Gazebo, Stonefish, or other tools where they earn their role; do not require multiple live dynamics owners. An independent optical pass reported 36 further search executions (overlap with the main pass, not 76 unique queries): [Stonefish environment](https://stonefish.readthedocs.io/en/latest/environment.html) has native water scattering/absorption; [POSIM rendering](https://ioes-lab.github.io/POSIM/underwater-rendering.html) offers range-dependent styling but does not change numerical depth; [refractive calibration](https://openaccess.thecvf.com/content/ICCV2025W/CVAUI%20%26%20AAMVEM/html/Seegraber_A_Calibration_Tool_for_Refractive_Underwater_Vision_ICCVW_2025_paper.html) supplies a separate geometric reference. No optical renderer or distro migration is locked in. Freeze optics criteria when the driven baseline is ready.

The archived simulator is an asset and scenario source, not an implied controller dependency. The archive has 337 tracked paths across six packages. The [competition-world port](competition-worlds.md) records the compatible scenes and excluded runtime systems; redistribution clearance remains separate from local load and drive evidence. Do not start legacy ArduSub, author an ACK substitute or route simulation to hardware.
