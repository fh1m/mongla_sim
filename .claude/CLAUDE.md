# Mongla_Sim

Mongla's independent verification workspace for marine dynamics, Hengla, sensor and camera pipelines, autonomy, and operator tooling. Do not mistake the archived Pixhawk/Jetson simulator for this vehicle.

## Boundaries
- Read the sibling autonomy workspace and ecosystem repositories as reference only. Build, test, and generate from isolated copies into this workspace; do not rewrite their generated docs, installs or branches.
- Simulation never auto-discovers hardware or exchanges commands with physical endpoints. Use isolated ROS domains/transport and explicit virtual endpoints. Hardware-in-the-loop is separate, output-inhibited and operator-authorized.
- Shared Onshape is read-only. Raw responses, exact unapproved CAD, private calibration logs and credentials stay under ignored local storage (credentials in their existing credential store). Do not publish without permission and asset clearance.

## Engineering
- Keep one canonical vehicle description. Generate URDF and simulator configuration from it. Record frame conventions, signed loads, units, firmware/CAD pins and the provenance of every coefficient. Do not infer force from a demand, solid volume from an assembly envelope, or health from a plausible number.
- Use bounded experiments with positive and negative controls. Document questions, equations, assumptions, primary references, rejected alternatives, measurements and reversal criteria in `docs/designs/`. Label estimates, simulated results, measured results and unexecuted gates. A successful launch is not a passing run.
- Read real interfaces before proposing replacements. Reuse firmware and ROS code through adapters; don't duplicate controller math or weaken gates to make tests pass.
- Inspect what the simulator shows, then cross-check it against data: CAD and TF from multiple views, signed rotor speed and thrust, camera images and frame ages, mission behavior and faults. Preserve repeatable scenario inputs, captures and exact commands with a run's report.
- Follow the useful Mongla_ws practices, not its vehicle deployment setup. Explain what runs today, what is built but unverified, and what is blocked. Keep [known issues](../docs/known-issues.md) as the operator-facing defect register; add or update verification evidence with the behavior change, not later.
- Every operator command in docs must have an installed entrypoint and be exercised in its owning runtime. A new guard needs an observed rejection or a negative test; a new capability needs an actual caller. Record the loaded pin, settings and producer path. Run the [operator contract checks](../docs/designs/verification.md#keep-the-operator-contract-in-sync) when changing entrypoints, docs or acceptance bars. A local patch in an isolated dependency is an experimental input, never evidence for stock source.
- Use one owner for command authority and one configuration source per behavior. Prefer a small package-local adapter over copying production logic or starting a second helm. Keep generated artifacts out of source and preserve the archived branch rather than updating it in place.
- Keep `.claude/context/` for short, sourced navigation notes; `.agent/HANDOFF.md` for current state and next steps when requested. Inspect upstream Claude hooks for useful checks, but do not copy `settings.local.json`, install/deploy hooks, permission lists, agents or vehicle credentials. Hooks, if needed, must be deterministic, small and tested.
