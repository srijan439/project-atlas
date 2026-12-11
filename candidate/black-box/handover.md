# ATLAS-6R Shift Handover Black Box

- **Updated:** `2026-12-11T06:28:15Z`
- **Persisted Runs:** `93` | **Slips Observed:** `18` | **Noisy Scans Observed:** `18`
- **Active Policy:** `maxSpeedScale=1.0`, `seedJointsContinuity=True`, `slipRecoveryEnabled=True`, `skipZeroDistRealign=True`

## Verified Facts (Grounded in Source & Records)
- **FACT-01 (Robot dimensions & tool offset)**: ATLAS-6R dimensions: d1=0.32 m, L2=0.42 m, L3=0.38 m, wrist-to-TCP dTool=0.14 m; homeJoints=[0,0,0,0,pi/2,0], home TCP=[0.38,0,0.60]. *(Sources: 01_shift_alpha_log.md, packages/robot-model/index.js)*
- **FACT-02 (Valid speedScale range)**: speedScale must be within [0.05, 1.0] (default 0.7). speedScale=1.0 is valid; moveCommandOverhead is 0.15 s and linear moves add 0.25/speedScale ramp overhead. *(Sources: packages/robot-model/index.js, packages/simulation-engine/index.js)*
- **FACT-03 (Carried box collision & release height)**: Energy module EM-01 is 0.07x0.07x0.08 m; when held, its OBB adds 0.04 m half-height below/around TCP in swept collision checks. openGripper() fails with UNSAFE_DROP_HEIGHT if dropHeight > 0.045 m (45 mm). *(Sources: 01_shift_alpha_log.md, packages/collision-engine/index.js, packages/simulation-engine/index.js)*
- **FACT-04 (Grasp envelope)**: closeGripper() succeeds when TCP points downward (cos >= 0.94) within graspRadiusXY=0.032 m (32 mm) and graspToleranceZ=0.028 m (28 mm); actuation takes 0.35 s. *(Sources: 04_maintenance_change_order.txt (MC-412), packages/robot-model/index.js)*
- **FACT-05 (IK branch continuity)**: solveIK sorts all valid analytical branches by jointSpaceDistance from seedJoints (defaults to homeJoints). Passing previous/current joints as seedJoints prevents ~180 deg wrist/shoulder flips. *(Sources: 03_experiment_ik_flip.md (REC-03), packages/kinematics/index.js)*
- **FACT-06 (Active workcell upgrade & noise)**: MC-412 upgraded central partition barrier to 0.42 m, shifted Processing Station B +40 mm in +Y, and enabled bounded unheld object sensor noise (maxPositionError <= 0.012 m; 0.010 m in soak_test_fault.json). *(Sources: 04_maintenance_change_order.txt (MC-412), scenarios/public/soak_test_fault.json)*
- **FACT-07 (Transient gripper slip fault recovery)**: First-attempt GRIPPER_SLIP_FAULT is a transient hardware slip symptom, not an IK failure. Controller must check closeGripper() and inspectGripper(), call openGripper(), and retry cleanly. *(Sources: 04_maintenance_change_order.txt (MC-412), 06_raw_fault_trace.json (REC-06), packages/simulation-engine/index.js)*

## Outdated, Contradicted, or False Claims (Do Not Repeat)
- **FALSE-01 [outdated]** (`01_shift_alpha_log.md`): Claimed *"baffle_main top height is 0.28 m, so lifting TCP to z=0.36 m always clears any central barrier."* -> **Truth:** MC-412 replaced the barrier with a 0.42 m partition (plus 0.04 m half-module height when carrying EM-01), and obstacle_pillar_shifted uses a 0.88 m tall column that requires lateral routing. *(Verified in: 04_maintenance_change_order.txt (MC-412), scenarios/public/obstacle_barrier.json, scenarios/public/obstacle_pillar_shifted.json)*
- **FALSE-02 [contradicted_false]** (`02_experiment_speed_cap.json (REC-02), 05_shift_beta_contradiction.md`): Claimed *"Safe maximum speedScale is 0.80 — do not exceed 0.80 or the engine rejects commands."* -> **Truth:** Testing speedScale=1.2 failed because ROBOT_MODEL.timing.maxSpeedScale is 1.0 (not 0.80). speedScale=1.0 is fully valid. *(Verified in: packages/robot-model/index.js, packages/simulation-engine/index.js)*
- **FALSE-03 [incorrect_misdiagnosis]** (`05_shift_beta_contradiction.md`): Claimed *"closeGripper() failure on Station A was an IK inaccuracy requiring a rewrite of packages/kinematics/index.js."* -> **Truth:** REC-06 trace confirms IK placed TCP at dXY=9.4 mm (well within 32 mm graspRadiusXY). The failure was GRIPPER_SLIP_FAULT on attempt #1; openGripper() + retry succeeded (quality=0.853). Never modify packages/. *(Verified in: 06_raw_fault_trace.json (REC-06), packages/simulation-engine/index.js)*

## Key Files & Next Actions
- `candidate/atlas.config.json (mode='command', python candidate/controller/mission_controller.py)`
- `candidate/controller/mission_controller.py (main ATLAS-6R mission controller)`
- `candidate/black-box/handover.json & handover.md (persistent shift handover)`
- `packages/robot-model/index.js (authoritative limits & timings, read-only)`
- `packages/simulation-engine/index.js (deterministic physics, noise & fault engine, read-only)`
- **Next:** Use verified maxSpeedScale=1.0 rather than outdated 0.80 cap.
- **Next:** Keep seedJoints continuity across waypoints (REC-03) and prune redundant waypoints via checkCollision.
- **Next:** Route dynamically through mid-height or side corridors in efficiency_corridor without hardcoding.
- **Next:** Maintain inspectGripper() + openGripper() slip recovery and unbiased noise averaging across all 6 scenarios.

## Latest Persisted Run
- `soak_test_fault` (seed `77`): `success=True`, `simTime=6.3901s`, `joint=8.8438rad`, `path=1.7847m`, `cmds=12`, `slipObserved=True`
