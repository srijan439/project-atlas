"""
PROJECT ATLAS — Level 2 Persistent Engineering Black Box (Shift Handover)

Persists verified shift handover knowledge (distilled from assessment/level-02/shift-records/)
plus cross-run operational state to `candidate/black-box/handover.json` and `handover.md`.
Uses atomic temp-file writes and handles missing, corrupted, or stale files safely.
"""

from __future__ import annotations

import argparse
import copy
import json
import os
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, List, Optional

BLACK_BOX_DIR = Path(__file__).resolve().parent
HANDOVER_JSON_PATH = BLACK_BOX_DIR / "handover.json"
HANDOVER_MD_PATH = BLACK_BOX_DIR / "handover.md"

SCHEMA_VERSION = 1
MAX_RECENT_RUNS = 10


def _utc_now() -> str:
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


def build_default_handover() -> Dict[str, Any]:
    """Build baseline handover knowledge grounded in verified source code & shift records."""
    return {
        "schemaVersion": SCHEMA_VERSION,
        "updatedAt": _utc_now(),
        "verifiedFacts": [
            {
                "id": "FACT-01",
                "topic": "Robot dimensions & tool offset",
                "fact": "ATLAS-6R dimensions: d1=0.32 m, L2=0.42 m, L3=0.38 m, wrist-to-TCP dTool=0.14 m; homeJoints=[0,0,0,0,pi/2,0], home TCP=[0.38,0,0.60].",
                "sources": ["01_shift_alpha_log.md", "packages/robot-model/index.js"],
            },
            {
                "id": "FACT-02",
                "topic": "Valid speedScale range",
                "fact": "speedScale must be within [0.05, 1.0] (default 0.7). speedScale=1.0 is valid; moveCommandOverhead is 0.15 s and linear moves add 0.25/speedScale ramp overhead.",
                "sources": ["packages/robot-model/index.js", "packages/simulation-engine/index.js"],
            },
            {
                "id": "FACT-03",
                "topic": "Carried box collision & release height",
                "fact": "Energy module EM-01 is 0.07x0.07x0.08 m; when held, its OBB adds 0.04 m half-height below/around TCP in swept collision checks. openGripper() fails with UNSAFE_DROP_HEIGHT if dropHeight > 0.045 m (45 mm).",
                "sources": ["01_shift_alpha_log.md", "packages/collision-engine/index.js", "packages/simulation-engine/index.js"],
            },
            {
                "id": "FACT-04",
                "topic": "Grasp envelope",
                "fact": "closeGripper() succeeds when TCP points downward (cos >= 0.94) within graspRadiusXY=0.032 m (32 mm) and graspToleranceZ=0.028 m (28 mm); actuation takes 0.35 s.",
                "sources": ["04_maintenance_change_order.txt (MC-412)", "packages/robot-model/index.js"],
            },
            {
                "id": "FACT-05",
                "topic": "IK branch continuity",
                "fact": "solveIK sorts all valid analytical branches by jointSpaceDistance from seedJoints (defaults to homeJoints). Passing previous/current joints as seedJoints prevents ~180 deg wrist/shoulder flips.",
                "sources": ["03_experiment_ik_flip.md (REC-03)", "packages/kinematics/index.js"],
            },
            {
                "id": "FACT-06",
                "topic": "Active workcell upgrade & noise",
                "fact": "MC-412 upgraded central partition barrier to 0.42 m, shifted Processing Station B +40 mm in +Y, and enabled bounded unheld object sensor noise (maxPositionError <= 0.012 m; 0.010 m in soak_test_fault.json).",
                "sources": ["04_maintenance_change_order.txt (MC-412)", "scenarios/public/soak_test_fault.json"],
            },
            {
                "id": "FACT-07",
                "topic": "Transient gripper slip fault recovery",
                "fact": "First-attempt GRIPPER_SLIP_FAULT is a transient hardware slip symptom, not an IK failure. Controller must check closeGripper() and inspectGripper(), call openGripper(), and retry cleanly.",
                "sources": ["04_maintenance_change_order.txt (MC-412)", "06_raw_fault_trace.json (REC-06)", "packages/simulation-engine/index.js"],
            },
        ],
        "outdatedOrFalseClaims": [
            {
                "id": "FALSE-01",
                "claim": "baffle_main top height is 0.28 m, so lifting TCP to z=0.36 m always clears any central barrier.",
                "source": "01_shift_alpha_log.md",
                "status": "outdated",
                "truth": "MC-412 replaced the barrier with a 0.42 m partition (plus 0.04 m half-module height when carrying EM-01), and obstacle_pillar_shifted uses a 0.88 m tall column that requires lateral routing.",
                "verifiedIn": ["04_maintenance_change_order.txt (MC-412)", "scenarios/public/obstacle_barrier.json", "scenarios/public/obstacle_pillar_shifted.json"],
            },
            {
                "id": "FALSE-02",
                "claim": "Safe maximum speedScale is 0.80 — do not exceed 0.80 or the engine rejects commands.",
                "source": "02_experiment_speed_cap.json (REC-02), 05_shift_beta_contradiction.md",
                "status": "contradicted_false",
                "truth": "Testing speedScale=1.2 failed because ROBOT_MODEL.timing.maxSpeedScale is 1.0 (not 0.80). speedScale=1.0 is fully valid.",
                "verifiedIn": ["packages/robot-model/index.js", "packages/simulation-engine/index.js"],
            },
            {
                "id": "FALSE-03",
                "claim": "closeGripper() failure on Station A was an IK inaccuracy requiring a rewrite of packages/kinematics/index.js.",
                "source": "05_shift_beta_contradiction.md",
                "status": "incorrect_misdiagnosis",
                "truth": "REC-06 trace confirms IK placed TCP at dXY=9.4 mm (well within 32 mm graspRadiusXY). The failure was GRIPPER_SLIP_FAULT on attempt #1; openGripper() + retry succeeded (quality=0.853). Never modify packages/.",
                "verifiedIn": ["06_raw_fault_trace.json (REC-06)", "packages/simulation-engine/index.js"],
            },
        ],
        "keyFiles": [
            "candidate/atlas.config.json (mode='command', python candidate/controller/mission_controller.py)",
            "candidate/controller/mission_controller.py (main ATLAS-6R mission controller)",
            "candidate/black-box/handover.json & handover.md (persistent shift handover)",
            "packages/robot-model/index.js (authoritative limits & timings, read-only)",
            "packages/simulation-engine/index.js (deterministic physics, noise & fault engine, read-only)",
        ],
        "nextActions": [
            "Use verified maxSpeedScale=1.0 rather than outdated 0.80 cap.",
            "Keep seedJoints continuity across waypoints (REC-03) and prune redundant waypoints via checkCollision.",
            "Route dynamically through mid-height or side corridors in efficiency_corridor without hardcoding.",
            "Maintain inspectGripper() + openGripper() slip recovery and unbiased noise averaging across all 6 scenarios.",
        ],
        "handoverState": {
            "runCount": 0,
            "lastRun": None,
            "observedFaults": {
                "slipFaultCount": 0,
                "noiseSeenCount": 0,
            },
            "policy": {
                "maxSpeedScale": 1.0,
                "seedJointsContinuity": True,
                "slipRecoveryEnabled": True,
                "skipZeroDistRealign": True,
            },
            "recentRuns": [],
        },
    }


def _atomic_write_text(target: Path, content: str) -> None:
    """Write text atomically to target via temp file + fsync + os.replace."""
    target.parent.mkdir(parents=True, exist_ok=True)
    tmp_path = target.with_name(f".{target.name}.tmp.{os.getpid()}")
    with open(tmp_path, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(content)
        fh.flush()
        os.fsync(fh.fileno())
    os.replace(tmp_path, target)


def _sanitize_handover(data: Any) -> Optional[Dict[str, Any]]:
    """Validate loaded JSON and clamp stale/out-of-range fields; return None if invalid."""
    if not isinstance(data, dict):
        return None
    if data.get("schemaVersion") != SCHEMA_VERSION:
        return None
    state = data.get("handoverState")
    if not isinstance(state, dict):
        return None

    default = build_default_handover()
    # Keep canonical static knowledge up to date while preserving persisted runtime state
    merged = copy.deepcopy(default)
    merged["updatedAt"] = str(data.get("updatedAt") or _utc_now())

    obs_faults = state.get("observedFaults") if isinstance(state.get("observedFaults"), dict) else {}
    policy_in = state.get("policy") if isinstance(state.get("policy"), dict) else {}
    recent_in = state.get("recentRuns") if isinstance(state.get("recentRuns"), list) else []

    speed = policy_in.get("maxSpeedScale", 1.0)
    try:
        speed = max(0.05, min(1.0, float(speed)))
    except (TypeError, ValueError):
        speed = 1.0

    merged["handoverState"] = {
        "runCount": max(0, int(state.get("runCount", 0) or 0)),
        "lastRun": state.get("lastRun") if isinstance(state.get("lastRun"), dict) else None,
        "observedFaults": {
            "slipFaultCount": max(0, int(obs_faults.get("slipFaultCount", 0) or 0)),
            "noiseSeenCount": max(0, int(obs_faults.get("noiseSeenCount", 0) or 0)),
        },
        "policy": {
            "maxSpeedScale": speed,
            "seedJointsContinuity": bool(policy_in.get("seedJointsContinuity", True)),
            "slipRecoveryEnabled": bool(policy_in.get("slipRecoveryEnabled", True)),
            "skipZeroDistRealign": bool(policy_in.get("skipZeroDistRealign", True)),
        },
        "recentRuns": [r for r in recent_in if isinstance(r, dict)][-MAX_RECENT_RUNS:],
    }
    return merged


def render_handover_markdown(data: Dict[str, Any]) -> str:
    """Render a concise human/LLM-readable markdown summary of the Black Box."""
    st = data["handoverState"]
    pol = st["policy"]
    lines: List[str] = [
        "# ATLAS-6R Shift Handover Black Box",
        "",
        f"- **Updated:** `{data['updatedAt']}`",
        f"- **Persisted Runs:** `{st['runCount']}` | **Slips Observed:** `{st['observedFaults']['slipFaultCount']}` | **Noisy Scans Observed:** `{st['observedFaults']['noiseSeenCount']}`",
        f"- **Active Policy:** `maxSpeedScale={pol['maxSpeedScale']}`, `seedJointsContinuity={pol['seedJointsContinuity']}`, `slipRecoveryEnabled={pol['slipRecoveryEnabled']}`, `skipZeroDistRealign={pol['skipZeroDistRealign']}`",
        "",
        "## Verified Facts (Grounded in Source & Records)",
    ]
    for f in data["verifiedFacts"]:
        lines.append(f"- **{f['id']} ({f['topic']})**: {f['fact']} *(Sources: {', '.join(f['sources'])})*")

    lines.extend(["", "## Outdated, Contradicted, or False Claims (Do Not Repeat)"])
    for c in data["outdatedOrFalseClaims"]:
        lines.append(
            f"- **{c['id']} [{c['status']}]** (`{c['source']}`): Claimed *\"{c['claim']}\"* -> **Truth:** {c['truth']} *(Verified in: {', '.join(c['verifiedIn'])})*"
        )

    lines.extend(["", "## Key Files & Next Actions"])
    for kf in data["keyFiles"]:
        lines.append(f"- `{kf}`")
    for act in data["nextActions"]:
        lines.append(f"- **Next:** {act}")

    if st["lastRun"]:
        lr = st["lastRun"]
        lines.extend([
            "",
            "## Latest Persisted Run",
            f"- `{lr.get('scenarioId')}` (seed `{lr.get('seed')}`): `success={lr.get('success')}`, `simTime={lr.get('simTime')}s`, `joint={lr.get('totalJointMovement')}rad`, `path={lr.get('endEffectorPathLength')}m`, `cmds={lr.get('commandCount')}`, `slipObserved={lr.get('slipFaultObserved')}`",
        ])

    return "\n".join(lines) + "\n"


def load_handover(json_path: Path = HANDOVER_JSON_PATH) -> Dict[str, Any]:
    """Load persisted handover from disk; safely recover on missing or corrupted files."""
    if not json_path.exists():
        return build_default_handover()
    try:
        raw = json_path.read_text(encoding="utf-8")
        parsed = json.loads(raw)
        sanitized = _sanitize_handover(parsed)
        if sanitized is not None:
            return sanitized
    except (OSError, json.JSONDecodeError, ValueError, TypeError):
        pass
    return build_default_handover()


def save_handover(
    data: Dict[str, Any],
    json_path: Path = HANDOVER_JSON_PATH,
    md_path: Optional[Path] = HANDOVER_MD_PATH,
) -> Dict[str, Any]:
    """Atomically persist handover JSON (and markdown summary if md_path is given)."""
    clean = _sanitize_handover(data) or build_default_handover()
    clean["updatedAt"] = _utc_now()
    _atomic_write_text(json_path, json.dumps(clean, indent=2) + "\n")
    if md_path is not None:
        _atomic_write_text(md_path, render_handover_markdown(clean))
    return clean


def record_run(
    summary: Dict[str, Any],
    json_path: Path = HANDOVER_JSON_PATH,
    md_path: Optional[Path] = HANDOVER_MD_PATH,
) -> Dict[str, Any]:
    """Load handover, append a mission run record, update counters, and save atomically."""
    data = load_handover(json_path)
    st = data["handoverState"]
    st["runCount"] += 1
    if summary.get("slipFaultObserved"):
        st["observedFaults"]["slipFaultCount"] += 1
    if summary.get("noiseObserved"):
        st["observedFaults"]["noiseSeenCount"] += 1

    entry = {
        "timestamp": _utc_now(),
        "scenarioId": summary.get("scenarioId"),
        "seed": summary.get("seed"),
        "success": bool(summary.get("success")),
        "simTime": summary.get("simTime"),
        "totalJointMovement": summary.get("totalJointMovement"),
        "endEffectorPathLength": summary.get("endEffectorPathLength"),
        "commandCount": summary.get("commandCount"),
        "slipFaultObserved": bool(summary.get("slipFaultObserved")),
        "noiseObserved": bool(summary.get("noiseObserved")),
    }
    st["lastRun"] = entry
    st["recentRuns"] = (st["recentRuns"] + [entry])[-MAX_RECENT_RUNS:]
    return save_handover(data, json_path=json_path, md_path=md_path)


def main() -> None:
    parser = argparse.ArgumentParser(description="ATLAS-6R Black Box Handover CLI")
    parser.add_argument("--init", action="store_true", help="Initialize handover.json and handover.md if missing")
    parser.add_argument("--summary", action="store_true", help="Print human-readable handover summary")
    parser.add_argument("--record-demo", metavar="SCENARIO", help="Record a sample handover entry for verification")
    args = parser.parse_args()

    if args.init:
        saved = save_handover(load_handover())
        print(f"[black-box] initialized runCount={saved['handoverState']['runCount']} at {HANDOVER_JSON_PATH}")
    if args.record_demo:
        saved = record_run({
            "scenarioId": args.record_demo,
            "seed": 42,
            "success": True,
            "simTime": 0.0,
            "totalJointMovement": 0.0,
            "endEffectorPathLength": 0.0,
            "commandCount": 0,
            "slipFaultObserved": False,
            "noiseObserved": False,
        })
        print(f"[black-box] recorded demo runCount={saved['handoverState']['runCount']}")
    if args.summary or (not args.init and not args.record_demo):
        print(render_handover_markdown(load_handover()))


if __name__ == "__main__":
    main()
