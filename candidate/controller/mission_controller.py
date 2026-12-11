"""
PROJECT ATLAS — Python Candidate Mission Controller

Level 1: Dynamic 3D obstacle-avoiding pick-and-place using solveIK + checkCollision
with a lazy A* joint-space roadmap, unbiased noise filtering, and slip recovery.
"""

from __future__ import annotations

import heapq
import math
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "sdk" / "python"))
sys.path.insert(0, str(REPO_ROOT / "candidate" / "black-box"))

from atlas_client import AtlasClient  # noqa: E402
from black_box import load_handover, record_run  # noqa: E402

DEFAULT_SPEED = 0.75
LINEAR_SPEED = 0.5
HOVER_CLEARANCE = 0.09
RELEASE_CLEARANCE = 0.002
SHOULDER_Z = 0.32
MAX_WRIST_REACH = 0.78
NUM_POSE_SAMPLES = 5
MAX_GRASP_ATTEMPTS = 4


def _require_ok(res: Dict[str, Any], action: str) -> Dict[str, Any]:
    """Raise a clear error if a simulator tool call fails."""
    if not res.get("ok"):
        raise RuntimeError(
            f"{action} failed [{res.get('code')}]: {res.get('message')} | details={res.get('details')}"
        )
    return res


def _joint_dist(q1: List[float], q2: List[float]) -> float:
    """Weighted Euclidean distance in joint space (base/shoulder weigh slightly more)."""
    weights = (1.2, 1.2, 1.0, 0.6, 0.6, 0.4)
    return math.sqrt(sum(w * (a - b) ** 2 for w, a, b in zip(weights, q1, q2)))


def _is_reachable_tcp(pos: List[float], workspace: Dict[str, float]) -> bool:
    """Fast geometric filter against workspace bounds and shoulder reach sphere."""
    x, y, z = pos
    if not (workspace["xMin"] + 0.04 <= x <= workspace["xMax"] - 0.04):
        return False
    if not (workspace["yMin"] + 0.04 <= y <= workspace["yMax"] - 0.04):
        return False
    if not (workspace["zMin"] + 0.12 <= z <= workspace["zMax"] - 0.04):
        return False
    if math.hypot(x, y) < 0.14:
        return False
    dist_shoulder = math.sqrt(x * x + y * y + (z - SHOULDER_Z) ** 2)
    return dist_shoulder <= MAX_WRIST_REACH


def _solve_free_ik_branches(
    client: AtlasClient,
    pos: List[float],
    yaw: float,
    seed_joints: List[float],
    safety_margin: float,
    max_branches: int = 2,
) -> List[List[float]]:
    """Return up to max_branches collision-free IK solutions sorted near seed_joints."""
    pose = client.create_top_down_pose(pos, yaw)
    ik = client.solve_ik(pose, {"seedJoints": seed_joints})
    if not ik.get("ok"):
        return []

    solutions = ik["data"].get("allSolutions") or [{"joints": ik["data"]["joints"]}]
    valid: List[List[float]] = []
    for sol in solutions:
        q = sol["joints"] if isinstance(sol, dict) else sol
        col = client.check_collision(q, {"safetyMargin": safety_margin})
        if col.get("ok") and not col["data"]["colliding"]:
            valid.append(q)
            if len(valid) >= max_branches:
                break
    return valid


def _generate_candidate_waypoints(
    start_pos: List[float],
    goal_pos: List[float],
    env: Dict[str, Any],
) -> List[List[float]]:
    """Generate dynamic 3D waypoints around obstacles and open workspace corridors."""
    ws = env["workspace"]
    obstacles = env.get("obstacles", [])
    pts: List[List[float]] = []

    mid_x = 0.5 * (start_pos[0] + goal_pos[0])
    mid_y = 0.5 * (start_pos[1] + goal_pos[1])

    # Local escape points around start and goal (lateral and vertical)
    for base_p in (start_pos, goal_pos):
        bx, by, bz = base_p
        for z_high in (0.46, 0.62, 0.78, 0.90):
            pts.append([bx, by, z_high])
        for dx_off in (-0.14, 0.0, 0.14):
            for dy_off in (-0.18, 0.0, 0.18):
                if dx_off == 0.0 and dy_off == 0.0:
                    continue
                pts.append([bx + dx_off, by + dy_off, bz])
                pts.append([bx + dx_off, by + dy_off, max(0.32, bz + 0.12)])

    # Overhead lift points above midpoint
    for z_high in (0.46, 0.62, 0.78, 0.90):
        pts.append([mid_x, mid_y, z_high])

    # Detour points directly derived from each scanned obstacle
    pad = 0.15
    for obs in obstacles:
        cx, cy, cz = obs["position"]
        if obs.get("type") == "cylinder":
            hx = hy = obs["radius"]
            hz = obs["height"] / 2.0
        else:
            sx, sy, sz = obs["size"]
            r_xy = 0.5 * math.hypot(sx, sy) if abs(obs.get("yaw", 0.0)) > 1e-3 else None
            hx = r_xy if r_xy is not None else sx / 2.0
            hy = r_xy if r_xy is not None else sy / 2.0
            hz = sz / 2.0

        pts.append([cx, cy, cz + hz + pad])
        pts.append([cx, cy, cz + hz + pad + 0.10])

        for z_side in (0.28, 0.45, 0.64):
            for dx_sign in (-1.0, 0.0, 1.0):
                for dy_sign in (-1.0, 0.0, 1.0):
                    if dx_sign == 0.0 and dy_sign == 0.0:
                        continue
                    pts.append([cx + dx_sign * (hx + pad), cy + dy_sign * (hy + pad), z_side])

    # General radial corridor points (inner, mid, outer) across y lanes
    for x in (0.20, 0.34, 0.50, 0.66):
        for y in (-0.36, -0.18, 0.0, 0.18, 0.36):
            for z in (0.30, 0.42, 0.54, 0.72):
                pts.append([x, y, z])

    # Deduplicate roughly on a 2 cm grid and filter by workspace/reach
    seen = set()
    filtered: List[List[float]] = []
    for p in pts:
        if not _is_reachable_tcp(p, ws):
            continue
        key = (round(p[0], 2), round(p[1], 2), round(p[2], 2))
        if key not in seen:
            seen.add(key)
            filtered.append(p)
    return filtered


def _segment_clear(
    client: AtlasClient,
    q_from: List[float],
    q_to: List[float],
    safety_margin: float,
    cache: Dict[Tuple[int, int], bool],
    u_idx: int,
    v_idx: int,
) -> bool:
    """Check and cache swept segment collision between roadmap nodes."""
    key = (u_idx, v_idx) if u_idx <= v_idx else (v_idx, u_idx)
    if key not in cache:
        res = client.check_collision(
            {"fromJoints": q_from, "toJoints": q_to},
            {"safetyMargin": safety_margin},
        )
        cache[key] = bool(res.get("ok") and not res["data"]["colliding"])
    return cache[key]


def _shortcut_joint_path(
    client: AtlasClient,
    joint_path: List[List[float]],
    tcp_path: List[List[float]],
    safety_margin: float,
) -> Tuple[List[List[float]], List[List[float]]]:
    """Greedily skip redundant intermediate waypoints if direct segment is collision-free."""
    if len(joint_path) <= 2:
        return joint_path, tcp_path
    kept_q = [joint_path[0]]
    kept_p = [tcp_path[0]]
    i = 0
    while i < len(joint_path) - 1:
        next_i = i + 1
        for j in range(len(joint_path) - 1, i + 1, -1):
            col = client.check_collision(
                {"fromJoints": joint_path[i], "toJoints": joint_path[j]},
                {"safetyMargin": safety_margin},
            )
            if col.get("ok") and not col["data"]["colliding"]:
                next_i = j
                break
        kept_q.append(joint_path[next_i])
        kept_p.append(tcp_path[next_i])
        i = next_i
    return kept_q, kept_p


def plan_joint_path(
    client: AtlasClient,
    start_joints: List[float],
    start_pos: List[float],
    goal_pos: List[float],
    goal_yaw: float,
    env: Dict[str, Any],
) -> Tuple[List[List[float]], List[List[float]]]:
    """
    Plan a collision-free sequence of joint targets from start_joints to goal_pos.
    Returns (joint_waypoints, tcp_waypoints_for_preview).
    """
    for margin in (0.015, 0.002):
        goal_branches = _solve_free_ik_branches(
            client, goal_pos, goal_yaw, start_joints, safety_margin=margin, max_branches=3
        )
        if not goal_branches:
            continue

        # 1. Fast path: test only the nearest IK branch so flipped branches don't preempt shorter detours
        q_nearest = goal_branches[0]
        col = client.check_collision(
            {"fromJoints": start_joints, "toJoints": q_nearest},
            {"safetyMargin": margin},
        )
        if col.get("ok") and not col["data"]["colliding"]:
            return [q_nearest], [start_pos, goal_pos]

        # 2. Dynamic roadmap + lazy A* search (compares smooth detours vs alternate IK branches)
        candidates = _generate_candidate_waypoints(start_pos, goal_pos, env)
        nodes_q: List[List[float]] = [start_joints]
        nodes_p: List[List[float]] = [start_pos]

        goal_indices: set[int] = set()
        for q_g in goal_branches:
            goal_indices.add(len(nodes_q))
            nodes_q.append(q_g)
            nodes_p.append(goal_pos)

        for p in candidates:
            for q_wp in _solve_free_ik_branches(
                client, p, goal_yaw, start_joints, safety_margin=margin, max_branches=1
            ):
                nodes_q.append(q_wp)
                nodes_p.append(p)

        def heuristic(idx: int) -> float:
            return min(_joint_dist(nodes_q[idx], nodes_q[g]) for g in goal_indices)

        # Priority queue items: (f, g, node_idx, parent_idx)
        heap: List[Tuple[float, float, int, Optional[int]]] = [(heuristic(0), 0.0, 0, None)]
        closed: set[int] = set()
        parent_map: Dict[int, Optional[int]] = {}
        edge_cache: Dict[Tuple[int, int], bool] = {}

        while heap:
            _, g_cost, u, parent = heapq.heappop(heap)
            if u in closed:
                continue
            if parent is not None and not _segment_clear(
                client, nodes_q[parent], nodes_q[u], margin, edge_cache, parent, u
            ):
                continue

            closed.add(u)
            parent_map[u] = parent

            if u in goal_indices:
                joint_path: List[List[float]] = []
                tcp_path: List[List[float]] = []
                cur: Optional[int] = u
                while cur is not None:
                    joint_path.append(nodes_q[cur])
                    tcp_path.append(nodes_p[cur])
                    cur = parent_map[cur]
                joint_path.reverse()
                tcp_path.reverse()
                joint_path, tcp_path = _shortcut_joint_path(client, joint_path, tcp_path, margin)
                return joint_path[1:], tcp_path

            # Expand goal nodes + K nearest unvisited roadmap nodes
            neighbors = [v for v in range(len(nodes_q)) if v not in closed]
            neighbors.sort(key=lambda v: _joint_dist(nodes_q[u], nodes_q[v]))
            expand_list = list(goal_indices - closed) + neighbors[:28]
            seen_nb = set()
            for v in expand_list:
                if v in seen_nb or v in closed:
                    continue
                seen_nb.add(v)
                step_cost = _joint_dist(nodes_q[u], nodes_q[v]) + 0.05
                new_g = g_cost + step_cost
                heapq.heappush(heap, (new_g + heuristic(v), new_g, v, u))

    raise RuntimeError(f"No collision-free path found from {start_pos} to {goal_pos}")


def _move_along_plan(
    client: AtlasClient,
    goal_pos: List[float],
    goal_yaw: float,
    env: Dict[str, Any],
    speed_scale: float = DEFAULT_SPEED,
) -> None:
    """Plan and execute a collision-free multi-waypoint joint trajectory."""
    state = _require_ok(client.get_robot_state(), "get_robot_state")["data"]
    joint_wps, tcp_wps = plan_joint_path(
        client,
        state["joints"],
        state["endEffectorPose"]["position"],
        goal_pos,
        goal_yaw,
        env,
    )
    client.set_planned_path(tcp_wps)
    for i, q in enumerate(joint_wps):
        _require_ok(client.move_joints(q, {"speedScale": speed_scale}), f"move_joints_wp_{i}")


def _wrap_angle_near(angle: float, ref: float) -> float:
    """Wrap angle to within [-pi, pi] of ref before averaging."""
    diff = (angle - ref + math.pi) % (2.0 * math.pi) - math.pi
    return ref + diff


def _sense_object_pose(client: AtlasClient, target_id: str, env: Dict[str, Any]) -> Dict[str, Any]:
    """Read object pose, averaging multiple samples without bias when sensor noise is active."""
    noise_cfg = env.get("sensorNoise") or {}
    samples_count = NUM_POSE_SAMPLES if noise_cfg.get("enabled") else 1
    samples = [
        _require_ok(client.get_object_pose(target_id), "get_object_pose")["data"]
        for _ in range(samples_count)
    ]
    base = samples[0]
    if len(samples) == 1:
        return base

    ref_yaw = base.get("yaw", 0.0)
    avg_pos = [
        sum(s["position"][axis] for s in samples) / len(samples)
        for axis in range(3)
    ]
    avg_yaw = sum(_wrap_angle_near(s.get("yaw", 0.0), ref_yaw) for s in samples) / len(samples)
    return {
        **base,
        "position": avg_pos,
        "yaw": avg_yaw,
    }


def _grasp_with_recovery(
    client: AtlasClient,
    target_id: str,
    env: Dict[str, Any],
    speed_scale: float = LINEAR_SPEED,
    skip_zero_dist_realign: bool = False,
    max_attempts: int = MAX_GRASP_ATTEMPTS,
) -> Tuple[Dict[str, Any], bool]:
    """Attempt close_gripper with inspect_gripper verification and bounded slip recovery."""
    slip_observed = False
    for attempt in range(1, max_attempts + 1):
        res = client.close_gripper()
        grip = _require_ok(client.inspect_gripper(), "inspect_gripper")["data"]

        if (
            res.get("ok")
            and grip.get("state") == "closed"
            and grip.get("holdingObjectId") == target_id
        ):
            return grip, slip_observed

        slip_observed = True
        print(
            f"[grasp] attempt={attempt}/{max_attempts} code={res.get('code')} "
            f"holding={grip.get('holdingObjectId')} -> opening jaws to recover"
        )
        _require_ok(client.open_gripper(), "open_gripper_recovery")

        if attempt < max_attempts:
            obj = _sense_object_pose(client, target_id, env)
            tcp_pos = _require_ok(client.get_end_effector_pose(), "get_end_effector_pose")["data"]["position"]
            dist_xy = math.hypot(tcp_pos[0] - obj["position"][0], tcp_pos[1] - obj["position"][1])
            dist_z = abs(tcp_pos[2] - obj["position"][2])
            if skip_zero_dist_realign and dist_xy < 0.001 and dist_z < 0.001:
                continue
            _require_ok(
                client.move_to_pose(
                    client.create_top_down_pose(obj["position"], obj.get("yaw", 0.0)),
                    {"mode": "linear", "speedScale": speed_scale},
                ),
                f"realign_pick_attempt_{attempt + 1}",
            )

    raise RuntimeError(f"Failed to securely grasp {target_id} after {max_attempts} attempts")


def run_mission(client: AtlasClient) -> None:
    """Execute dynamic obstacle-avoiding pick-and-place with Black Box handover."""
    handover = load_handover()
    bb_state = handover["handoverState"]
    bb_policy = bb_state["policy"]
    max_speed = max(0.05, min(1.0, float(bb_policy.get("maxSpeedScale", 1.0))))
    slip_history = bb_state["observedFaults"]["slipFaultCount"]
    skip_zero_realign = bool(bb_policy.get("skipZeroDistRealign", True)) and slip_history > 0
    print(
        f"[black-box] runCount={bb_state['runCount']} maxSpeedScale={max_speed} "
        f"slipHistory={slip_history} skipZeroDistRealign={skip_zero_realign}"
    )

    env = _require_ok(client.scan_environment(), "scan_environment")["data"]
    dest = env["destination"]
    target_id = dest.get("targetObjectId") or env["objects"][0]["id"]

    obj = _sense_object_pose(client, target_id, env)
    ox, oy, oz = obj["position"]
    obj_yaw = obj.get("yaw", 0.0)
    obj_height = obj["size"][2]

    dx, dy, dz = dest["position"]
    surface_z = dest.get("surfaceZ", dz - obj_height / 2.0)
    release_z = surface_z + obj_height / 2.0 + RELEASE_CLEARANCE
    place_yaw = dest.get("yaw", 0.0) if dest.get("yawTolerance") is not None else obj_yaw

    # 1. Route around obstacles to hover above object, descend, and grasp with slip recovery
    _move_along_plan(client, [ox, oy, oz + HOVER_CLEARANCE], obj_yaw, env, speed_scale=max_speed)
    _require_ok(
        client.move_to_pose(
            client.create_top_down_pose([ox, oy, oz], obj_yaw),
            {"mode": "linear", "speedScale": max_speed},
        ),
        "descend_pick",
    )
    _, slip_observed = _grasp_with_recovery(
        client,
        target_id,
        env,
        speed_scale=max_speed,
        skip_zero_dist_realign=skip_zero_realign,
    )

    # 2. Lift cleanly, then plan transit WITH carried box to hover above destination
    _require_ok(
        client.move_to_pose(
            client.create_top_down_pose([ox, oy, oz + HOVER_CLEARANCE], obj_yaw),
            {"mode": "linear", "speedScale": max_speed},
        ),
        "lift_pick",
    )
    _move_along_plan(client, [dx, dy, release_z + HOVER_CLEARANCE], place_yaw, env, speed_scale=max_speed)

    # 3. Descend, release, and verify jaws empty
    _require_ok(
        client.move_to_pose(
            client.create_top_down_pose([dx, dy, release_z], place_yaw),
            {"mode": "linear", "speedScale": max_speed},
        ),
        "descend_place",
    )
    _require_ok(client.open_gripper(), "open_gripper")
    grip_after = _require_ok(client.inspect_gripper(), "inspect_gripper_after_release")["data"]
    if grip_after.get("holdingObjectId") is not None:
        raise RuntimeError(f"Object still held after open_gripper: {grip_after}")

    status = _require_ok(client.get_mission_status(), "get_mission_status")["data"]
    m = status["metrics"]
    noise_observed = bool((env.get("sensorModel") or {}).get("noiseEnabled"))
    record_run({
        "scenarioId": env["scenarioId"],
        "seed": env.get("seed"),
        "success": status["success"],
        "simTime": m["simTime"],
        "totalJointMovement": m["totalJointMovement"],
        "endEffectorPathLength": m["endEffectorPathLength"],
        "commandCount": m["commandCount"],
        "slipFaultObserved": slip_observed,
        "noiseObserved": noise_observed,
    })
    print(f"[mission] scenario={env['scenarioId']} success={status['success']} reason={status.get('reason')}")


if __name__ == "__main__":
    with AtlasClient() as atlas:
        run_mission(atlas)
