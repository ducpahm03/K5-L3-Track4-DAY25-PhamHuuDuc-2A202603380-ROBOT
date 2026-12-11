"""Your code for the Robot branch: fill in every ``# BEGIN TODO n`` ... ``# END TODO n`` block.

Units: metres, seconds, radians. Angles counter-clockwise, ``yaw = 0`` along +x.
Grids are indexed ``occ[i, j]`` with ``i`` along x and ``j`` along y (see ``world.GridSpec``).

TODO 1  fk_2link, ik_2link                 arm kinematics (2 revolute joints)
TODO 2  inflate_grid, scan_to_grid         occupancy grid from a LiDAR scan
TODO 3  astar                              grid planner, 8-connected
TODO 4  rrt_star                           sampling planner
TODO 5  shortcut, path_curvature           smoothing and the curvature it leaves
TODO 6  pure_pursuit                       steering law for a unicycle
TODO 7  navigate                           closed loop: follow a path until goal / contact / timeout
Bonus   navigate_replan                    plan on your own LiDAR map and replan while driving
"""
from __future__ import annotations

import heapq
import math

import numpy as np

from .world import (DT, ROBOT_RADIUS, V_MAX, W_MAX, GridSpec, grid_segment_free, lidar_scan, resample,
                    unicycle_step, wrap)

__all__ = ["fk_2link", "ik_2link", "inflate_grid", "scan_to_grid", "astar", "rrt_star", "shortcut",
           "path_curvature", "pure_pursuit", "navigate", "navigate_replan"]


# ============================================================================ TODO 1 · arm kinematics
def fk_2link(q, l1: float = 0.4, l2: float = 0.3) -> np.ndarray:
    """Forward kinematics of a planar arm with two revolute joints, base at the origin.

    Args:
        q: Joint angles ``(q1, q2)``; ``q2`` is measured relative to link 1.
        l1, l2: Link lengths (m).

    Returns:
        End-effector position ``array([x, y])``.
    """
    # BEGIN TODO 1
    q1, q2 = float(q[0]), float(q[1])
    x = l1 * math.cos(q1) + l2 * math.cos(q1 + q2)
    y = l1 * math.sin(q1) + l2 * math.sin(q1 + q2)
    return np.array([x, y], dtype=float)
    # END TODO 1


def ik_2link(x: float, y: float, l1: float = 0.4, l2: float = 0.3, elbow_up: bool = True):
    """Analytic inverse kinematics of the same arm.

    Returns:
        ``array([q1, q2])`` that reaches ``(x, y)``, or ``None`` if the point is out of reach.
        ``elbow_up=True`` picks the solution with ``q2 <= 0`` (elbow above the line base -> target for a target on +x).
        Both angles wrapped to ``[-pi, pi)``.
    """
    # BEGIN TODO 1
    r2 = float(x) * float(x) + float(y) * float(y)
    r = math.sqrt(r2)
    if r > l1 + l2 + 1e-12 or r < abs(l1 - l2) - 1e-12:
        return None
    cos_q2 = (r2 - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)
    cos_q2 = max(-1.0, min(1.0, cos_q2))
    q2_mag = math.acos(cos_q2)
    q2 = -q2_mag if elbow_up else q2_mag
    k1 = l1 + l2 * math.cos(q2)
    k2 = l2 * math.sin(q2)
    q1 = math.atan2(y, x) - math.atan2(k2, k1)
    return np.array([float(wrap(q1)), float(wrap(q2))], dtype=float)
    # END TODO 1


# ============================================================================ TODO 2 · occupancy grid
def inflate_grid(occ, res: float, radius: float):
    """Grow every occupied cell by a disc of ``radius`` metres (a cell is occupied if its centre is within
    ``radius`` of an occupied cell centre). ``radius <= 0`` returns a copy."""
    # BEGIN TODO 2
    occ_bool = np.asarray(occ, dtype=bool)
    out = occ_bool.copy()
    if radius <= 0.0 or not occ_bool.any():
        return out
    nx, ny = occ_bool.shape
    k = int(math.floor(radius / res + 1e-12))
    r2 = (radius / res) ** 2 + 1e-12
    for di in range(-k, k + 1):
        sx0 = max(0, -di)
        sx1 = min(nx, nx - di)
        if sx0 >= sx1:
            continue
        for dj in range(-k, k + 1):
            if di * di + dj * dj <= r2:
                sy0 = max(0, -dj)
                sy1 = min(ny, ny - dj)
                if sy0 < sy1:
                    out[sx0 + di:sx1 + di, sy0 + dj:sy1 + dj] |= occ_bool[sx0:sx1, sy0:sy1]
    return out
    # END TODO 2


def scan_to_grid(ranges, angles, pose, spec: GridSpec, max_range: float = 6.0, inflate: float = 0.0, occ=None):
    """Mark the end point of every beam that hit something (``range < max_range``) as occupied, then inflate.

    Args:
        ranges, angles: From ``world.lidar_scan`` (angles relative to the robot heading).
        pose: Robot pose ``(x, y, yaw)`` at the time of the scan.
        spec: Grid geometry; end points outside the grid are ignored.
        inflate: Inflation radius (m) applied with ``inflate_grid``.
        occ: Optional existing grid (hits before inflation) to add to; it is not modified.

    Returns:
        ``(hits, occ_inflated)``: the raw hit grid (use it as ``occ`` for the next scan) and the inflated grid.
    """
    # BEGIN TODO 2
    hits = np.zeros(spec.shape, dtype=bool) if occ is None else np.asarray(occ, dtype=bool).copy()
    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    r = np.asarray(ranges, dtype=float)
    a = np.asarray(angles, dtype=float)
    valid = r < max_range
    if np.any(valid):
        wx = x + r[valid] * np.cos(yaw + a[valid])
        wy = y + r[valid] * np.sin(yaw + a[valid])
        ii = np.floor((wx - spec.x0) / spec.res).astype(int)
        jj = np.floor((wy - spec.y0) / spec.res).astype(int)
        inside = (ii >= 0) & (ii < spec.nx) & (jj >= 0) & (jj < spec.ny)
        hits[ii[inside], jj[inside]] = True
    return hits, inflate_grid(hits, spec.res, inflate)
    # END TODO 2


# ============================================================================ TODO 3 · A*
def astar(occ, start, goal):
    """A* on an 8-connected grid.

    Moves cost 1 (straight) or sqrt(2) (diagonal); a diagonal move is allowed only if both side cells are free
    (no corner cutting). Use an admissible heuristic (octile or Euclidean distance).

    Args:
        occ: Bool grid, ``True`` = blocked.
        start, goal: Cells ``(i, j)``.

    Returns:
        ``(path, n_expanded)``: list of cells from start to goal inclusive (``None`` if no path or if start/goal
        is blocked or outside the grid) and the number of cells popped from the open list.
    """
    # BEGIN TODO 3
    occ_b = np.asarray(occ, dtype=bool)
    nx, ny = occ_b.shape
    si, sj = int(start[0]), int(start[1])
    gi, gj = int(goal[0]), int(goal[1])
    if not (0 <= si < nx and 0 <= sj < ny and 0 <= gi < nx and 0 <= gj < ny):
        return None, 0
    if occ_b[si, sj] or occ_b[gi, gj]:
        return None, 0

    sqrt2 = math.sqrt(2.0)
    dirs = (
        (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
        (1, 1, sqrt2), (1, -1, sqrt2), (-1, 1, sqrt2), (-1, -1, sqrt2),
    )

    def h(i: int, j: int) -> float:
        dx, dy = abs(i - gi), abs(j - gj)
        return max(dx, dy) + (sqrt2 - 1.0) * min(dx, dy)

    g_score = np.full((nx, ny), math.inf, dtype=float)
    closed = np.zeros((nx, ny), dtype=bool)
    parent: dict[tuple[int, int], tuple[int, int]] = {}
    g_score[si, sj] = 0.0
    pq: list[tuple[float, float, int, int]] = [(h(si, sj), 0.0, si, sj)]
    n_expanded = 0

    while pq:
        _, g, ci, cj = heapq.heappop(pq)
        if closed[ci, cj]:
            continue
        closed[ci, cj] = True
        n_expanded += 1
        if ci == gi and cj == gj:
            path = [(gi, gj)]
            cur = (gi, gj)
            while cur in parent:
                cur = parent[cur]
                path.append(cur)
            path.reverse()
            return path, n_expanded
        for di, dj, step_cost in dirs:
            ni, nj = ci + di, cj + dj
            if not (0 <= ni < nx and 0 <= nj < ny) or closed[ni, nj] or occ_b[ni, nj]:
                continue
            if di != 0 and dj != 0 and (occ_b[ci + di, cj] or occ_b[ci, cj + dj]):
                continue
            ng = g + step_cost
            if ng < g_score[ni, nj]:
                g_score[ni, nj] = ng
                parent[(ni, nj)] = (ci, cj)
                heapq.heappush(pq, (ng + h(ni, nj), ng, ni, nj))

    return None, n_expanded
    # END TODO 3


# ============================================================================ TODO 4 · RRT*
def rrt_star(is_free, start, goal, bounds, rng, n_iter: int = 1500, step: float = 0.5, radius: float = 1.0,
             goal_bias: float = 0.1, goal_tol: float = 0.3):
    """RRT* in the plane.

    Each iteration: sample a point (the goal with probability ``goal_bias``, else uniform in ``bounds``), steer
    from the nearest node at most ``step`` m towards it, and if ``is_free(nearest, new)``:
    choose the parent among the nodes within ``radius`` that gives the lowest cost-to-come through a free segment,
    then rewire those neighbours through the new node when that lowers their cost.
    Keep iterating after the goal is first reached (that is what makes it RRT*, not RRT).

    Args:
        is_free: ``is_free(a, b) -> bool`` for the straight segment ``a -> b``.
        start, goal: ``(x, y)``.
        bounds: ``(xmin, ymin, xmax, ymax)``.
        rng: ``np.random.Generator`` (use only this for randomness).
        goal_tol: A node within this distance of the goal with a free segment to it can finish the path.

    Returns:
        ``(path, info)``: ``path`` is an ``(N, 2)`` array from start to exactly ``goal`` (``None`` if not found);
        ``info = {"n_nodes": int, "cost": float (path length, inf if none), "first_iter": int or None}``
        where ``first_iter`` is the iteration at which the goal was first reached.
    """
    # BEGIN TODO 4
    start_pt = np.asarray(start, dtype=float)[:2]
    goal_pt = np.asarray(goal, dtype=float)[:2]
    xmin, ymin, xmax, ymax = (float(v) for v in bounds)

    nodes = np.empty((n_iter + 1, 2), dtype=float)
    nodes[0] = start_pt
    parents = [-1]
    costs = [0.0]
    children: list[list[int]] = [[]]
    n = 1
    goal_candidates: list[int] = []
    first_iter: int | None = None

    def propagate_cost(root: int, delta: float) -> None:
        stack = list(children[root])
        while stack:
            u = stack.pop()
            costs[u] -= delta
            stack.extend(children[u])

    for it in range(n_iter):
        if rng.random() < goal_bias:
            sample = goal_pt
        else:
            sample = np.array([rng.uniform(xmin, xmax), rng.uniform(ymin, ymax)], dtype=float)

        diffs = nodes[:n] - sample
        dists = np.hypot(diffs[:, 0], diffs[:, 1])
        nearest_idx = int(np.argmin(dists))
        d_nearest = float(dists[nearest_idx])
        if d_nearest <= 1e-12:
            continue
        nearest = nodes[nearest_idx]
        if d_nearest > step:
            new_pt = nearest + (step / d_nearest) * (sample - nearest)
            d_nearest = step
        else:
            new_pt = sample.copy()

        if not is_free(nearest, new_pt):
            continue

        dists_new = np.hypot(nodes[:n, 0] - new_pt[0], nodes[:n, 1] - new_pt[1])
        near_idxs = np.flatnonzero(dists_new <= radius)

        best_parent = nearest_idx
        best_cost = costs[nearest_idx] + d_nearest
        for nb in near_idxs:
            nb_i = int(nb)
            cand_cost = costs[nb_i] + float(dists_new[nb_i])
            if cand_cost < best_cost and is_free(nodes[nb_i], new_pt):
                best_cost = cand_cost
                best_parent = nb_i

        new_idx = n
        nodes[new_idx] = new_pt
        parents.append(best_parent)
        costs.append(best_cost)
        children.append([])
        children[best_parent].append(new_idx)
        n += 1

        for nb in near_idxs:
            nb_i = int(nb)
            if nb_i == best_parent:
                continue
            new_c = best_cost + float(dists_new[nb_i])
            if new_c + 1e-12 < costs[nb_i] and is_free(new_pt, nodes[nb_i]):
                delta = costs[nb_i] - new_c
                old_p = parents[nb_i]
                if old_p >= 0:
                    children[old_p].remove(nb_i)
                parents[nb_i] = new_idx
                children[new_idx].append(nb_i)
                costs[nb_i] = new_c
                propagate_cost(nb_i, delta)

        d_goal = float(math.hypot(goal_pt[0] - new_pt[0], goal_pt[1] - new_pt[1]))
        if d_goal <= goal_tol and is_free(new_pt, goal_pt):
            goal_candidates.append(new_idx)
            if first_iter is None:
                first_iter = it

    if not goal_candidates:
        if math.hypot(goal_pt[0] - start_pt[0], goal_pt[1] - start_pt[1]) <= goal_tol and is_free(start_pt, goal_pt):
            path = np.vstack([start_pt, goal_pt])
            cost = float(math.hypot(goal_pt[0] - start_pt[0], goal_pt[1] - start_pt[1]))
            return path, {"n_nodes": n, "cost": cost, "first_iter": 0}
        return None, {"n_nodes": n, "cost": math.inf, "first_iter": None}

    best_g = min(
        goal_candidates,
        key=lambda idx: costs[idx] + math.hypot(goal_pt[0] - nodes[idx, 0], goal_pt[1] - nodes[idx, 1]),
    )
    total_cost = costs[best_g] + math.hypot(goal_pt[0] - nodes[best_g, 0], goal_pt[1] - nodes[best_g, 1])

    rev = []
    cur = best_g
    while cur != -1:
        rev.append(nodes[cur])
        cur = parents[cur]
    rev.reverse()
    if math.hypot(rev[-1][0] - goal_pt[0], rev[-1][1] - goal_pt[1]) > 1e-12:
        rev.append(goal_pt)
    else:
        rev[-1] = goal_pt
    path = np.asarray(rev, dtype=float)
    return path, {"n_nodes": n, "cost": float(total_cost), "first_iter": first_iter}
    # END TODO 4


# ============================================================================ TODO 5 · smoothing
def shortcut(path, is_free, rng, n_iter: int = 200):
    """Random shortcutting: pick two points on the path, and if the straight segment between them is free,
    replace everything in between by that segment. The first and last points never move.

    Returns:
        ``(N, 2)`` array, never longer than the input path.
    """
    # BEGIN TODO 5
    pts = np.asarray(path, dtype=float).copy()
    if len(pts) <= 2:
        return pts
    for _ in range(n_iter):
        if len(pts) <= 2:
            break
        a, b = int(rng.integers(0, len(pts))), int(rng.integers(0, len(pts)))
        i, j = (a, b) if a < b else (b, a)
        if j - i <= 1:
            continue
        if is_free(pts[i], pts[j]):
            pts = np.vstack([pts[:i + 1], pts[j:]])
    return pts
    # END TODO 5


def path_curvature(path, spacing: float = 0.05) -> np.ndarray:
    """Curvature (1/m) along the path after ``world.resample(path, spacing)``.

    For three consecutive points ``a, b, c`` use the Menger curvature ``4 * area(a, b, c) / (|ab| |bc| |ca|)``
    with a sign: positive for a left turn. Returns an array with one value per interior point
    (empty if fewer than 3 points).
    """
    # BEGIN TODO 5
    p = resample(path, spacing)
    if len(p) < 3:
        return np.zeros(0, dtype=float)
    a, b, c = p[:-2], p[1:-1], p[2:]
    ab = b - a
    bc = c - b
    ca = a - c
    ac = c - a
    twice_signed_area = ab[:, 0] * ac[:, 1] - ab[:, 1] * ac[:, 0]
    denom = np.linalg.norm(ab, axis=1) * np.linalg.norm(bc, axis=1) * np.linalg.norm(ca, axis=1)
    return np.where(denom > 1e-12, 2.0 * twice_signed_area / np.maximum(denom, 1e-12), 0.0)
    # END TODO 5


# ============================================================================ TODO 6 · pure pursuit
def pure_pursuit(pose, path, idx: int, lookahead: float, v_ref: float = 0.6, w_max: float = W_MAX):
    """Pure pursuit for a unicycle.

    1. Move ``idx`` forward (never backward) to the path point closest to the robot, searching only a short
       window ahead (at most ``2 * lookahead`` m of path) so a path that comes back near itself is not skipped.
    2. Target = first path point at least ``lookahead`` m from the robot, searching forward from ``idx``;
       if none is that far, the last point.
    3. ``alpha`` = bearing of the target in the robot frame. If ``|alpha| > pi/2`` turn in place:
       ``v = 0, w = w_max * sign(alpha)``. Otherwise ``w = 2 v_ref sin(alpha) / L`` with ``L`` the distance to the
       target; if ``|w| > w_max`` clip it and lower ``v`` so the turning radius stays the same.

    Args:
        pose: ``(x, y, yaw)``.
        path: ``(N, 2)`` points, densely spaced (use ``world.resample``).

    Returns:
        ``(v, w, idx, target)``.
    """
    # BEGIN TODO 6
    p = np.asarray(path, dtype=float)
    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    idx = max(0, min(int(idx), len(p) - 1))

    end = idx
    s = 0.0
    max_s = 2.0 * lookahead
    while end + 1 < len(p):
        ds = math.hypot(p[end + 1, 0] - p[end, 0], p[end + 1, 1] - p[end, 1])
        if s + ds > max_s:
            break
        s += ds
        end += 1

    d_win = np.hypot(p[idx:end + 1, 0] - x, p[idx:end + 1, 1] - y)
    idx = idx + int(np.argmin(d_win))

    d_ahead = np.hypot(p[idx:, 0] - x, p[idx:, 1] - y)
    far = np.flatnonzero(d_ahead >= lookahead)
    tgt_idx = idx + int(far[0]) if len(far) else len(p) - 1
    target = p[tgt_idx]

    dx, dy = float(target[0] - x), float(target[1] - y)
    L = math.hypot(dx, dy)
    alpha = float(wrap(math.atan2(dy, dx) - yaw))

    if abs(alpha) > math.pi / 2.0:
        v = 0.0
        w = float(w_max if alpha >= 0.0 else -w_max)
    elif L < 1e-9:
        v, w = 0.0, 0.0
    else:
        v = float(v_ref)
        w = 2.0 * v_ref * math.sin(alpha) / L
        if abs(w) > w_max:
            scale = w_max / abs(w)
            w = float(math.copysign(w_max, w))
            v = float(v_ref * scale)

    return float(v), float(w), int(idx), target
    # END TODO 6


# ============================================================================ TODO 7 · closed loop
def navigate(world, path, lookahead: float = 0.6, v_ref: float = 0.6, max_time: float = 60.0, goal_tol: float = 0.15,
             start_pose=None):
    """Follow ``path`` with ``pure_pursuit`` on the simulated robot until one of:

    * ``"goal"``: the robot centre is within ``goal_tol`` of the last path point,
    * ``"collision"``: ``world.collides(xy)`` after a step (stop there),
    * ``"timeout"``: ``max_time`` seconds elapsed.

    Steps: resample the path every 0.05 m; state ``[x, y, yaw, v, w]`` starts at ``start_pose`` (default
    ``world.start``) at rest; each step call ``pure_pursuit`` then ``unicycle_step`` from ``world.py`` (time step ``DT``).
    Within ``lookahead`` of the goal, scale ``v_ref`` by ``distance / lookahead`` (but at least 0.1 m/s) so the
    robot does not overshoot.

    Returns:
        ``{"status": str, "time": float, "traj": (T+1, 5) array of states including the start}``.
    """
    # BEGIN TODO 7
    p = resample(path, 0.05)
    pose0 = world.start if start_pose is None else start_pose
    state = np.array([float(pose0[0]), float(pose0[1]), float(pose0[2]), 0.0, 0.0], dtype=float)
    traj = [state.copy()]
    goal = p[-1]
    idx = 0
    n_steps = int(round(max_time / DT))

    for step in range(n_steps):
        d_goal = math.hypot(state[0] - goal[0], state[1] - goal[1])
        if d_goal <= goal_tol:
            return {"status": "goal", "time": round(step * DT, 10), "traj": np.asarray(traj, dtype=float)}
        v_cmd_ref = max(0.1, v_ref * (d_goal / lookahead)) if d_goal < lookahead else v_ref
        v_cmd, w_cmd, idx, _ = pure_pursuit(state[:3], p, idx, lookahead, v_cmd_ref, W_MAX)
        state = unicycle_step(state, v_cmd, w_cmd, DT)
        traj.append(state.copy())
        if world.collides(state[:2]):
            return {"status": "collision", "time": round((step + 1) * DT, 10), "traj": np.asarray(traj, dtype=float)}
        if math.hypot(state[0] - goal[0], state[1] - goal[1]) <= goal_tol:
            return {"status": "goal", "time": round((step + 1) * DT, 10), "traj": np.asarray(traj, dtype=float)}

    return {"status": "timeout", "time": round(n_steps * DT, 10), "traj": np.asarray(traj, dtype=float)}
    # END TODO 7


# ============================================================================ Bonus · plan on your own map
def navigate_replan(world, lookahead: float = 0.6, v_ref: float = 0.6, res: float = 0.05,
                    inflate: float = ROBOT_RADIUS + 0.05, noise_std: float = 0.0, replan_every: float = 1.0,
                    max_time: float = 90.0, goal_tol: float = 0.15, seed: int = 0, n_beams: int = 180):
    """Drive from ``world.start`` to ``world.goal`` WITHOUT the prior map: the robot starts with an empty grid
    (unknown = free), scans with ``lidar_scan(world, pose, n_beams, noise_std=noise_std, rng=...)``, adds the hits
    with your ``scan_to_grid``, plans with your ``astar`` on the inflated grid and follows with ``pure_pursuit``.
    Every ``replan_every`` seconds it scans again and replans from where it is. If the robot's own cell or the goal
    cell becomes blocked in the inflated grid, clear a disc of ``inflate`` around it before planning.

    Returns:
        ``{"status": "goal"|"collision"|"timeout"|"no_path", "time", "traj", "n_replans", "map_hits": int}``.
    """
    # BEGIN BONUS
    x0, y0, x1, y1 = world.bounds
    spec = GridSpec(x0, y0, res, int(math.ceil((x1 - x0) / res)), int(math.ceil((y1 - y0) / res)))
    ii, jj = np.meshgrid(np.arange(spec.nx), np.arange(spec.ny), indexing="ij")
    centres = spec.to_xy(np.stack([ii.ravel(), jj.ravel()], 1)).reshape(spec.nx, spec.ny, 2)

    hits = np.zeros(spec.shape, dtype=bool)
    rng = np.random.default_rng(seed)
    state = np.array([float(world.start[0]), float(world.start[1]), float(world.start[2]), 0.0, 0.0], dtype=float)
    traj = [state.copy()]
    goal = np.asarray(world.goal, dtype=float)

    replan_steps = max(1, int(round(replan_every / DT)))
    n_steps = int(round(max_time / DT))
    n_replans = 0
    path = None
    idx = 0

    for step in range(n_steps):
        d_goal = math.hypot(state[0] - goal[0], state[1] - goal[1])
        if d_goal <= goal_tol:
            return {"status": "goal", "time": round(step * DT, 10), "traj": np.asarray(traj, dtype=float),
                    "n_replans": n_replans, "map_hits": int(hits.sum())}

        if step % replan_steps == 0:
            ranges, angles = lidar_scan(world, state[:3], n_beams, noise_std=noise_std, rng=rng)
            hits, occ_inf = scan_to_grid(ranges, angles, state[:3], spec, inflate=inflate, occ=hits)
            n_replans += 1
            sc = spec.to_cell(state[:2])
            gc = spec.to_cell(goal)
            if spec.inside(sc) and occ_inf[sc]:
                occ_inf[np.sum((centres - state[:2]) ** 2, axis=2) <= inflate ** 2] = False
            if spec.inside(gc) and occ_inf[gc]:
                occ_inf[np.sum((centres - goal) ** 2, axis=2) <= inflate ** 2] = False
            cells, _ = astar(occ_inf, sc, gc)
            if cells is None:
                return {"status": "no_path", "time": round(step * DT, 10), "traj": np.asarray(traj, dtype=float),
                        "n_replans": n_replans, "map_hits": int(hits.sum())}
            raw = spec.to_xy(np.array(cells))
            raw[0], raw[-1] = state[:2], goal
            path = resample(raw, 0.05)
            idx = 0

        v_cmd_ref = max(0.1, v_ref * (d_goal / lookahead)) if d_goal < lookahead else v_ref
        v_cmd, w_cmd, idx, _ = pure_pursuit(state[:3], path, idx, lookahead, v_cmd_ref, W_MAX)
        state = unicycle_step(state, v_cmd, w_cmd, DT)
        traj.append(state.copy())
        if world.collides(state[:2]):
            return {"status": "collision", "time": round((step + 1) * DT, 10), "traj": np.asarray(traj, dtype=float),
                    "n_replans": n_replans, "map_hits": int(hits.sum())}
        if math.hypot(state[0] - goal[0], state[1] - goal[1]) <= goal_tol:
            return {"status": "goal", "time": round((step + 1) * DT, 10), "traj": np.asarray(traj, dtype=float),
                    "n_replans": n_replans, "map_hits": int(hits.sum())}

    return {"status": "timeout", "time": round(n_steps * DT, 10), "traj": np.asarray(traj, dtype=float),
            "n_replans": n_replans, "map_hits": int(hits.sum())}
    # END BONUS
