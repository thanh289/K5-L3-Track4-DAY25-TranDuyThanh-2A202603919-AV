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
    x, y = float(x), float(y)
    r2 = x * x + y * y
    r = math.sqrt(r2)
    if r > l1 + l2 + 1e-9 or r < abs(l1 - l2) - 1e-9:
        return None
    c2 = (r2 - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)
    c2 = max(-1.0, min(1.0, c2))
    q2_abs = math.acos(c2)
    q2 = -q2_abs if elbow_up else q2_abs
    q1 = math.atan2(y, x) - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2))
    q1 = float(wrap(q1))
    q2 = 0.0 if abs(q2) < 1e-15 else float(wrap(q2))
    return np.array([q1, q2], dtype=float)
    # END TODO 1


# ============================================================================ TODO 2 · occupancy grid
def inflate_grid(occ, res: float, radius: float):
    """Grow every occupied cell by a disc of ``radius`` metres (a cell is occupied if its centre is within
    ``radius`` of an occupied cell centre). ``radius <= 0`` returns a copy."""
    # BEGIN TODO 2
    g = np.asarray(occ, bool)
    out = g.copy()
    if radius <= 0.0:
        return out
    r_cells = float(radius) / float(res)
    r_int = int(math.floor(r_cells + 1e-9))
    r2 = r_cells * r_cells + 1e-9
    nx, ny = g.shape
    for di in range(-r_int, r_int + 1):
        for dj in range(-r_int, r_int + 1):
            if (di == 0 and dj == 0) or (di * di + dj * dj > r2):
                continue
            src = g[max(0, -di):nx - max(0, di), max(0, -dj):ny - max(0, dj)]
            out[max(0, di):nx - max(0, -di), max(0, dj):ny - max(0, -dj)] |= src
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
    hits = np.zeros(spec.shape, bool) if occ is None else np.asarray(occ, bool).copy()
    r = np.asarray(ranges, float)
    a = np.asarray(angles, float)
    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    mask = r < float(max_range) - 1e-9
    if np.any(mask):
        wx = x + r[mask] * np.cos(yaw + a[mask])
        wy = y + r[mask] * np.sin(yaw + a[mask])
        ci = np.floor((wx - spec.x0) / spec.res).astype(int)
        cj = np.floor((wy - spec.y0) / spec.res).astype(int)
        valid = (ci >= 0) & (ci < spec.nx) & (cj >= 0) & (cj < spec.ny)
        hits[ci[valid], cj[valid]] = True
    occ_inf = inflate_grid(hits, spec.res, inflate)
    return hits, occ_inf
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
    g = np.asarray(occ, bool)
    nx, ny = g.shape
    si, sj = int(start[0]), int(start[1])
    gi, gj = int(goal[0]), int(goal[1])
    if not (0 <= si < nx and 0 <= sj < ny and 0 <= gi < nx and 0 <= gj < ny):
        return None, 0
    if g[si, sj] or g[gi, gj]:
        return None, 0
    if (si, sj) == (gi, gj):
        return [(si, sj)], 1

    s_t, g_t = (si, sj), (gi, gj)
    sqrt2 = math.sqrt(2.0)
    d2_m1 = sqrt2 - 1.0

    def h(i: int, j: int) -> float:
        di = abs(i - gi)
        dj = abs(j - gj)
        return (di + d2_m1 * dj) if di >= dj else (dj + d2_m1 * di)

    g_score = {s_t: 0.0}
    came_from = {}
    pq = [(h(si, sj), 0.0, s_t)]
    n_expanded = 0
    moves = (
        (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
        (-1, -1, sqrt2), (-1, 1, sqrt2), (1, -1, sqrt2), (1, 1, sqrt2),
    )

    while pq:
        _, cur_g, cur = heapq.heappop(pq)
        if cur_g > g_score.get(cur, math.inf):
            continue
        n_expanded += 1
        if cur == g_t:
            path = [g_t]
            c = g_t
            while c in came_from:
                c = came_from[c]
                path.append(c)
            path.reverse()
            return path, n_expanded
        i, j = cur
        for di, dj, cost in moves:
            ni, nj = i + di, j + dj
            if not (0 <= ni < nx and 0 <= nj < ny) or g[ni, nj]:
                continue
            if di != 0 and dj != 0 and (g[i, nj] or g[ni, j]):
                continue
            ng = cur_g + cost
            nxt = (ni, nj)
            if ng < g_score.get(nxt, math.inf):
                g_score[nxt] = ng
                came_from[nxt] = cur
                heapq.heappush(pq, (ng + h(ni, nj), ng, nxt))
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
    start_pt = np.asarray(start, float)[:2]
    goal_pt = np.asarray(goal, float)[:2]
    xmin, ymin, xmax, ymax = (float(v) for v in bounds)
    cap = int(n_iter) + 2

    pts = np.empty((cap, 2), dtype=float)
    parents = np.full(cap, -1, dtype=int)
    costs = np.full(cap, math.inf, dtype=float)
    children = [[] for _ in range(cap)]

    pts[0] = start_pt
    costs[0] = 0.0
    n_nodes = 1
    first_iter = None
    goal_cands = []

    d0 = float(np.linalg.norm(start_pt - goal_pt))
    if d0 <= goal_tol and is_free(start_pt, goal_pt):
        goal_cands.append((0, d0))
        first_iter = 0

    for it in range(int(n_iter)):
        if rng.random() < goal_bias:
            sample = goal_pt
        else:
            sample = np.array([rng.uniform(xmin, xmax), rng.uniform(ymin, ymax)], dtype=float)

        diffs = pts[:n_nodes] - sample
        d2 = diffs[:, 0] ** 2 + diffs[:, 1] ** 2
        near_idx = int(np.argmin(d2))
        dist = math.sqrt(float(d2[near_idx]))
        if dist < 1e-12:
            continue
        near_pt = pts[near_idx]
        if dist <= step:
            new_pt = sample.copy()
        else:
            new_pt = near_pt + (step / dist) * (sample - near_pt)

        if not is_free(near_pt, new_pt):
            continue

        ndiffs = pts[:n_nodes] - new_pt
        ndists = np.hypot(ndiffs[:, 0], ndiffs[:, 1])
        nbrs = np.flatnonzero(ndists <= radius)

        best_parent = near_idx
        best_cost = float(costs[near_idx] + ndists[near_idx])
        for nb in nbrs:
            nb_i = int(nb)
            cand_c = float(costs[nb_i] + ndists[nb_i])
            if cand_c < best_cost and is_free(pts[nb_i], new_pt):
                best_cost = cand_c
                best_parent = nb_i

        new_idx = n_nodes
        pts[new_idx] = new_pt
        parents[new_idx] = best_parent
        costs[new_idx] = best_cost
        children[best_parent].append(new_idx)
        n_nodes += 1

        for nb in nbrs:
            nb_i = int(nb)
            if nb_i == best_parent:
                continue
            cand_c = best_cost + float(ndists[nb_i])
            if cand_c < costs[nb_i] - 1e-12 and is_free(new_pt, pts[nb_i]):
                old_p = int(parents[nb_i])
                if old_p >= 0:
                    children[old_p].remove(nb_i)
                parents[nb_i] = new_idx
                children[new_idx].append(nb_i)
                delta = cand_c - costs[nb_i]
                stack = [nb_i]
                while stack:
                    u = stack.pop()
                    costs[u] += delta
                    stack.extend(children[u])

        dg = float(np.linalg.norm(new_pt - goal_pt))
        if dg <= goal_tol and is_free(new_pt, goal_pt):
            goal_cands.append((new_idx, dg))
            if first_iter is None:
                first_iter = it

    if not goal_cands:
        return None, {"n_nodes": int(n_nodes), "cost": math.inf, "first_iter": None}

    best_idx, best_dg = min(goal_cands, key=lambda item: float(costs[item[0]] + item[1]))
    chain = []
    cur = best_idx
    while cur >= 0:
        chain.append(pts[cur].copy())
        cur = int(parents[cur])
    chain.reverse()
    if best_dg > 1e-12:
        chain.append(goal_pt.copy())
    path = np.asarray(chain, dtype=float)
    total_cost = float(np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1))) if len(path) > 1 else 0.0
    return path, {"n_nodes": int(n_nodes), "cost": total_cost, "first_iter": first_iter}
    # END TODO 4


# ============================================================================ TODO 5 · smoothing
def shortcut(path, is_free, rng, n_iter: int = 200):
    """Random shortcutting: pick two points on the path, and if the straight segment between them is free,
    replace everything in between by that segment. The first and last points never move.

    Returns:
        ``(N, 2)`` array, never longer than the input path.
    """
    # BEGIN TODO 5
    pts = [row.copy() for row in np.asarray(path, float)]
    for _ in range(int(n_iter)):
        n = len(pts)
        if n <= 2:
            break
        i = int(rng.integers(0, n - 2))
        j = int(rng.integers(i + 2, n))
        if is_free(pts[i], pts[j]):
            pts = pts[:i + 1] + pts[j:]
    return np.asarray(pts, dtype=float)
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
    ac = c - a
    cross = ab[:, 0] * ac[:, 1] - ab[:, 1] * ac[:, 0]
    denom = np.linalg.norm(ab, axis=1) * np.linalg.norm(bc, axis=1) * np.linalg.norm(ac, axis=1)
    return np.where(denom > 1e-12, 2.0 * cross / np.maximum(denom, 1e-12), 0.0)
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
    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    p = np.asarray(path, float)
    n = len(p)
    idx = max(0, min(int(idx), n - 1))

    end = idx
    cum = 0.0
    max_win = 2.0 * float(lookahead)
    while end + 1 < n and cum < max_win:
        cum += float(math.hypot(p[end + 1, 0] - p[end, 0], p[end + 1, 1] - p[end, 1]))
        end += 1

    seg_d2 = (p[idx:end + 1, 0] - x) ** 2 + (p[idx:end + 1, 1] - y) ** 2
    idx = idx + int(np.argmin(seg_d2))

    d_ahead = np.hypot(p[idx:, 0] - x, p[idx:, 1] - y)
    far = np.flatnonzero(d_ahead >= float(lookahead))
    t_idx = idx + int(far[0]) if len(far) > 0 else n - 1
    target = p[t_idx].copy()

    dx = float(target[0]) - x
    dy = float(target[1]) - y
    L = math.hypot(dx, dy)
    if L < 1e-9:
        return 0.0, 0.0, int(idx), target

    alpha = float(wrap(math.atan2(dy, dx) - yaw))
    if abs(alpha) > math.pi / 2.0:
        v = 0.0
        w = float(w_max * (1.0 if alpha >= 0.0 else -1.0))
    else:
        v = float(v_ref)
        w = 2.0 * v * math.sin(alpha) / L
        if abs(w) > w_max:
            scale = w_max / abs(w)
            w = math.copysign(w_max, w)
            v = v * scale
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
    goal = p[-1]
    sp = world.start if start_pose is None else start_pose
    state = np.array([float(sp[0]), float(sp[1]), float(sp[2]), 0.0, 0.0], dtype=float)
    traj = [state.copy()]
    idx = 0
    n_steps = int(round(float(max_time) / DT))
    status = "timeout"

    if world.collides(state[:2]):
        status = "collision"
    elif float(np.linalg.norm(state[:2] - goal)) <= goal_tol:
        status = "goal"
    else:
        for _ in range(n_steps):
            dist_goal = float(np.linalg.norm(state[:2] - goal))
            v_use = max(0.1, float(v_ref) * (dist_goal / float(lookahead))) if dist_goal < float(lookahead) else float(v_ref)
            v_cmd, w_cmd, idx, _ = pure_pursuit(state[:3], p, idx, lookahead, v_ref=v_use)
            state = unicycle_step(state, v_cmd, w_cmd, DT)
            traj.append(state.copy())
            if world.collides(state[:2]):
                status = "collision"
                break
            if float(np.linalg.norm(state[:2] - goal)) <= goal_tol:
                status = "goal"
                break

    traj_arr = np.asarray(traj, dtype=float)
    elapsed = round((len(traj_arr) - 1) * DT, 10)
    return {"status": status, "time": float(elapsed), "traj": traj_arr}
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
    raise NotImplementedError("bonus chưa làm")
    # END BONUS
