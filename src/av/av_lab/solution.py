"""Your code for the AV branch: fill in every ``# BEGIN TODO n`` ... ``# END TODO n`` block.

The names and signatures of ``astar``, ``quintic_lane_change``, ``pid_step``, ``pure_pursuit``, ``stanley``,
``mpc_step`` and ``Controller`` are the same as in ``avsim/stubs.py`` (see ``avsim/docs`` in the AV-SIM repo).
Units: metres, seconds, radians. Angles counter-clockwise, ``yaw = 0`` along +x.

TODO 1  bicycle_step, turning_radius          kinematics
TODO 2  astar, plan_parking                   grid planning (parking lot)
TODO 3  quintic_lane_change, min_duration     trajectory for a lane change
TODO 4  pid_step                              speed control
TODO 5  pure_pursuit, stanley                 steering laws
TODO 6  LaneKeeper                            closed loop in one lane
TODO 7  Controller                            full highway driver (lane changes + traffic)
Bonus   mpc_step, safety_filter
"""
from __future__ import annotations

import heapq
import math

import numpy as np

from .scaffold import DriverScaffold, curve_speed

__all__ = ["bicycle_step", "turning_radius", "astar", "inflate", "plan_parking", "quintic_lane_change",
           "min_duration", "resample", "fillet", "pid_step", "pure_pursuit", "stanley", "LaneKeeper", "Controller", "mpc_step",
           "safety_filter", "WHEELBASE", "MAX_STEER"]

WHEELBASE = 2.8   # m, same car as avsim.vehicle.CAR
MAX_STEER = 0.55  # rad


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ============================================================================ TODO 1 · kinematics
def bicycle_step(state, steer: float, accel: float, dt: float = 0.05, wheelbase: float = WHEELBASE):
    """One Euler step of the kinematic bicycle, reference point at the centre of the car (``lr = L / 2``).

    ``beta = atan(lr / L * tan(steer))``; ``x += v cos(yaw + beta) dt``; ``y += v sin(yaw + beta) dt``;
    ``yaw += v / lr * sin(beta) dt``; ``v = max(0, v + accel dt)``. (The engine ``avsim.vehicle.step_bicycle``
    uses the midpoint of ``v`` and ``yaw`` instead, so after 5 s the two differ by ~0.2 m: integration error.)

    Args:
        state: ``[x, y, yaw, v]``.
        steer: Front-wheel angle (rad), already within limits.
        accel: Acceleration (m/s^2).

    Returns:
        New ``np.array([x, y, yaw, v])``.
    """
    # BEGIN TODO 1
    x, y, yaw, v = state
    rear_length = wheelbase / 2
    beta = math.atan(0.5 * math.tan(steer))
    return np.array([
        x + v * math.cos(yaw + beta) * dt,
        y + v * math.sin(yaw + beta) * dt,
        yaw + v / rear_length * math.sin(beta) * dt,
        max(0.0, v + accel * dt),
    ])
    # END TODO 1


def turning_radius(steer: float, wheelbase: float = WHEELBASE) -> float:
    """Radius (m) of the circle driven by the rear axle at a constant steering angle: ``L / tan(steer)``.

    Returns ``inf`` for ``steer == 0``; the sign follows the steering (positive = left).
    """
    # BEGIN TODO 1
    return wheelbase / math.tan(steer) if steer else math.inf
    # END TODO 1


# ============================================================================ TODO 2 · grid planning
def inflate(grid, radius_cells: int):
    """Grow obstacles by ``radius_cells`` (disc kernel) so the car can be planned as a point. Given."""
    g = np.asarray(grid, bool)
    out = g.copy()
    r = int(radius_cells)
    H, W = g.shape
    for dr in range(-r, r + 1):
        for dc in range(-r, r + 1):
            if dr * dr + dc * dc > r * r + 0.5 or (dr == 0 and dc == 0):
                continue
            src = g[max(0, -dr):H - max(0, dr), max(0, -dc):W - max(0, dc)]
            out[max(0, dr):H - max(0, -dr), max(0, dc):W - max(0, -dc)] |= src
    return out


def astar(blocked, start, goal):
    """A* between two ``(row, col)`` cells of a boolean grid (``True`` = blocked).

    8-connected moves (cost 1 straight, sqrt(2) diagonal), Euclidean heuristic, and no corner cutting:
    a diagonal move is forbidden when either of the two cells it passes between is blocked.

    Returns:
        List of ``(row, col)`` from start to goal (both included), or ``None`` if unreachable.
    """
    # BEGIN TODO 2
    grid = np.asarray(blocked, dtype=bool)
    start, goal = tuple(start), tuple(goal)
    height, width = grid.shape
    for row, col in (start, goal):
        if not (0 <= row < height and 0 <= col < width) or grid[row, col]:
            return None

    cost = {start: 0.0}
    parent = {start: None}
    queue = [(math.dist(start, goal), 0.0, start)]
    while queue:
        _, distance, cell = heapq.heappop(queue)
        if distance > cost[cell]:
            continue
        if cell == goal:
            path = []
            while cell is not None:
                path.append(cell)
                cell = parent[cell]
            return path[::-1]

        row, col = cell
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                nr, nc = row + dr, col + dc
                if not (dr or dc) or not (0 <= nr < height and 0 <= nc < width) or grid[nr, nc]:
                    continue
                if dr and dc and (grid[row, nc] or grid[nr, col]):
                    continue
                neighbor = (nr, nc)
                candidate = distance + math.hypot(dr, dc)
                if candidate < cost.get(neighbor, math.inf):
                    cost[neighbor] = candidate
                    parent[neighbor] = cell
                    heapq.heappush(queue, (candidate + math.dist(neighbor, goal), candidate, neighbor))
    return None
    # END TODO 2


def plan_parking(env, margin_cells: int = 1, margin: float = 0.3, radius: float = 3.0, spacing: float = 0.25):
    """Path from ``env.start`` to ``env.goal`` in a ``parking_aa`` scenario.

    Try inflated A* routes to a point aligned with the bay entrance. Check the
    car footprint along shortcuts, round corners with ``fillet``, and resample
    every ``spacing`` metres for the built-in nearest-waypoint follower.

    Returns:
        ``(n, 2)`` array of ``[x, y]`` (m), or ``None``.
    """
    # BEGIN TODO 2
    start = np.array(env.start[:2], float)
    goal = np.array(env.goal[:2], float)
    start_heading, goal_heading = env.start[2], env.goal[2]
    start_dir = np.array([math.cos(start_heading), math.sin(start_heading)])
    goal_dir = np.array([math.cos(goal_heading), math.sin(goal_heading)])
    start_cell, goal_cell = env.cell_of(*start), env.cell_of(*goal)
    best_path, best_score = None, None

    def segment_free(a, b, free):
        delta = b - a
        length = math.hypot(*delta)
        if length < 1e-9:
            return True
        heading = math.atan2(delta[1], delta[0])
        samples = max(1, math.ceil(length / 0.25))
        return all(free(*point, heading) for point in np.linspace(a, b, samples + 1))

    for inflation in range(margin_cells + 1, -1, -1):
        grid = inflate(env.grid, inflation)
        grid[start_cell] = grid[goal_cell] = False
        for entry_distance in (5.5, 4.0, 6.5, 0.0):
            # An approach in the bay's heading keeps the car aligned through its narrow mouth.
            approach = goal - entry_distance * goal_dir
            approach_cell = env.cell_of(*approach)
            cells = astar(grid, start_cell, approach_cell)
            if cells is None or len(cells) < 2:
                continue
            points = (np.asarray(cells, float)[:, ::-1] + 0.5) * env.cell
            points[0], points[-1] = start, approach

            for clearance in dict.fromkeys((margin, 0.0)):
                def free(x, y, heading):
                    if clearance == 0:
                        return env.pose_free(x, y, heading)
                    lateral_x = -clearance * math.sin(heading)
                    lateral_y = clearance * math.cos(heading)
                    return (
                        env.pose_free(x, y, heading)
                        and env.pose_free(x + lateral_x, y + lateral_y, heading)
                        and env.pose_free(x - lateral_x, y - lateral_y, heading)
                    )

                if entry_distance and not segment_free(approach, goal, free):
                    continue
                for departure_distance in (0.0, 2.0):
                    simplified = [start]
                    if departure_distance:
                        departure = start + departure_distance * start_dir
                        if not segment_free(start, departure, free):
                            continue
                        simplified.append(departure)
                    index = 0
                    while index < len(points) - 1:
                        # Keep a grid waypoint if no shortcut fits. Check the final
                        # footprint after filleting, when its heading is continuous.
                        next_index = next(
                            (j for j in range(len(points) - 1, index, -1)
                             if segment_free(simplified[-1], points[j], free)),
                            index + 1,
                        )
                        point = points[next_index]
                        if math.dist(point, simplified[-1]) > 1e-9:
                            simplified.append(point)
                        index = next_index
                    if entry_distance:
                        simplified.append(goal)

                    for corner_radius in dict.fromkeys((max(radius, 4.6), radius)):
                        rounded = fillet(simplified, corner_radius, free)
                        path = resample(rounded, spacing)
                        check = env.check_path(path)
                        if not check["valid"]:
                            continue
                        footprint_ok = all(segment_free(a, b, env.pose_free) for a, b in zip(path, path[1:]))
                        if not footprint_ok:
                            continue
                        score = (not check["curvature_ok"], check["max_curvature"], check["length_m"])
                        if best_score is None or score < best_score:
                            best_path, best_score = path, score
                        if check["max_curvature"] <= 0.23:
                            return path
    return best_path
    # END TODO 2


def fillet(path, radius: float, free, step: float = 0.25):
    """Replace each corner of a polyline by a circular arc tangent to both legs. Given.

    The arc radius is ``radius``, smaller if a leg is too short (an arc may use at most half of a middle
    leg and all but 0.5 m of a first or last leg) or if ``free(x, y, heading)`` fails on the arc; a corner
    whose radius drops under 1 m is kept sharp.
    """
    p = np.asarray(path, float)
    if len(p) < 3:
        return p
    out = [p[0]]
    for i in range(1, len(p) - 1):
        a, c, b = p[i - 1], p[i], p[i + 1]
        l1, l2 = np.hypot(*(c - a)), np.hypot(*(b - c))
        u1, u2 = (c - a) / l1, (b - c) / l2
        cross = u1[0] * u2[1] - u1[1] * u2[0]
        theta = math.atan2(abs(cross), float(u1 @ u2))  # turning angle
        if theta < 1e-3:
            out.append(c)
            continue
        cap1 = l1 - 0.5 if i == 1 else 0.5 * l1
        cap2 = l2 - 0.5 if i == len(p) - 2 else 0.5 * l2
        r = min(radius, max(min(cap1, cap2), 0.0) / math.tan(theta / 2))
        arc = None
        while r >= 1.0:
            t = r * math.tan(theta / 2)
            start = c - u1 * t
            normal = np.array([-u1[1], u1[0]]) * math.copysign(1.0, cross)
            centre = start + normal * r
            n = max(2, int(math.ceil(r * theta / step)))
            phi0 = math.atan2(*(start - centre)[::-1])
            phis = phi0 + math.copysign(1.0, cross) * theta * np.arange(n + 1) / n
            cand = centre + r * np.stack([np.cos(phis), np.sin(phis)], axis=1)
            heads = phis + math.copysign(math.pi / 2, cross)
            if all(free(q[0], q[1], h) for q, h in zip(cand, heads)):
                arc = cand
                break
            r *= 0.7
        out.extend(arc if arc is not None else [c])
    out.append(p[-1])
    return np.array(out)




def resample(path, spacing: float = 0.25):
    """Points every ``spacing`` metres along a polyline (first and last point kept). Given."""
    p = np.asarray(path, float)
    cum = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))])
    if cum[-1] < 1e-9:
        return p[:1].copy()
    s = np.append(np.arange(0.0, cum[-1], spacing), cum[-1])
    return np.stack([np.interp(s, cum, p[:, 0]), np.interp(s, cum, p[:, 1])], axis=1)


# ============================================================================ TODO 3 · lane change
def quintic_lane_change(road, s0: float, d0: float, d_dot0: float, d1: float, v: float, T: float, dt: float = 0.1):
    """Lateral quintic ``d(t) = sum c_i t^i`` from ``d0`` to ``d1`` in ``T`` seconds at constant speed ``v``.

    Boundary conditions: ``d(0) = d0``, ``d'(0) = d_dot0``, ``d''(0) = 0``, ``d(T) = d1``, ``d'(T) = d''(T) = 0``.
    Sample ``t = 0, dt, ..., T``; ``s = s0 + v t``; ``xy`` from ``road.to_xy(s, d)``.

    Returns:
        dict ``t, s, d, xy (n, 2), jerk_cost`` (``sum(d'''(t)^2) * dt``) and ``coeffs`` (6,), lowest order first.
    """
    # BEGIN TODO 3
    if T <= 0 or dt <= 0:
        raise ValueError("T and dt must be positive")

    # Solve the boundary conditions in normalized time, then convert to seconds.
    displacement = d1 - d0
    initial_slope = T * d_dot0
    coeffs = np.array([
        d0, d_dot0, 0.0,
        (10 * displacement - 6 * initial_slope) / T ** 3,
        (-15 * displacement + 8 * initial_slope) / T ** 4,
        (6 * displacement - 3 * initial_slope) / T ** 5,
    ])
    t = np.arange(0.0, T, dt)
    t = np.append(t[t < T], T)
    s = s0 + v * t
    d = np.polynomial.polynomial.polyval(t, coeffs)
    x, y, _ = road.to_xy(s, d)
    jerk = 6 * coeffs[3] + 24 * coeffs[4] * t + 60 * coeffs[5] * t ** 2
    return {"t": t, "s": s, "d": d, "xy": np.column_stack((x, y)),
            "jerk_cost": float(np.dot(jerk, jerk) * dt), "coeffs": coeffs}
    # END TODO 3


def min_duration(D: float, a_lat_max: float = 2.0, j_lat_max: float = 4.0) -> float:
    """Shortest ``T`` (s) for a rest-to-rest quintic of lateral size ``|D|`` (m) that respects both limits.

    For that quintic the peak lateral acceleration is ``10 / sqrt(3) * D / T^2`` and the peak jerk is
    ``60 * D / T^3`` (derive them: maxima of ``d''`` and ``d'''``).
    """
    # BEGIN TODO 3
    distance = abs(D)
    return max(math.sqrt(10 * distance / (math.sqrt(3) * a_lat_max)),
               (60 * distance / j_lat_max) ** (1 / 3))
    # END TODO 3


# ============================================================================ TODO 4 · PID
def pid_step(state, err: float, dt: float, kp: float, ki: float = 0.0, kd: float = 0.0,
             limit: float = float("inf"), i_limit: float = float("inf")):
    """One PID step without hidden state; ``state = (integral, previous_error)``, start with ``(0.0, None)``.

    ``integral`` is clamped to ``[-i_limit, i_limit]`` (anti wind-up); the derivative is 0 on the first call;
    ``u = kp e + ki integral + kd de/dt`` is clipped to ``[-limit, limit]``.

    Returns:
        ``(u, (integral, err))``.
    """
    # BEGIN TODO 4
    integral, previous_error = state
    integral = max(-i_limit, min(i_limit, integral + err * dt))
    derivative = 0.0 if previous_error is None else (err - previous_error) / dt
    effort = kp * err + ki * integral + kd * derivative
    return max(-limit, min(limit, effort)), (integral, err)
    # END TODO 4


# ============================================================================ TODO 5 · steering laws
def pure_pursuit(pose, target, wheelbase: float = WHEELBASE) -> float:
    """Steering (rad) that puts a bicycle at ``pose = (x, y, yaw)`` on a circle through ``target = (x, y)``.

    With ``(lx, ly)`` the target in the car frame and ``l^2 = lx^2 + ly^2``: ``atan2(2 L ly, l^2)`` (0 if ``l^2 < 1e-6``).
    """
    # BEGIN TODO 5
    x, y, yaw = pose
    dx, dy = target[0] - x, target[1] - y
    distance_sq = dx * dx + dy * dy
    if distance_sq < 1e-6:
        return 0.0
    lateral = -math.sin(yaw) * dx + math.cos(yaw) * dy
    return math.atan2(2 * wheelbase * lateral, distance_sq)
    # END TODO 5


def stanley(pose, v: float, path_xy, path_yaw, k: float = 1.2, k_soft: float = 1.0, wheelbase: float = WHEELBASE) -> float:
    """Stanley steering (rad) measured at the front axle (``pose`` is the car centre, front = centre + L/2).

    Nearest path point ``p`` to the front axle; cross-track error ``e`` positive when the axle is LEFT of the path;
    return ``wrap(path_yaw[p] - yaw) + atan2(-k e, v + k_soft)``.
    """
    # BEGIN TODO 5
    x, y, yaw = pose
    front = np.array([x + wheelbase / 2 * math.cos(yaw), y + wheelbase / 2 * math.sin(yaw)])
    offsets = front - np.asarray(path_xy, float)
    nearest = int(np.argmin(np.sum(offsets ** 2, axis=1)))
    heading = path_yaw[nearest]
    dx, dy = offsets[nearest]
    error = -math.sin(heading) * dx + math.cos(heading) * dy
    return _wrap(heading - yaw) + math.atan2(-k * error, v + k_soft)
    # END TODO 5


# ============================================================================ TODO 6 · lane keeper
class LaneKeeper:
    """Keeps the lane the car starts in at ``v_set`` (curve speed limit applied), no lane changes.

    Args:
        road: ``avsim.road.Road``.
        v_set: Cruise speed (m/s).
        law: ``'stanley'`` or ``'pure_pursuit'``.
        k: Stanley gain.
        ld_gain: Pure-pursuit look-ahead ``max(ld_min, ld_gain * v)`` (m).
        ld_min: Minimum look-ahead (m).
        ff: Add curvature feed-forward ``atan(L * kappa)`` to Stanley.
        kp_v, ki_v: PI gains of the speed loop (``pid_step``).

    ``LaneKeeper(...)(obs) -> (steer, accel)``.
    """

    def __init__(self, road, v_set: float = 23.0, law: str = "stanley", k: float = 1.2, ld_gain: float = 0.5,
                 ld_min: float = 4.0, ff: bool = True, kp_v: float = 0.6, ki_v: float = 0.05):
        if law not in ("stanley", "pure_pursuit"):
            raise ValueError("law must be 'stanley' or 'pure_pursuit'")
        self.road, self.v_set, self.law, self.k = road, v_set, law, k
        self.ld_gain, self.ld_min, self.ff, self.kp_v, self.ki_v = ld_gain, ld_min, ff, kp_v, ki_v
        self.lane_d = None
        self.pid = (0.0, None)

    def __call__(self, obs):
        # BEGIN TODO 6
        x, y, yaw, v = map(float, obs["ego"][:4])
        s, d = map(float, obs["frenet"][:2])
        if self.lane_d is None:
            self.lane_d = float(self.road.lane_d(self.road.lane_index(d)))

        if self.law == "pure_pursuit":
            lookahead = max(self.ld_min, self.ld_gain * v)
            target = self.road.to_xy(s + lookahead, self.lane_d)[:2]
            steer = pure_pursuit((x, y, yaw), target)
        else:
            front_x = x + WHEELBASE / 2 * math.cos(yaw)
            front_y = y + WHEELBASE / 2 * math.sin(yaw)
            front_s, _, _ = self.road.project(front_x, front_y, hint=s)
            path_x, path_y, front_heading = self.road.to_xy(front_s, self.lane_d)
            steer = stanley((x, y, yaw), v, [[path_x, path_y]], [front_heading], k=self.k)
            if self.ff:
                curvature = float(self.road.curvature_at(s))
                curvature /= 1 - self.lane_d * curvature
                feedforward = math.atan(WHEELBASE * curvature)
                beta = math.atan(0.5 * math.tan(feedforward))
                centre_heading = float(self.road.at(s)[2])
                steer += feedforward - beta + _wrap(centre_heading - front_heading)

        speed = curve_speed(self.road, s, self.v_set)
        accel, self.pid = pid_step(self.pid, speed - v, 0.05, self.kp_v, self.ki_v,
                                   limit=3.0, i_limit=8.0)
        return float(np.clip(steer, -MAX_STEER, MAX_STEER)), accel
        # END TODO 6


# ============================================================================ TODO 7 · full driver
class Controller(DriverScaffold):
    """Driver for ``drive_course``: ``Controller(road)(obs) -> (steer_rad, accel_mps2, extras)``.

    Given by the scaffold: ``perceive``, ``lead_gap``, ``lane_is_safe``, ``blocked_ahead``, ``speed_command``.
    You write the behaviour: when to change lane (a slower car blocks us and the target lane is safe; go back
    right when the right lane is free), the lateral plan (``quintic_lane_change`` with ``T = max(t_lc,
    min_duration(...))``) and the tracking (Stanley on the planned ``d`` + curvature feed-forward).
    """

    def __init__(self, road, v_set: float = 23.0, t_lc: float = 4.5, k_lat: float = 1.5, k_soft: float = 2.0,
                 **scaffold_kw):
        super().__init__(road, v_set, t_lc, **scaffold_kw)   # e.g. j_brake, j_up
        self.k_lat, self.k_soft = k_lat, k_soft
        self.plan = None       # dict from quintic_lane_change while a lane change is running
        self.target = None     # lane index we are driving in / towards
        self.accel = 0.0
        self.cooldown = 0.0    # seconds before another lane change may start

    def _d_ref(self, t, lane_d):
        """Lateral reference (m) at time ``t``: the running quintic, else the target lane centre (no side effects)."""
        # BEGIN TODO 7
        if self.plan is None:
            return lane_d
        elapsed = min(max(t - self.plan["start_time"], 0.0), self.plan["t"][-1])
        return float(np.polynomial.polynomial.polyval(elapsed, self.plan["coeffs"]))
        # END TODO 7

    def _decide(self, obs, s, d, v, acts):
        """Pick the target lane; start a quintic plan when it changes."""
        # BEGIN TODO 7
        time = float(obs["t"])
        if self.target is None:
            self.target = int(self.road.lane_index(d))
        if self.plan is not None:
            if time < self.plan["start_time"] + self.plan["t"][-1]:
                return
            self.plan = None
            self.cooldown = time + 1.5
        if time < self.cooldown:
            return

        lane = self.target
        lane_d = float(self.road.lane_d(lane))
        blocked = self.blocked_ahead(lane_d, s, v, acts)
        candidates = (lane - 1, lane + 1) if blocked else (lane - 1,)
        for candidate in candidates:
            if not 0 <= candidate < self.road.lanes:
                continue
            destination = float(self.road.lane_d(candidate))
            lead = self.lead_gap(destination, s, acts)
            if lead is not None and lead[0] < 7.0 + 1.5 * v + 2.0 * max(v - lead[1], 0.0):
                continue
            duration = max(self.t_lc, min_duration(destination - d))
            if not self.lane_is_safe(candidate, s, d, v, acts, horizon=max(5.0, duration)):
                continue

            # The centre moves in the direction of yaw plus the bicycle slip angle.
            beta = math.atan(0.5 * math.tan(float(obs["ego"][4])))
            lateral_speed = v * math.sin(float(obs["frenet"][2]) + beta)
            self.plan = quintic_lane_change(self.road, s, d, lateral_speed, destination, v, duration)
            self.plan.update(start_time=time, source=lane)
            self.target = candidate
            break
        # END TODO 7

    def __call__(self, obs):
        # BEGIN TODO 7
        x, y, yaw, v = map(float, obs["ego"][:4])
        s, d = map(float, obs["frenet"][:2])
        time = float(obs["t"])
        actors = self.perceive(obs)
        self._decide(obs, s, d, v, actors)
        lane_d = float(self.road.lane_d(self.target))
        ref_d = self._d_ref(time, lane_d)

        # Estimate tangent and curvature of the moving reference in world coordinates.
        # Use spatial differences, with time mapped through the current forward speed.
        forward_speed = max(v, 2.0)

        def reference(offset):
            offset_d = self._d_ref(time + offset / forward_speed, lane_d)
            return np.array(self.road.to_xy(s + offset, offset_d)[:2])

        behind, centre, ahead = reference(-1.0), reference(0.0), reference(1.0)
        tangent = (ahead - behind) / 2
        second = ahead - 2 * centre + behind
        tangent_length = math.hypot(*tangent)
        heading = math.atan2(tangent[1], tangent[0])
        curvature = (tangent[0] * second[1] - tangent[1] * second[0]) / tangent_length ** 3
        feedforward = math.atan(WHEELBASE * curvature)
        beta = math.atan(0.5 * math.tan(feedforward))

        front = np.array([x + WHEELBASE / 2 * math.cos(yaw), y + WHEELBASE / 2 * math.sin(yaw)])
        front_s, _, _ = self.road.project(*front, hint=s)
        front_ref = reference(front_s - s)
        front_heading = heading + curvature * (front_s - s) * tangent_length
        dx, dy = front - front_ref
        cross_track = -math.sin(front_heading) * dx + math.cos(front_heading) * dy
        steer = feedforward + _wrap(heading - beta - yaw)
        steer += math.atan2(-self.k_lat * cross_track, v + self.k_soft)
        steer_limit = min(MAX_STEER, math.atan(2.95 * WHEELBASE / max(v * v, 1e-6)))

        lanes = [lane_d]
        if self.plan is not None:
            source_d = float(self.road.lane_d(self.plan["source"]))
            if abs(d - source_d) < 2.6:
                lanes.append(source_d)
        self.accel = self.speed_command(s, d, v, lanes, actors, self.accel)
        extras = {"target_lane": self.target, "d_ref": ref_d, "lane_change": self.plan is not None}
        return float(np.clip(steer, -steer_limit, steer_limit)), self.accel, extras
        # END TODO 7


# ============================================================================ Bonus · MPC and safety filter
def mpc_step(e_y: float, e_psi: float, v, kappa, steer_prev: float = 0.0, ref=0.0, horizon: int = 15, dt: float = 0.1,
             q_y: float = 2.0, q_psi: float = 0.5, r: float = 0.5, r_rate: float = 2.0, wheelbase: float = WHEELBASE,
             max_steer: float = MAX_STEER, max_rate: float = 1.2, iters: int = 60, warm=None):
    """Lateral MPC on ``e_y += v dt e_psi``, ``e_psi += (v dt / L) u - v kappa dt`` (same signature as ``avsim.stubs``).

    The predicted errors are linear in ``u``, so the cost is a quadratic ``0.5 u^T H u + g^T u + c``. Solve it by
    projected gradient (step ``1 / lambda_max(H)``), projecting after every step onto ``|u| <= max_steer`` and the
    rate limit (clip each ``u[k]`` to ``u[k-1] +- max_rate dt`` in order).

    Returns:
        ``(steer, info)`` with ``info = {"u": (N,), "e_y": (N+1,), "e_psi": (N+1,), "cost": float}``.
    """
    # BEGIN BONUS
    if horizon < 1 or dt <= 0:
        raise ValueError("horizon and dt must be positive")

    distance = np.broadcast_to(np.asarray(v, float), (horizon,)) * dt
    curvature = np.broadcast_to(np.asarray(kappa, float), (horizon,))
    target = np.broadcast_to(np.asarray(ref, float), (horizon,))
    feedforward = np.arctan(wheelbase * curvature)

    # Predicted states are an affine function of the horizon's steering commands.
    cumulative = np.tril(np.ones((horizon, horizon)))
    heading_map = cumulative * (distance / wheelbase)
    lateral_map = (np.tril(cumulative, k=-1) * distance) @ heading_map
    heading_base = e_psi - np.cumsum(distance * curvature)
    lateral_base = e_y + np.cumsum(distance * np.r_[e_psi, heading_base[:-1]])
    differences = np.eye(horizon) - np.eye(horizon, k=-1)
    previous = np.zeros(horizon)
    previous[0] = steer_prev

    hessian = 2 * (q_y * lateral_map.T @ lateral_map + q_psi * heading_map.T @ heading_map
                   + r * np.eye(horizon) + r_rate * differences.T @ differences)
    gradient_offset = 2 * (q_y * lateral_map.T @ (lateral_base - target) + q_psi * heading_map.T @ heading_base
                           - r * feedforward - r_rate * differences.T @ previous)

    step_limit = max_rate * dt
    steer = np.clip(feedforward, -max_steer, max_steer) if warm is None else np.array(warm, dtype=float, copy=True)
    if steer.shape != (horizon,):
        raise ValueError("warm must contain one steering command per horizon step")

    def project(commands):
        last = max(-max_steer, min(max_steer, steer_prev))
        for i in range(horizon):
            lower = max(-max_steer, last - step_limit)
            upper = min(max_steer, last + step_limit)
            commands[i] = last = max(lower, min(upper, commands[i]))

    project(steer)
    largest_eigenvalue = float(np.linalg.eigvalsh(hessian)[-1])
    if largest_eigenvalue > 0:
        for _ in range(iters):
            updated = steer - (hessian @ steer + gradient_offset) / largest_eigenvalue
            project(updated)
            if np.max(np.abs(updated - steer)) < 1e-7:
                steer = updated
                break
            steer = updated

    lateral = lateral_base + lateral_map @ steer
    heading = heading_base + heading_map @ steer
    cost = (q_y * np.sum((lateral - target) ** 2) + q_psi * np.sum(heading ** 2)
            + r * np.sum((steer - feedforward) ** 2) + r_rate * np.sum((differences @ steer - previous) ** 2))
    return float(steer[0]), {"u": steer, "e_y": np.r_[e_y, lateral], "e_psi": np.r_[e_psi, heading],
                             "cost": float(cost)}
    # END BONUS


def safety_filter(steer: float, accel: float, v: float, gap=None, v_lead: float = 0.0, a_lat_max: float = 3.0,
                  ttc_min: float = 3.0, d0: float = 5.0, a_brake: float = -6.0, wheelbase: float = WHEELBASE):
    """Last layer before the actuators: change the command only when it is unsafe.

    1. Lateral: the bicycle at speed ``v`` and steering ``delta`` has ``a_lat = v^2 tan(delta) / L``; clamp
       ``|delta| <= atan(a_lat_max L / v^2)``.
    2. Longitudinal: with a car ahead (``gap`` m, closing speed ``v - v_lead > 0``) and time to collision
       ``gap / (v - v_lead) < ttc_min``, command at most the deceleration that stops the closing before
       ``d0``: ``-(v - v_lead)^2 / (2 max(gap - d0, 0.5))`` (and never weaker than the planner's command).

    Returns:
        ``(steer, accel, info)`` with ``info = {"lat_clamped": bool, "ttc": float, "brake": bool}``.
    """
    # BEGIN BONUS
    steer_limit = math.atan2(a_lat_max * wheelbase, v * v) if v else math.inf
    safe_steer = max(-steer_limit, min(steer_limit, steer))
    closing_speed = v - v_lead
    ttc = max(0.0, gap) / closing_speed if gap is not None and closing_speed > 0 else math.inf
    safe_accel = accel
    if ttc < ttc_min:
        required = -(closing_speed ** 2) / (2 * max(gap - d0, 0.5))
        safe_accel = min(accel, max(a_brake, required))
    return safe_steer, safe_accel, {"lat_clamped": safe_steer != steer, "ttc": ttc, "brake": safe_accel < accel}
    # END BONUS
