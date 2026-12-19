"""
Dynamic Window Approach scoring, free of ROS.

Fox, Burgard and Thrun, "The dynamic window approach to collision
avoidance", IEEE Robotics and Automation Magazine, 1997.

All geometry is in the robot frame at the current instant: x forward,
y left, yaw counter-clockwise, origin at base_link. Obstacles are the
LiDAR returns as 2D points in that frame.
"""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class DWAConfig:
    """Limits, window resolution and score weights for one DWA step."""

    max_lin_vel: float = 0.5        # m/s
    min_lin_vel: float = 0.0        # m/s, 0 = forward only
    max_ang_vel: float = 1.0        # rad/s
    lin_acc: float = 0.65           # m/s^2, speed up (board step test)
    lin_dec: float = 2.5            # m/s^2, braking (board step test)
    ang_acc: float = 2.0            # rad/s^2 (Gazebo diff_drive limit)
    dt: float = 0.1                 # s, control period (10 Hz)
    horizon: float = 2.0            # s, constant-command simulation
    sim_dt: float = 0.1             # s, rollout step
    v_samples: int = 11
    w_samples: int = 21
    robot_radius: float = 0.25      # m, obstacle_tolerance 0.21 + LiDAR offset
    safety_margin: float = 0.05     # m
    clearance_cap: float = 1.5      # m, free arc length that scores full
    path_step: float = 0.05         # m, arc-length step of the path check
    # Starting weights, not tuned. Fox et al.'s 2.0 / 0.2 / 0.2 stop in
    # front of a 1.2 m wall across the goal line.
    alpha: float = 1.0              # heading weight
    beta: float = 1.0               # clearance weight
    gamma: float = 0.5              # velocity weight
    # Motion model: the robot turns at yaw_rate_gain times the commanded yaw
    # rate (1.0 = Fox's unicycle). Used only to predict paths; the window
    # and the published command stay in commanded units.
    yaw_rate_gain: float = 1.0
    # Stuck escape: below stuck_speed, with the nearest obstacle within
    # robot_radius + safety_margin + stuck_clearance, see dwa_step.
    stuck_speed: float = 0.03       # m/s, under half of lin_acc * dt
    stuck_clearance: float = 0.15   # m


@dataclass(frozen=True)
class DWAResult:
    """Chosen command plus what the window looked like."""

    v: float
    w: float
    n_candidates: int
    n_admissible: int
    escape: int = 0     # stuck escape turning: +1 left, -1 right, 0 off


def dynamic_window(v, w, cfg):
    """
    Velocities reachable within one control period.

    Returns (v_lo, v_hi, w_lo, w_hi), the acceleration window around the
    current (v, w) intersected with the velocity limits.
    """
    v_lo = np.clip(v - cfg.lin_dec * cfg.dt, cfg.min_lin_vel, cfg.max_lin_vel)
    v_hi = np.clip(v + cfg.lin_acc * cfg.dt, cfg.min_lin_vel, cfg.max_lin_vel)
    w_lo = np.clip(w - cfg.ang_acc * cfg.dt, -cfg.max_ang_vel, cfg.max_ang_vel)
    w_hi = np.clip(w + cfg.ang_acc * cfg.dt, -cfg.max_ang_vel, cfg.max_ang_vel)
    return float(v_lo), float(v_hi), float(w_lo), float(w_hi)


def sample_window(window, cfg):
    """Grid of (v, w) candidates over the window, shape (N, 2)."""
    v_lo, v_hi, w_lo, w_hi = window
    vs = np.linspace(v_lo, v_hi, cfg.v_samples)
    ws = np.linspace(w_lo, w_hi, cfg.w_samples)
    if w_lo < 0.0 < w_hi:
        ws = np.union1d(ws, [0.0])   # always offer driving straight
    vv, ww = np.meshgrid(np.unique(vs), ws, indexing='ij')
    return np.column_stack([vv.ravel(), ww.ravel()])


def rollout(cands, cfg):
    """
    Poses of each candidate held constant over time, shape (N, T, 3).

    Exact arc integration from the origin; pose t is at time t * sim_dt,
    t = 1..T, so the start pose is not included. The robot is taken to turn
    at yaw_rate_gain times the commanded yaw rate.
    """
    n_steps = max(1, int(round(cfg.horizon / cfg.sim_dt)))
    t = cfg.sim_dt * np.arange(1, n_steps + 1)          # (T,)
    v = cands[:, 0:1]                                   # (N, 1)
    w = cands[:, 1:2] * cfg.yaw_rate_gain
    yaw = w * t                                         # (N, T)
    straight = np.abs(w) < 1e-9
    w_safe = np.where(straight, 1.0, w)
    x = np.where(straight, v * t, v / w_safe * np.sin(yaw))
    y = np.where(straight, 0.0, v / w_safe * (1.0 - np.cos(yaw)))
    return np.stack([x, y, yaw], axis=-1)


def arc_path(cands, cfg):
    """
    Points along each candidate's circular path, shape (N, S, 2).

    The path is the geometric arc of curvature yaw_rate_gain * w / v
    (the curvature the robot actually drives), sampled every
    path_step metres up to clearance_cap, whatever the speed (Fox et al.
    1997 measure the distance to an obstacle along the curvature, not
    within a time horizon). A candidate with v = 0 turns on the spot and
    its path is the origin.
    """
    n = max(1, int(np.ceil(cfg.clearance_cap / cfg.path_step)))
    s = cfg.path_step * np.arange(1, n + 1)             # (S,)
    v = cands[:, 0:1]
    w = cands[:, 1:2] * cfg.yaw_rate_gain
    moving = np.abs(v) > 1e-9
    k = np.where(moving, w / np.where(moving, v, 1.0), 0.0)   # (N, 1)
    straight = np.abs(k) < 1e-9
    k_safe = np.where(straight, 1.0, k)
    ks = k * s
    sign = np.sign(np.where(moving, v, 1.0))          # reversing runs back
    x = np.where(straight, s, np.sin(ks) / k_safe) * sign
    y = np.where(straight, 0.0, (1.0 - np.cos(ks)) / k_safe)
    x = np.where(moving, x, 0.0)
    y = np.where(moving, y, 0.0)
    return np.stack([x, y], axis=-1)


def scan_to_points(ranges, angle_increment, range_max, x_offset=0.0,
                   max_dist=np.inf):
    """
    Convert LiDAR ranges (index 0 forward, counter-clockwise) to points.

    Returns at range_max or beyond, and non-finite ones, are dropped: they
    mean no obstacle (apf_node's antenna mask writes range_max). x_offset
    is the LiDAR's position ahead of base_link. Points farther than
    max_dist from base_link are dropped, since no candidate can reach them.
    """
    r = np.asarray(ranges, dtype=float)
    ang = angle_increment * np.arange(r.size)
    keep = np.isfinite(r) & (r < range_max)
    r, ang = r[keep], ang[keep]
    pts = np.column_stack([r * np.cos(ang) + x_offset, r * np.sin(ang)])
    if np.isfinite(max_dist) and len(pts):
        pts = pts[np.hypot(pts[:, 0], pts[:, 1]) <= max_dist]
    return pts


def _distances(path, points):
    """Distance from every path point to its nearest obstacle, (N, S)."""
    if len(points) == 0:
        return np.full(path.shape[:2], np.inf)
    flat = path.reshape(-1, 2)
    # |p - q|^2 = |p|^2 + |q|^2 - 2 p.q, one matrix product for all pairs
    sq = ((flat ** 2).sum(1)[:, None] + (points ** 2).sum(1)[None, :]
          - 2.0 * flat @ points.T)
    d = np.sqrt(np.maximum(sq.min(1), 0.0))
    return d.reshape(path.shape[:2])


def evaluate(cands, goal, points, cfg):
    """
    Score every candidate.

    goal is (x, y) in the robot frame. Returns (score, admissible) with
    score = -inf where not admissible.

    - dist: arc length along the candidate's path (arc_path) to the first
      point closer than robot_radius + safety_margin to an obstacle, or
      closer than the robot is now (so a robot already inside the margin
      may move away from the wall, but not towards it); clearance_cap if
      the first clearance_cap metres are free.
    - Admissible (Fox et al. 1997, plus one control period): holding v for
      dt and then braking at lin_dec stops within that distance,
      |v| * dt + v^2 / (2 * lin_dec) <= dist. The pose after one control
      period must also stay outside the collision radius (or not get
      closer, if already inside), since a slow tight arc can creep closer
      between the path samples.
    - heading: 1 - |angle from the heading to the goal| / pi, at the pose
      reached after holding the command for the horizon.
    - clearance: dist / clearance_cap.
    - velocity: |v| / max_lin_vel.
    Each term is divided by its maximum over the admissible set, so all
    three lie in [0, 1] before weighting.
    """
    r_coll = cfg.robot_radius + cfg.safety_margin
    path = arc_path(cands, cfg)
    d = _distances(path, points)                          # (N, S)
    if len(points):
        d_now = float(np.hypot(points[:, 0], points[:, 1]).min())
    else:
        d_now = np.inf
    limit = min(r_coll, d_now - 1e-3)
    hit = d <= limit
    # free arc length: interpolate where the obstacle distance crosses the
    # limit between the last free sample (the start, at d_now, for the
    # first one) and the first hit
    rows = np.arange(len(cands))
    first = hit.argmax(1)
    d_hit = d[rows, first]
    d_prev = np.where(first > 0, d[rows, np.maximum(first - 1, 0)], d_now)
    with np.errstate(invalid='ignore'):      # inf - inf where nothing hits
        frac = np.clip((d_prev - limit) / np.maximum(d_prev - d_hit, 1e-9),
                       0.0, 1.0)
    dist = np.where(hit.any(1), (first + frac) * cfg.path_step,
                    cfg.clearance_cap)
    v = cands[:, 0]
    admissible = np.abs(v) * cfg.dt + v ** 2 / (2.0 * cfg.lin_dec) <= dist
    step = rollout(cands, DWAConfig(horizon=cfg.dt, sim_dt=cfg.dt,
                                    yaw_rate_gain=cfg.yaw_rate_gain))
    d_step = _distances(step[:, :1, :2], points)[:, 0]
    admissible &= (np.abs(v) < 1e-9) | (d_step > min(r_coll, d_now - 1e-6))

    end = rollout(cands, cfg)[:, -1, :]
    goal_dir = np.arctan2(goal[1] - end[:, 1], goal[0] - end[:, 0])
    err = np.angle(np.exp(1j * (goal_dir - end[:, 2])))
    heading = 1.0 - np.abs(err) / np.pi
    clearance = dist / cfg.clearance_cap
    velocity = np.abs(v) / cfg.max_lin_vel

    score = np.full(len(cands), -np.inf)
    if admissible.any():
        def norm(term):
            m = term[admissible].max()
            return term / m if m > 0 else np.zeros_like(term)
        total = (cfg.alpha * norm(heading) + cfg.beta * norm(clearance)
                 + cfg.gamma * norm(velocity))
        score[admissible] = total[admissible]
    return score, admissible


def dwa_step(v, w, goal, points, cfg, escape=0):
    """
    One DWA decision from the current (v, w), goal and obstacle points.

    escape is the previous step's DWAResult.escape (0 at the start of a
    goal). If no candidate is admissible, brake as hard as the window
    allows and keep the current turn rate inside the window.

    Stuck escape (after the PythonRobotics DWA, Sakai et al. 2018,
    arXiv:1808.10703): at the collision radius with an obstacle in the
    front half, every forward arc closes in and is not admissible, and
    turning in place costs heading, so the robot can stay at rest or creep
    for good. The PythonRobotics rule turns in place when the robot and the
    best command are at rest. Here it fires when both are below stuck_speed
    and the nearest obstacle is within robot_radius + safety_margin +
    stuck_clearance: the robot turns in place at the window's limit, away
    from the nearest obstacle, and keeps that direction on later steps
    until the best command is faster than stuck_speed again. Holding the
    direction lets the turn rate build up to max_ang_vel instead of
    alternating sides.
    """
    window = dynamic_window(v, w, cfg)
    cands = sample_window(window, cfg)
    score, admissible = evaluate(cands, np.asarray(goal, float), points, cfg)
    n_adm = int(admissible.sum())
    if n_adm == 0:
        v_lo, _, w_lo, w_hi = window
        return DWAResult(v_lo, float(np.clip(w, w_lo, w_hi)),
                         len(cands), 0, escape)
    best = int(np.argmax(score))
    v_best, w_best = float(cands[best, 0]), float(cands[best, 1])
    if abs(v) < cfg.stuck_speed and abs(v_best) < cfg.stuck_speed \
            and len(points):
        dist = np.hypot(points[:, 0], points[:, 1])
        near = dist.min() <= (cfg.robot_radius + cfg.safety_margin
                              + cfg.stuck_clearance)
        if escape == 0 and near:
            nearest = points[np.argmin(dist)]
            escape = -1 if nearest[1] > 0 else 1   # obstacle left: turn right
        if escape:
            _, _, w_lo, w_hi = window
            return DWAResult(0.0, w_hi if escape > 0 else w_lo,
                             len(cands), n_adm, escape)
    return DWAResult(v_best, w_best, len(cands), n_adm, 0)
