"""Unit tests for the ROS-free DWA scoring (x3_dwa_planner.dwa_core)."""

import numpy as np
import pytest

from x3_dwa_planner.dwa_core import (
    DWAConfig, arc_path, dwa_step, dynamic_window, evaluate, rollout,
    sample_window, scan_to_points,
)

CFG = DWAConfig()


def wall(x, y_lo, y_hi, n=61):
    """Obstacle points on a line x = const, robot frame."""
    ys = np.linspace(y_lo, y_hi, n)
    return np.column_stack([np.full_like(ys, x), ys])


def test_window_at_rest():
    v_lo, v_hi, w_lo, w_hi = dynamic_window(0.0, 0.0, CFG)
    assert v_lo == 0.0                                  # forward only
    assert v_hi == pytest.approx(CFG.lin_acc * CFG.dt)  # 0.065 m/s
    assert w_lo == pytest.approx(-CFG.ang_acc * CFG.dt)
    assert w_hi == pytest.approx(CFG.ang_acc * CFG.dt)


def test_window_at_speed_is_clipped_to_limits():
    v_lo, v_hi, w_lo, w_hi = dynamic_window(0.5, 1.0, CFG)
    assert v_lo == pytest.approx(0.5 - CFG.lin_dec * CFG.dt)   # 0.25
    assert v_hi == pytest.approx(CFG.max_lin_vel)
    assert w_lo == pytest.approx(1.0 - CFG.ang_acc * CFG.dt)
    assert w_hi == pytest.approx(CFG.max_ang_vel)


def test_window_never_reverses():
    v_lo, _, _, _ = dynamic_window(0.05, 0.0, CFG)
    assert v_lo == 0.0
    cands = sample_window(dynamic_window(0.05, 0.0, CFG), CFG)
    assert (cands[:, 0] >= 0.0).all()


def test_window_offers_straight_driving():
    cands = sample_window(dynamic_window(0.2, 0.05, CFG), CFG)
    assert (cands[:, 1] == 0.0).any()


def test_rollout_straight_and_arc():
    cands = np.array([[0.5, 0.0], [0.5, 1.0], [0.0, 1.0]])
    end = rollout(cands, CFG)[:, -1, :]
    T = CFG.horizon
    assert end[0] == pytest.approx([0.5 * T, 0.0, 0.0])
    # circle of radius v / w = 0.5 m
    assert end[1] == pytest.approx(
        [0.5 * np.sin(T), 0.5 * (1 - np.cos(T)), T])
    assert end[2] == pytest.approx([0.0, 0.0, T])        # turn on the spot


def test_arc_path_is_independent_of_speed():
    paths = arc_path(np.array([[0.1, 0.2], [0.4, 0.8]]), CFG)
    assert paths[0] == pytest.approx(paths[1])            # same curvature
    s = np.hypot(np.diff(paths[0, :, 0]), np.diff(paths[0, :, 1]))
    assert s == pytest.approx(CFG.path_step, rel=1e-2)


def test_scan_to_points_frame_and_mask():
    n = 360
    ranges = np.full(n, 12.0)               # range_max = no return
    ranges[0] = 1.0                         # straight ahead
    ranges[90] = 2.0                        # left (counter-clockwise)
    ranges[5] = np.inf
    pts = scan_to_points(ranges, 2 * np.pi / n, 12.0, x_offset=0.04)
    assert len(pts) == 2
    assert pts[0] == pytest.approx([1.04, 0.0])
    assert pts[1] == pytest.approx([0.04, 2.0], abs=1e-9)
    near = scan_to_points(ranges, 2 * np.pi / n, 12.0, max_dist=1.5)
    assert len(near) == 1


def test_open_space_heads_for_goal():
    # goal straight ahead: drive straight at the top of the window
    res = dwa_step(0.3, 0.0, (3.0, 0.0), np.zeros((0, 2)), CFG)
    assert res.v == pytest.approx(0.3 + CFG.lin_acc * CFG.dt)
    assert res.w == pytest.approx(0.0)
    assert res.n_admissible == res.n_candidates
    # goal to the left: turn left
    res = dwa_step(0.3, 0.0, (1.0, 2.0), np.zeros((0, 2)), CFG)
    assert res.w > 0.0


def test_goal_behind_turns_in_place_side():
    res = dwa_step(0.0, 0.0, (-2.0, -0.5), np.zeros((0, 2)), CFG)
    assert res.w < 0.0                      # shorter way round is right


def test_obstacle_ahead_forces_a_turn():
    pts = wall(0.9, -0.3, 0.3)
    res = dwa_step(0.3, 0.0, (3.0, 0.0), pts, CFG)
    assert abs(res.w) > 0.05
    # without the wall the same state drives straight
    free = dwa_step(0.3, 0.0, (3.0, 0.0), np.zeros((0, 2)), CFG)
    assert free.w == pytest.approx(0.0)


def test_admissibility_rejects_arcs_that_cannot_stop():
    # wall 0.33 m ahead, 0.03 m beyond robot_radius + safety_margin
    # (0.30 m): one period at v then braking needs 0.1 v + v^2 / 5 <= 0.03,
    # so v <= 0.17
    pts = wall(0.33, -1.0, 1.0)
    cands = np.array([[0.5, 0.0], [0.25, 0.0], [0.15, 0.0], [0.0, 0.0]])
    _, admissible = evaluate(cands, np.array([3.0, 0.0]), pts, CFG)
    assert admissible.tolist() == [False, False, True, True]


def test_no_admissible_command_brakes():
    # robot at full speed with a wall right at the collision radius
    pts = wall(0.27, -1.0, 1.0)
    res = dwa_step(0.5, 0.0, (3.0, 0.0), pts, CFG)
    assert res.n_admissible == 0
    assert res.v == pytest.approx(0.5 - CFG.lin_dec * CFG.dt)
    assert res.w == pytest.approx(0.0)


def test_inside_radius_may_move_away_not_closer():
    # wall 0.24 m to the right, inside robot_radius + safety_margin
    pts = np.column_stack([np.linspace(-1, 1, 81), np.full(81, -0.24)])
    cands = np.array([[0.05, 0.5], [0.05, -0.5]])   # veer left, veer right
    _, admissible = evaluate(cands, np.array([3.0, 0.0]), pts, CFG)
    assert admissible[0]
    score, _ = evaluate(cands, np.array([3.0, 0.0]), pts, CFG)
    assert score[0] > score[1]


def test_scores_are_finite_only_for_admissible():
    pts = wall(0.33, -1.0, 1.0)
    cands = sample_window(dynamic_window(0.5, 0.0, CFG), CFG)
    score, admissible = evaluate(cands, np.array([3.0, 0.0]), pts, CFG)
    assert np.isfinite(score[admissible]).all()
    assert np.isneginf(score[~admissible]).all()


def cylinder(cx, cy, r, n=80):
    a = np.linspace(0, 2 * np.pi, n, endpoint=False)
    return np.column_stack([cx + r * np.cos(a), cy + r * np.sin(a)])


@pytest.mark.parametrize('plant_gain', [1.0, 0.63])
def test_does_not_freeze_beside_an_obstacle(plant_gain):
    # Gazebo smoke test, world_1 path1: a cylinder 50 degrees to the left,
    # its surface 0.30 m away, at robot_radius + safety_margin, and the
    # goal 1.5 m straight ahead. Every forward arc closes in, so only the
    # stuck escape gets the robot moving. Simulated for 10 s (15 s for the
    # slipping robot) with the robot turning at plant_gain times the
    # command and DWA predicting the same gain, it must reach the goal
    # without entering robot_radius.
    cfg = DWAConfig(yaw_rate_gain=plant_gain)
    b = np.deg2rad(50.0)
    obs = cylinder(0.65 * np.cos(b), 0.65 * np.sin(b), 0.35)    # world
    goal = np.array([1.5, 0.0])
    x = y = th = v = w = 0.0
    esc = 0
    for _ in range(100 if plant_gain == 1.0 else 150):
        c, s_ = np.cos(th), np.sin(th)
        rel = obs - [x, y]
        pts = np.column_stack([c * rel[:, 0] + s_ * rel[:, 1],
                               -s_ * rel[:, 0] + c * rel[:, 1]])
        assert np.hypot(pts[:, 0], pts[:, 1]).min() >= CFG.robot_radius - 1e-3
        g = goal - [x, y]
        if np.hypot(*g) <= 0.3:
            break
        res = dwa_step(v, w, (c * g[0] + s_ * g[1], -s_ * g[0] + c * g[1]),
                       pts, cfg, esc)
        v, w, esc = res.v, res.w, res.escape
        x += v * np.cos(th) * cfg.dt
        y += v * np.sin(th) * cfg.dt
        th += plant_gain * w * cfg.dt
    assert np.hypot(*(goal - [x, y])) <= 0.3


def test_slow_tight_arc_cannot_creep_closer():
    # inside the margin with an obstacle ahead-left: a crawl that brings
    # the pose after one period less than 1 mm closer is not admissible
    pts = cylinder(0.1, 0.4, 0.16)
    d_now = np.hypot(pts[:, 0], pts[:, 1]).min()
    assert d_now < CFG.robot_radius + CFG.safety_margin
    cands = np.array([[0.016, 0.3], [0.0, 0.3]])
    _, admissible = evaluate(cands, np.array([0.0, 3.0]), pts, CFG)
    assert admissible.tolist() == [False, True]


def test_yaw_rate_gain_scales_the_predicted_turn():
    cfg = DWAConfig(yaw_rate_gain=0.5)
    cands = np.array([[0.5, 1.0], [0.0, 1.0]])
    end = rollout(cands, cfg)[:, -1, :]
    assert end[0, 2] == pytest.approx(0.5 * cfg.horizon)
    assert end[1, 2] == pytest.approx(0.5 * cfg.horizon)
    # the commanded (0.5, 1.0) arc with gain 0.5 is the (0.5, 0.5) arc
    assert arc_path(cands[:1], cfg) == pytest.approx(
        arc_path(np.array([[0.5, 0.5]]), CFG))
    # the window stays in commanded units
    assert dynamic_window(0.0, 0.0, cfg) == dynamic_window(0.0, 0.0, CFG)


def blocked_ahead():
    """Wall 0.29 m ahead, inside the margin, nearest point ahead-left."""
    return np.vstack([wall(0.30, -1.0, 1.0), [[0.27, 0.05]]])


def test_stuck_escape_turns_away_from_the_nearest_obstacle():
    res = dwa_step(0.0, 0.0, (3.0, 0.0), blocked_ahead(), CFG)
    assert res.v == 0.0
    assert res.w == pytest.approx(-CFG.ang_acc * CFG.dt)   # right
    assert res.escape == -1


def test_stuck_escape_fires_on_a_slow_creep():
    res = dwa_step(0.02, 0.0, (3.0, 0.0), blocked_ahead(), CFG)
    assert res.escape == -1 and res.v == 0.0


def test_stuck_escape_holds_its_direction():
    # once turning left, it keeps turning left and speeds the turn up,
    # although the nearest obstacle is now on the left
    res = dwa_step(0.0, 0.2, (3.0, 0.0), blocked_ahead(), CFG, escape=1)
    assert res.escape == 1
    assert res.w == pytest.approx(0.2 + CFG.ang_acc * CFG.dt)


def test_stuck_escape_ends_when_driving_wins():
    res = dwa_step(0.0, 0.0, (3.0, 0.0), np.zeros((0, 2)), CFG, escape=1)
    assert res.escape == 0 and res.v > CFG.stuck_speed


def test_no_escape_far_from_obstacles():
    # at rest, goal behind, walls 1.5 m away: turn towards the goal
    pts = np.vstack([wall(1.5, -2.0, 2.0), wall(-1.5, -2.0, 2.0)])
    res = dwa_step(0.0, 0.0, (-2.0, -0.5), pts, CFG)
    assert res.escape == 0
    assert res.w < 0.0
