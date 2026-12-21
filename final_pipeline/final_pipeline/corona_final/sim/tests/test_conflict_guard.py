import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'swarm'))
from conflict_guard import ConflictGuard, GuardConfig

DT = 1.0 / 40.0
HARD_MIN = 0.15


def test_config_validation_and_slew_default():
    with pytest.raises(ValueError):
        GuardConfig(conflict_distance=0.3, clear_distance=0.25).validate()
    with pytest.raises(ValueError):
        GuardConfig(stop_distance=0.35).validate()
    cfg = GuardConfig.from_dict({'enabled': True, 'resolve_timeout_s': 4}, a_max=0.10, v_max=0.08)
    assert cfg.resolve_timeout_s == 4.0 and cfg.a_max == 0.10 and cfg.rate_slew is None
    with pytest.raises(ValueError):
        GuardConfig(hard_min_distance=0.15, margin=0.08).validate()


def test_far_apart_full_speed():
    g = ConflictGuard(2, GuardConfig())
    for k in range(10):
        out = g.step(k * DT, [[0, 0, 1], [1, 0, 1]], [[0.08, 0, 0], [-0.08, 0, 0]])
    assert np.all(out.rates == 1.0) and not out.conflicts and not out.land


def test_only_the_drone_closing_in_slows():
    g = ConflictGuard(2, GuardConfig(rate_slew=100.0))
    out = None
    for k in range(5):
        out = g.step(k * DT, [[0, 0, 1], [0.25, 0, 1]], [[-0.08, 0, 0], [-0.08, 0, 0]])
    assert (0, 1) in out.conflicts
    assert out.rates[0] == 1.0
    cfg = GuardConfig()
    curve = cfg.allowed_closing_speed(0.25, 1) / 0.08
    assert out.rates[1] == pytest.approx(min((0.25 - 0.20) / (0.35 - 0.20), curve))


def test_rate_change_is_slew_limited():
    cfg = GuardConfig(rate_slew=1.25)
    g = ConflictGuard(2, cfg)
    prev = np.ones(2)
    for k in range(40):
        out = g.step(k * DT, [[0, 0, 1], [0.21, 0, 1]], [[0.08, 0, 0], [-0.08, 0, 0]])
        assert np.all(np.abs(out.rates - prev) <= cfg.rate_slew * DT + 1e-12)
        prev = out.rates
    assert np.all(out.rates < 0.2)


def test_hysteresis():
    g = ConflictGuard(2, GuardConfig())
    v = [[0, 0, 0], [0, 0, 0]]
    assert (0, 1) in g.step(0.0, [[0, 0, 1], [0.29, 0, 1]], v).conflicts
    assert (0, 1) in g.step(DT, [[0, 0, 1], [0.33, 0, 1]], v).conflicts
    out = g.step(2 * DT, [[0, 0, 1], [0.36, 0, 1]], v)
    assert not out.conflicts and any('resolved' in e for e in out.events)
    assert not g.step(3 * DT, [[0, 0, 1], [0.33, 0, 1]], v).conflicts


def test_timeout_lands_the_drone_closing_in():
    g = ConflictGuard(3, GuardConfig(resolve_timeout_s=5.0, step_aside=False))
    landed, t = [], 0.0
    pos = np.array([[0, 0, 1], [0.28, 0, 1], [3, 3, 1]], float)
    while t < 9.0:
        out = g.step(t, pos, np.zeros((3, 3)), meas_vel=[[0, 0, 0], [-0.02, 0, 0], [0, 0, 0]])
        landed += [(t, k) for k in out.land]
        t += DT
    assert len(landed) == 1 and landed[0][1] == 1 and 8.0 <= landed[0][0] < 8.0 + 3 * DT
    assert out.rates[1] == 0.0


def test_tie_lands_higher_index_and_only_once():
    g = ConflictGuard(2, GuardConfig(resolve_timeout_s=1.0))
    lands = []
    for k in range(400):
        lands += g.step(k * DT, [[0, 0, 1], [0.25, 0, 1]], np.zeros((2, 3))).land
    assert lands == [1]


def test_inactive_or_nan_drones_are_ignored():
    g = ConflictGuard(3, GuardConfig(resolve_timeout_s=0.5))
    pos = [[0, 0, 1], [0.1, 0, 1], [np.nan, np.nan, np.nan]]
    for k in range(100):
        out = g.step(k * DT, pos, np.zeros((3, 3)), active=[True, False, True])
    assert not out.conflicts and not out.land and np.all(out.rates == 1.0)


def fly(starts, goals, v=0.08, T=60.0, cfg=None, lag_s=0.3, delay_s=0.1, noise=0.003, seed=0, drift=None,
        lookahead=True):
    rng = np.random.default_rng(seed)
    starts, goals = np.asarray(starts, float), np.asarray(goals, float)
    n = len(starts)
    L = np.linalg.norm(goals - starts, axis=1)
    u = (goals - starts) / L[:, None]
    cfg = cfg or GuardConfig.from_dict({'xy_limits': [-5, 5, -5, 5]}, a_max=0.10, v_max=v)
    g = ConflictGuard(n, cfg)
    s = np.zeros(n)
    x = starts.copy()
    landed, dmin, t, land_sp = {}, np.inf, 0.0, {}
    queue = [starts.copy()] * max(1, int(round(delay_s / DT)))
    while t < T:
        moving = s < L
        plan_vel = np.where(moving[:, None], v * u, 0.0)
        meas = x + rng.normal(0, noise, x.shape)
        active = np.array([k not in landed or x[k, 2] > 0.05 for k in range(n)])
        la = dict(tau=s, tau_speed=np.full(n, v),
                  path_fn=lambda i, q: starts[i] + np.clip(q, 0.0, L[i])[:, None] * u[i]) if lookahead else {}
        out = g.step(t, meas, plan_vel, active=active, at_start=s <= 1e-9, finished=s >= L - 1e-9, **la)
        for k in out.land:
            landed[k] = t
        s = np.clip(s + out.rates * v * DT, 0.0, L)
        sp = starts + s[:, None] * u
        if out.offset is not None:
            sp = sp + out.offset
        for k in landed:
            land_sp.setdefault(k, x[k].copy())
            land_sp[k][2] = max(0.0, land_sp[k][2] - 0.15 * DT)
            sp[k] = land_sp[k]
        queue.append(sp.copy())
        x = x + (queue.pop(0) - x) * (DT / lag_s)
        if drift is not None:
            x = x + drift * DT
        flying = [k for k in range(n) if k not in landed or x[k, 2] > 0.05]
        for a in range(len(flying)):
            for b in range(a + 1, len(flying)):
                dmin = min(dmin, float(np.linalg.norm(x[flying[a]] - x[flying[b]])))
        t += DT
    fly.last_guard = g
    return dmin, landed, s / L


def test_offset_crossing_resolves_without_landing():
    dmin, landed, prog = fly([[-1.0, 0, 1], [0.3, -1.7, 1]], [[1.0, 0, 1], [0.3, 1.0, 1]], T=60)
    assert not landed
    assert dmin >= HARD_MIN
    assert np.all(prog == 1.0)


def test_symmetric_crossing_resolved_by_backing_up_without_landing():
    for v in (0.06, 0.08, 0.10, 0.15):
        dmin, landed, prog = fly([[-1.5, 0, 1], [0, -1.5, 1]], [[1.5, 0, 1], [0, 1.5, 1]], v=v, T=3.2 / v + 60)
        assert not landed, f'{v} m/s: {landed}'
        assert dmin >= HARD_MIN and np.all(prog == 1.0)


def test_symmetric_crossing_without_backing_ends_in_one_landing():
    cfg = GuardConfig.from_dict({'max_reconflicts': 1, 'step_aside': False}, a_max=0.10)
    dmin, landed, prog = fly([[-1.0, 0, 1], [0, -1.0, 1]], [[1.0, 0, 1], [0, 1.0, 1]], T=60, cfg=cfg, lookahead=False)
    assert len(landed) == 1 and dmin >= HARD_MIN
    assert prog[1 - next(iter(landed))] == 1.0


def test_head_on_ends_in_one_landing_and_never_closer_than_stop():
    cfg = GuardConfig.from_dict({'step_aside': False}, a_max=0.10)
    dmin, landed, _ = fly([[-1.0, 0, 1], [1.0, 0, 1]], [[1.0, 0, 1], [-1.0, 0, 1]], T=120, cfg=cfg)
    assert len(landed) == 1
    assert dmin >= HARD_MIN


def test_parallel_neighbours_never_trigger():
    dmin, landed, prog = fly([[-1.0, 0, 1], [-1.0, 0.4, 1]], [[1.0, 0, 1], [1.0, 0.4, 1]], T=40)
    assert not landed and dmin > 0.35 and np.all(prog == 1.0)


@pytest.mark.parametrize('seed', range(5))
def test_four_converging_drones_with_noise(seed):
    a = np.deg2rad([0, 90, 180, 270]) + seed * 0.1
    starts = np.c_[np.cos(a), np.sin(a), np.ones(4)]
    goals = -starts.copy()
    goals[:, 2] = 1.0
    dmin, landed, prog = fly(starts, goals, T=120, noise=0.005, seed=seed)
    assert dmin >= HARD_MIN
    for k in range(4):
        assert k in landed or prog[k] == 1.0


@pytest.mark.parametrize('v', [0.06, 0.08, 0.10, 0.15])
@pytest.mark.parametrize('kind', ['head_on', 'crossing', 'converging4'])
def test_hard_floor_15cm_at_every_speed(v, kind):
    if kind == 'head_on':
        starts, goals = [[-1.5, 0, 1], [1.5, 0, 1]], [[1.5, 0, 1], [-1.5, 0, 1]]
    elif kind == 'crossing':
        starts, goals = [[-1.5, 0, 1], [0, -1.5, 1]], [[1.5, 0, 1], [0, 1.5, 1]]
    else:
        a = np.deg2rad([0, 90, 180, 270])
        starts = np.c_[1.5 * np.cos(a), 1.5 * np.sin(a), np.ones(4)]
        goals = np.c_[-starts[:, :2], np.ones(4)]
    dmin, landed, prog = fly(starts, goals, v=v, T=3.2 / v + 150, noise=0.005, seed=3)
    assert dmin >= HARD_MIN, f'{kind} at {v} m/s came to {dmin:.3f} m'
    for k in range(len(prog)):
        assert k in landed or prog[k] == 1.0


def test_emergency_stop_when_pushed_inside_the_margin():
    g = ConflictGuard(2, GuardConfig())
    out = g.step(0.0, [[0, 0, 1], [0.17, 0, 1]], [[0.0, 0, 0], [-0.05, 0, 0]])
    assert out.rates[1] == 0.0 and any('EMERGENCY' in e for e in out.events)


def test_separating_pair_gets_more_time_but_not_forever():
    g = ConflictGuard(2, GuardConfig(resolve_timeout_s=5.0, step_aside=False))
    lands, t, d = [], 0.0, 0.20
    while t < 12.0:
        lands += [(t, k) for k in g.step(t, [[0, 0, 1], [d, 0, 1]], np.zeros((2, 3))).land]
        d += 0.012 * DT
        t += DT
    assert len(lands) == 1 and lands[0][0] == pytest.approx(10.0, abs=0.05)


def test_separating_pair_that_clears_never_lands():
    g = ConflictGuard(2, GuardConfig(resolve_timeout_s=5.0))
    lands, t, d = [], 0.0, 0.29
    while t < 9.0:
        lands += g.step(t, [[0, 0, 1], [d, 0, 1]], np.zeros((2, 3))).land
        if t > 4.0:
            d += 0.02 * DT
        t += DT
    assert not lands


def test_stale_pose_holds_both_and_pauses_the_timer():
    g = ConflictGuard(2, GuardConfig(resolve_timeout_s=2.0, max_reconflicts=1, step_aside=False))
    pos, pv = [[0, 0, 1], [0.27, 0, 1]], [[0.05, 0, 0], [-0.05, 0, 0]]
    lands, t = [], 0.0
    while t < 1.0:
        lands += g.step(t, pos, pv).land
        t += DT
    while t < 5.0:
        out = g.step(t, pos, pv, stale=[False, True])
        lands += out.land
        assert np.all(out.rates <= np.maximum(0.0, 1.0)) and not out.land
        t += DT
    assert out.rates[0] == 0.0 and out.rates[1] == 0.0 and not lands
    while t < 6.5:
        lands += g.step(t, pos, pv).land
        t += DT
    assert len(lands) == 1


def test_backing_up_stops_before_a_drone_behind():
    g = ConflictGuard(3, GuardConfig(back_after_s=0.5, resolve_timeout_s=30.0))
    pos = np.array([[0.0, 0, 1], [0.24, 0, 1], [0.50, 0, 1]])
    pv = np.array([[0.05, 0, 0], [-0.05, 0, 0], [-0.05, 0, 0]])
    t, minrate, failed = 0.0, 1.0, False
    while t < 6.0:
        out = g.step(t, pos, pv)
        pos[1, 0] -= min(0.0, out.rates[1]) * 0.05 * DT
        minrate = min(minrate, out.rates[1])
        failed |= any('FAILED' in e for e in out.events)
        assert np.linalg.norm(pos[2] - pos[1]) >= HARD_MIN
        t += DT
    assert minrate < 0 and failed


def test_reconflicts_ban_backing():
    g = ConflictGuard(2, GuardConfig(max_reconflicts=3, reconflict_window_s=30.0))
    v = np.zeros((2, 3))
    ev = []
    for k in range(3):
        ev += g.step(3.0 * k, [[0, 0, 1], [0.25, 0, 1]], v).events
        ev += g.step(3.0 * k + 1.0, [[0, 0, 1], [0.40, 0, 1]], v).events
    assert (0, 1) in g.no_yield and any('no more backing' in e for e in ev)


def test_priority_option_validated():
    with pytest.raises(ValueError):
        GuardConfig(priority='fifo').validate()
    assert GuardConfig.from_dict({'priority': 'index'}).priority == 'index'


def test_head_on_on_the_same_path_never_deadlocks():
    for seed in range(5):
        a = np.deg2rad([0, 90, 180, 270]) + seed * 0.1
        st = np.c_[np.cos(a), np.sin(a), np.ones(4)]
        go = -st.copy()
        go[:, 2] = 1.0
        dmin, landed, prog = fly(st, go, T=150, noise=0.005, seed=seed)
        assert dmin >= HARD_MIN
        assert all(k in landed or prog[k] == 1.0 for k in range(4)), (seed, landed, prog)


def test_troublemaker_lands_not_its_victims():
    g = ConflictGuard(3, GuardConfig(resolve_timeout_s=2.0, max_reconflicts=1, land_choice='troublemaker'))
    t = 0.0
    pv1 = [[0.05, 0, 0], [-0.05, 0, 0], [0, 0, 0]]
    while t < 3.0:
        d = 0.28 if t < 0.5 else 0.32
        g.step(t, [[0, 0, 1], [d, 0, 1], [3, 0, 1]], pv1)
        t += DT
    g.step(t, [[0, 0, 1], [0.40, 0, 1], [3, 0, 1]], pv1)
    lands = []
    pv2 = [[0.05, 0, 0], [0, 0, 0], [-0.05, 0, 0]]
    while t < 10.0:
        lands += g.step(t, [[0, 0, 1], [3, 0, 1], [0.25, 0, 1]], pv2,
                        meas_vel=[[0, 0, 0], [0, 0, 0], [-0.03, 0, 0]]).land
        t += DT
    assert lands == [0]


def test_pair_back_outside_conflict_distance_is_not_landed():
    g = ConflictGuard(2, GuardConfig(resolve_timeout_s=2.0, max_reconflicts=1))
    z = np.zeros((2, 3))
    lands, t = [], 0.0
    while t < 3.9:
        d = 0.28 if t < 1.0 else 0.32
        lands += g.step(t, [[0, 0, 1], [d, 0, 1]], z).land
        t += DT
    assert not lands


def test_faster_drone_lands():
    g = ConflictGuard(2, GuardConfig(resolve_timeout_s=2.0, max_reconflicts=1, step_aside=False))
    lands, t = [], 0.0
    while t < 4.0:
        lands += g.step(t, [[0, 0, 1], [0.25, 0, 1]], np.zeros((2, 3)),
                        meas_vel=[[0.06, 0, 0], [0.01, 0, 0]]).land
        t += DT
    assert lands == [0]


def test_lookahead_keeps_crossing_out_of_conflict():
    for v in (0.06, 0.10, 0.15):
        dmin, landed, prog = fly([[-1.5, 0, 1], [0, -1.5, 1]], [[1.5, 0, 1], [0, 1.5, 1]], v=v, T=3.2 / v + 60)
        assert not landed and np.all(prog == 1.0)
        assert dmin >= 0.25, f'{v} m/s: {dmin:.3f}'


def test_head_on_on_the_same_path_steps_aside_and_nobody_lands():
    for v in (0.06, 0.10, 0.15):
        dmin, landed, prog = fly([[-1.5, 0, 1], [1.5, 0, 1]], [[1.5, 0, 1], [-1.5, 0, 1]], v=v, T=3.2 / v + 60)
        assert not landed, f'{v}: {landed}'
        assert np.all(prog == 1.0) and dmin >= 0.30, f'{v}: {dmin:.3f}'
        assert np.allclose(fly.last_guard.off, 0.0)


def test_unresolved_conflict_steps_aside_instead_of_landing():
    g = ConflictGuard(2, GuardConfig(resolve_timeout_s=2.0, max_reconflicts=1))
    lands, ev, t = [], [], 0.0
    pts = np.array([[0, 0, 1], [0.25, 0, 1]], float)
    path = lambda i, q: np.repeat(pts[i][None], len(q), 0)
    while t < 6.0:
        out = g.step(t, pts + g.off, np.zeros((2, 3)),
                     tau=np.zeros(2), path_fn=path)
        lands += out.land
        ev += out.events
        t += DT
    assert not lands and any('STEPS ASIDE' in e for e in ev) and np.max(np.linalg.norm(out.offset, axis=1)) > 0.3
    assert np.allclose(out.offset[:, 2], 0.0)


def test_swarm_holds_while_a_conflict_is_solved():
    g = ConflictGuard(3, GuardConfig(resolve_timeout_s=30.0))
    pv = np.array([[0.05, 0, 0], [-0.05, 0, 0], [0.05, 0, 0]])
    t, ev = 0.0, []
    while t < 2.0:
        out = g.step(t, [[0, 0, 1], [0.27, 0, 1], [3, 3, 1]], pv)
        ev += out.events
        t += DT
    assert out.rates[2] < 0.05 and any('SWARM HOLD' in e for e in ev)
    pv2 = np.array([[0.0, 0.05, 0], [0.0, -0.05, 0], [0.05, 0, 0]])
    while t < 6.0:
        out = g.step(t, [[0, 0, 1], [0.40, 0, 1], [3, 3, 1]], pv2)
        ev += out.events
        t += DT
    assert out.rates[2] > 0.9 and any('SWARM RESUMES' in e for e in ev)


def test_clock_sync_waits_for_the_slowest_drone():
    g = ConflictGuard(3, GuardConfig())
    pos = [[0, 0, 1], [2, 0, 1], [4, 0, 1]]
    pv = np.array([[0.05, 0, 0]] * 3)
    t = 0.0
    while t < 3.0:
        out = g.step(t, pos, pv, tau=np.array([20.0, 15.0, 20.0]))
        t += DT
    assert out.rates[1] > 0.95 and out.rates[0] < 0.05 and out.rates[2] < 0.05
    out = g.step(t, pos, pv, tau=np.array([20.0, 19.8, 20.0]))
    for _ in range(80):
        t += DT
        out = g.step(t, pos, pv, tau=np.array([20.0, 19.8, 20.0]))
    assert np.all(out.rates > 0.95)


def test_swarm_hold_re_arms_after_a_release():
    g = ConflictGuard(3, GuardConfig(resolve_timeout_s=1e9, max_hold_s=5.0, hold_release_s=1.0, max_reconflicts=1,
                                     step_aside=False))
    pv = np.array([[0.05, 0, 0], [-0.05, 0, 0], [0.05, 0, 0]])
    holds, t = [], 0.0
    while t < 14.0:
        out = g.step(t, [[0, 0, 1], [0.27, 0, 1], [3, 3, 1]], pv)
        holds.append(out.rates[2] < 0.05)
        t += DT
    holds = np.array(holds)
    assert holds[int(3 / DT)] and not holds[int(5.6 / DT)] and holds[int(8 / DT)]


def test_swarm_hold_does_not_spread_around_the_ring():
    g = ConflictGuard(4, GuardConfig(resolve_timeout_s=30.0, step_aside=False))
    pos = [[0.35, 0, 1], [0.35 * np.cos(0.8), 0.35 * np.sin(0.8), 1], [-0.35, 0, 1], [0, -0.35, 1]]
    pv = np.array([[0, 0.05, 0], [0, -0.05, 0], [0, -0.05, 0], [0.05, 0, 0]])
    t, ev = 0.0, []
    while t < 3.0:
        out = g.step(t, pos, pv)
        ev += out.events
        t += DT
    assert (0, 1) in out.conflicts
    assert out.rates[2] < 0.05 and out.rates[3] < 0.05
    assert not any('nobody else hold' in e for e in ev)


def test_hold_for_keeps_the_swarm_holding_until_the_drone_is_back_in_its_slot():
    g = ConflictGuard(2, GuardConfig())
    pos = [[0, 0, 1], [2, 0, 1]]
    pv = np.array([[0.05, 0, 0], [0.05, 0, 0]])
    t, prev = 0.0, np.ones(2)
    while t < 6.0:
        out = g.step(t, pos, pv, hold_for={0}, rate_cap=np.array([-0.4, 1.0]))
        assert np.all(np.abs(out.rates - prev) <= (0.10 / 0.05) * DT + 1e-9)
        prev = out.rates
        t += DT
    assert out.rates[1] < 0.05 and out.rates[0] == pytest.approx(-0.4) and g.holding
    for _ in range(int(3.0 / DT)):
        out = g.step(t, pos, pv)
        t += DT
    assert not g.holding and np.all(out.rates > 0.95)


def test_lookahead_predicts_held_drones_standing_still():
    g = ConflictGuard(4, GuardConfig(resolve_timeout_s=30.0, step_aside=False))
    paths = {0: lambda q: np.c_[0.0 * q, 0 * q, 1 + 0 * q], 1: lambda q: np.c_[0.27 + 0 * q, 0 * q, 1 + 0 * q],
             2: lambda q: np.c_[2.0 + 0.05 * q, 0 * q, 1 + 0 * q], 3: lambda q: np.c_[2.6 + 0 * q, 0 * q, 1 + 0 * q]}
    pv = np.array([[0.05, 0, 0], [-0.05, 0, 0], [0.05, 0, 0], [0, 0, 0]])
    tau = np.zeros(4)
    t = 0.0
    while t < 4.0:
        pos = [paths[i](np.array([tau[i]]))[0] for i in range(4)]
        out = g.step(t, pos, pv, tau=tau.copy(), path_fn=lambda i, q: paths[i](np.asarray(q, float)))
        tau = tau + np.maximum(out.rates, 0) * DT
        t += DT
    assert g.holding and 2 not in g.busy and (2, 3) not in g.la_order


def test_slew_a_max_brakes_faster_but_keeps_the_floor_curve():
    cfg = GuardConfig.from_dict({'slew_a_max': 0.12}, a_max=0.06)
    assert cfg.slew_a_max == 0.12 and cfg.a_max == 0.06
    assert cfg.allowed_closing_speed(0.30, 1) == GuardConfig(a_max=0.06).allowed_closing_speed(0.30, 1)
    g = ConflictGuard(2, cfg)
    pv = np.array([[0.15, 0, 0], [0.15, 0, 0]])
    tau = np.array([10.0, 12.0])
    out, prev, t = None, np.ones(2), 0.0
    for _ in range(int(2.0 / DT)):
        out = g.step(t, [[0, 0, 1], [3, 0, 1]], pv, tau=tau)
        assert out.rates[1] >= prev[1] - 0.12 / 0.15 * DT - 1e-9
        prev = out.rates
        t += DT
    assert out.rates[1] < 0.05
