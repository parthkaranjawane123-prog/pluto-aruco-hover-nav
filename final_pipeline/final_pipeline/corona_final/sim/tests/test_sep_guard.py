import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..', 'swarm'))
import elq_mission as M
import sep_guard as S

FLOOR = 0.15


def test_config_from_the_configuration():
    c = S.guard_config(FLOOR, 0.40)
    assert c.hard_min_distance == FLOOR
    assert FLOOR < FLOOR + c.margin <= c.stop_distance < c.conflict_distance < c.clear_distance < 0.40
    assert c.conflict_distance <= c.plan_distance and c.clock_sync and c.swarm_hold
    assert c.conflict_distance == pytest.approx(0.2875) and c.clear_distance == pytest.approx(0.3375)
    c2 = S.guard_config(0.25, 0.60)
    assert c2.hard_min_distance == 0.25 and c2.conflict_distance > c.conflict_distance


def test_config_tight_plan_still_valid():
    c = S.guard_config(FLOOR, FLOOR)
    c.validate()


def test_config_limits_passed_through():
    c = S.guard_config(FLOOR, 0.4, a_max=0.58, xy_box=(-0.6, 0.6, -0.6, 0.6), z_limits=(0.25, 1.5))
    assert c.a_max == 0.58 and c.xy_limits == (-0.6, 0.6, -0.6, 0.6) and c.z_limits == (0.25, 1.5)


def test_needs_a_floor():
    with pytest.raises(ValueError):
        S.guard_config(None, 0.4)


def _fly(enabled, stall=1, t0=15.0, form='circle', push=None):
    names = ['drone1', 'drone2', 'drone3', 'drone4']
    mis = (M.circle(4, radius=0.4, height=1.0, speed=0.10, laps=1, amp=0.12, freq=0.14, t_move=6) if form == 'circle'
           else M.line(4, spacing=0.4, psi=math.radians(90), height=1.0, duration=40, amp=0.12, freq=0.14, t_move=6))
    starts = [(-0.23, -0.23, 1.0), (0.23, -0.23, 1.0), (-0.23, 0.23, 1.0), (0.23, 0.23, 1.0)]
    mis, tsep, _, _ = M.assign_slots([mis], [s[:2] for s in starts], 0.25)
    cfg = S.guard_config(FLOOR, S.planned_closest(M, mis, tsep), a_max=0.576, xy_box=(-0.6, 0.6, -0.6, 0.6),
                         z_limits=(0.25, 1.5))
    F = S.StreamedFlight(names, mis, starts, 8.0, cfg, M.evaluate, M.t_end, enabled, log=lambda s: None)
    pos, vel, t, fly = np.array(starts, float), np.zeros((4, 3)), 0.0, np.ones(4, bool)
    while not F.finished() and t < 200:
        sps, _ = F.step(t, pos, vel, fly.copy(), np.zeros(4, bool))
        for i, sp in enumerate(sps):
            if not fly[i]:
                continue
            if sp is None:
                pos[i] = pos[i] + np.array([0, 0, -0.12]) * 0.05
                if pos[i][2] < 0.05:
                    fly[i], pos[i] = False, np.nan
                continue
            stuck = push is None and i == stall and t0 <= t < t0 + 8.0
            tgt = pos[i] if stuck else sp[0].copy()
            if push is not None and i == stall:
                tgt = tgt + np.asarray(push) * min(1.0, max(0.0, (t - t0) / 6.0))
            vel[i] = (tgt - pos[i]) / 0.4
            pos[i] = pos[i] + vel[i] * 0.05
        t += 0.05
    return F, t


@pytest.mark.parametrize('stall', [0, 1, 2, 3])
def test_stall_on_the_circle_no_landing_synchronised(stall):
    F, t = _fly(True, stall)
    assert F.min_d >= FLOOR
    assert not F.landing.any()
    assert F.finished() and np.ptp(F.u) < 1e-6


def test_without_the_guard_the_stall_collides():
    F, _ = _fly(False, 1)
    assert F.min_d < FLOOR


def test_line_wave_untouched():
    F, t = _fly(True, 1, form='line')
    assert not F.events and F.finished()


def test_pushed_off_its_path_no_deadlock_floor_held():
    F, t = _fly(True, stall=1, form='line', push=(0.0, -0.35, 0.0))
    assert F.min_d >= FLOOR and F.finished() and t < 200
    assert list(F.landing).count(True) == 1 and F.landing[1]


def test_no_fault_no_intervention():
    for form in ('line', 'circle'):
        F, _ = _fly(True, stall=9, form=form)
        assert not F.landing.any() and F.finished() and not F.evade.any()


def test_comm_loss_lands_only_that_drone_and_keeps_it_an_obstacle():
    msgs = []
    w = S.CommWatch(['d1', 'd2'], comm_timeout_s=1.0, lost_obstacle_s=15.0, log=msgs.append)
    st = {'d1': {'est': [0, 0, 1]}, 'd2': {'est': [1, 0, 1]}}
    assert w.update(0.0, st, {'d1', 'd2'}) == []
    for k in range(1, 12):
        st['d1'] = {'est': [0.01 * k, 0, 1]}
        lost = w.update(0.1 * k, st, {'d1', 'd2'})
    assert 'd2' in w.lost and 'd1' not in w.lost and any('COMM LOSS d2' in m for m in msgs)
    assert w.obstacle('d2', 1.2) == [1, 0, 1] and w.obstacle('d2', 20.0) is None


def test_every_option_the_guard_reads_is_defined():
    import argparse, re
    ap = argparse.ArgumentParser()
    ap.add_argument('--min-sep', type=float, default=0.5)
    ap.add_argument('--t-move', type=float, default=6.0)
    S.add_args(ap)
    a = ap.parse_args([])
    src = open(S.__file__).read()
    used = set(re.findall(r'\ba\.([a-z_]+)', src)) - {'cam_x_lim', 'cam_y_lim'}
    assert all(hasattr(a, k) for k in used), sorted(k for k in used if not hasattr(a, k))
