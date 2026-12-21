import ctypes
import math
import os
import struct
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'swarm'))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'control'))
sys.path.insert(0, os.path.join(HERE, '..', 'elq'))
import elq_mission as mission
import elq_msp as proto
from swarm_sim import ElqDrone

LIB0 = os.path.join(HERE, '..', 'elq', 'build', 'libelq_0.so')


def fresh(i=0, params=None):
    d = ElqDrone(i, {})
    if params:
        d.set_params(params)
    return d


def test_mission_parity_c_vs_python():
    lib = ctypes.CDLL(LIB0)
    lib.elq_test_mis_eval.argtypes = [ctypes.c_float] + [ctypes.POINTER(ctypes.c_float)] * 3
    lib.elq_test_mis_t_end.restype = ctypes.c_float
    lib.sim_param_set.argtypes = [ctypes.c_int, ctypes.c_float]
    for mis in (mission.circle(4)[1], mission.circle(3, radius=0.45, laps=1.5, direction=-1)[2], mission.line(4, lat_amp=0.05)[3]):
        lib.sim_init()
        for k, v in mis.items():
            assert lib.sim_param_set(proto.PIDX[k], float(v)) == 0, k
        T = lib.elq_test_mis_t_end()
        assert abs(T - mission.t_end(mis)) < 1e-3
        p, v, a = (ctypes.c_float * 3)(), (ctypes.c_float * 3)(), (ctypes.c_float * 3)()
        for tau in np.linspace(-1, T + 1, 400):
            lib.elq_test_mis_eval(float(tau), p, v, a)
            P, V, A = mission.evaluate(mis, float(tau))
            assert np.allclose(list(p), P, atol=2e-4) and np.allclose(list(v), V, atol=2e-4) and np.allclose(list(a), A, atol=2e-3)


def test_mission_derivatives_consistent():
    for mis in (mission.circle(4)[0], mission.line(4, lat_amp=0.05)[1]):
        T = mission.t_end(mis)
        dt = 1e-3
        for tau in np.linspace(0.01, T - 0.01, 200):
            p1, v1, a1 = mission.evaluate(mis, tau)
            p2, v2, _ = mission.evaluate(mis, tau + dt)
            assert np.allclose((p2 - p1) / dt, v1, atol=2e-3)
            assert np.allclose((v2 - v1) / dt, a1, atol=2e-2)


def _feed(d, t_us, n, pose=None, delay_us=0, frames=None):
    for k in range(n):
        t = t_us + k * 4000
        d.update(t, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0.0, 0, 0, 0, 1)
        if frames:
            for (t_deliver, fr) in list(frames):
                if t_deliver <= t:
                    d.msp_in(proto.MSP_ELQ_POSE, fr, t_deliver)
                    frames.remove((t_deliver, fr))
    return t_us + n * 4000


def test_delayed_fusion_is_exact():
    out = []
    for delay in (0, 150000):
        d = fresh(0 if delay == 0 else 1, {'kf_use_baro': 0, 'kf_use_tof': 0})
        frames = []
        host0 = 5_000_000
        t = 1_000_000
        for k in range(150):
            tc = host0 + k * 20000
            x = 0.15 if k == 100 else 0.10
            fr = proto.pose_frame(k, x, 0.0, 0.5, 0.0, tc, tc, host_off=None)
            fc_tc = t + k * 20000
            frames.append((fc_tc + delay, fr))
        t = _feed(d, t, 900, frames=frames)
        out.append(d.debug())
    a, b = out
    for k in ('ex', 'ey', 'ez', 'vx', 'bx'):
        assert abs(a[k] - b[k]) < 2e-3, (k, a[k], b[k])


def test_delayed_vs_fresh_with_two_way_offset():
    res = []
    delay = 150000
    t0, host0 = 1_000_000, 9_000_000
    off = (t0 - host0) & 0xffffffff
    t_eval = t0 + 125 * 20000 + delay + 14000
    for i, dl in enumerate((0, delay)):
        d = fresh(2 + i, {'kf_use_baro': 0, 'kf_use_tof': 0})
        frames = []
        for k in range(126):
            tc_host = host0 + k * 20000
            x = 0.10 + (0.04 if k >= 120 else 0.0)
            fr = proto.pose_frame(k, x, 0.0, 0.5, 0.0, tc_host, tc_host + dl, host_off=off)
            frames.append((t0 + k * 20000 + dl, fr))
        _feed(d, t0, (t_eval - t0) // 4000, frames=frames)
        res.append(d.debug())
    assert res[0]['poses'] == res[1]['poses'] == 126
    for k in ('ex', 'vx', 'bx', 'ez'):
        assert abs(res[0][k] - res[1][k]) < 5e-4, (k, res[0][k], res[1][k])
    assert res[1]['ex'] > 0.11


def test_param_crc_matches_python():
    d = fresh(4)
    vals = [d.lib.sim_param_get(i) for i in range(len(proto.PARAMS))]
    d.lib.sim_param_crc.restype = ctypes.c_uint
    assert proto.param_crc(vals) == d.lib.sim_param_crc()


def test_setpar_ranges_and_all_or_nothing():
    d = fresh(5)
    before = d.lib.sim_param_get(proto.PIDX['xy_u_lim'])
    bad = proto.setpar_frames({'xy_u_lim': 150.0, 'kf_gate': 99.0})[0]
    assert d.msp_in(proto.MSP_ELQ_SETPAR, bad, 0) == -1
    assert d.lib.sim_param_get(proto.PIDX['xy_u_lim']) == before
    good = proto.setpar_frames({'xy_u_lim': 150.0})[0]
    assert d.msp_in(proto.MSP_ELQ_SETPAR, good, 0) == 0
    assert d.lib.sim_param_get(proto.PIDX['xy_u_lim']) == pytest.approx(150.0)


def test_status_layout_roundtrip():
    d = fresh(0)
    st = d.status()
    assert st is not None and st['layout'] == 1 and st['state'] == 'OFF'
    assert len(proto.pose_frame(1, 0.1, -0.2, 0.9, 0.3, 1, 2, host_off=5)) == 30
    assert len(proto.pose_frame(1, 0.1, -0.2, 0.9, 0.3, 1, 2, host_off=5, sp=((0, 0, 1), (0, 0, 0)))) == 42


def test_not_enabled_passes_host_sticks():
    d = fresh(1)
    d.host_rc[0], d.host_rc[1], d.host_rc[2], d.host_rc[3] = 1400, 1600, 1300, 1550
    o = d.update(1000, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1)
    assert o[0] == 0 and o[1:5] == [1400, 1600, 1300, 1550]


def test_msp_parser():
    p = proto.MspParser()
    pl = bytes(range(10))
    n = len(pl)
    c = n ^ 227
    for b in pl:
        c ^= b
    frame = b'$M>' + bytes([n, 227]) + pl + bytes([c])
    out = p.feed(b'xx' + frame[:7]) + p.feed(frame[7:] + b'$M!' + bytes([0, 229, 229]))
    assert out == [(227, pl), (229, None)]


def test_handled_on_ground_without_poses_stays_bounded():
    d = fresh(4, {})
    t0, host0 = 1_000_000, 9_000_000
    off = (t0 - host0) & 0xffffffff
    t = t0
    for k in range(100):
        tc = host0 + k * 20000
        d.msp_in(proto.MSP_ELQ_POSE, proto.pose_frame(k, 0.40, -0.06, 0.0, 0.0, tc, tc, host_off=off), t0 + k * 20000 + 1000)
        for j in range(5):
            d.update(t, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1); t += 4000
    for j in range(2500):
        d.update(t, math.radians(15), math.radians(-10), j * 0.002, 0.5, 0, 0, 0, 0, 0, 0, 1); t += 4000
    dbg = d.debug()
    assert abs(dbg['ex'] - 0.40) < 0.05 and abs(dbg['vx']) < 1e-3, dbg
    host1 = host0 + (t - t0)
    for k in range(10):
        tc = host1 + k * 20000
        d.msp_in(proto.MSP_ELQ_POSE, proto.pose_frame(200 + k, 0.02, -0.15, 0.0, 0.0, tc, tc, host_off=off), t + 1000)
        for j in range(5):
            d.update(t, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1); t += 4000
    dbg = d.debug()
    assert abs(dbg['ex'] - 0.02) < 0.01 and abs(dbg['ey'] + 0.15) < 0.01 and abs(dbg['vx']) < 0.05 and abs(dbg['vy']) < 0.05, dbg


def _flown_params():
    import yaml
    p = yaml.safe_load(open(os.path.join(HERE, '..', '..', 'config', 'params', 'params_d3_final.yaml')))
    return {k: v for k, v in p.items() if k in proto.PIDX}


YAW_DIST = ((22.0, 'yaw_rate', 1, 1.25), (30.0, 'yaw', 1, 60.0))


def test_yaw_compensation_with_constant_camera_heading():
    from swarm_sim import run
    base = dict(n=2, formation='circle', seed=1, cam_yaw='const', events=YAW_DIST)
    fixed = run(dict(base, params={**_flown_params(), 'yaw_k': 0.0, 'yaw_est': 0.0}))
    assert fixed['n_fail'] == 0, fixed['drones']
    assert fixed['drones'][1]['max_xy'] < 0.15 and fixed['rms_xy'] < 0.07, fixed['drones']
    old = run(dict(base, params=_flown_params()))
    assert old['drones'][1]['fail'], old['drones']


def test_yaw_compensation_with_camera_heading():
    from swarm_sim import run
    r = run(dict(n=2, formation='line', seed=2, cam_yaw='true', events=YAW_DIST, params=_flown_params()))
    assert r['n_fail'] == 0 and r['drones'][1]['max_xy'] < 0.15, r['drones']
