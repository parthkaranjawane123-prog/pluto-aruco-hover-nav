import asyncio
import math
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'monitoring/gcs/backend'))
from app.ros.simulator import Sim
from app.services.gazebo_cfg import runner_args
from app.services.mission_cfg import BUILTIN, closed_circle


def mission(kind='circle', n=4, **overrides):
    return dict(BUILTIN, kind=kind, drones=n, **overrides)


def running_sim(m):
    sim = Sim()
    assert sim.start(m)[0]
    for _ in range(6000):
        sim.step(.025)
        if sim.state == 'running':
            return sim
    pytest.fail('The formation did not settle')


@pytest.mark.parametrize('n', [1, 4, 10])
@pytest.mark.parametrize('speed,period', [(.08, 6), (.3, 7), (1., 2.)])
def test_circle_is_one_time_shifted_3d_path(n, speed, period):
    sim = running_sim(mission(n=n, speed_mps=speed, period_s=period))
    drones = [sim.drones[i] for i in sim.active]
    first = drones[0]
    for drone in drones:
        delay = (drone.slot - first.slot) * sim.mission['radius_m'] / speed
        for t in [0., .75, 5., 21., 63.]:
            expected = (*sim.slot_xy(first, t + delay), sim.wave_z(first, t + delay))
            actual = (*sim.slot_xy(drone, t), sim.wave_z(drone, t))
            assert actual == pytest.approx(expected, abs=1e-10)
    for _ in range(1200):
        sim.step(.025)
        for drone in drones:
            t = sim.t - sim.wave_t0
            assert (drone.x, drone.y, drone.z) == pytest.approx(
                (*sim.slot_xy(drone, t), sim.wave_z(drone, t)), abs=1e-4)


def test_line_has_fixed_slots_and_time_delayed_vertical_wave():
    sim = running_sim(mission('line', spacing_m=.3))
    drones = [sim.drones[i] for i in sim.active]
    for k, drone in enumerate(drones):
        assert sim.slot_xy(drone) == pytest.approx(((k - 1.5) * .3, 0.))
        for t in [1., 7., 25.]:
            assert sim.wave_z(drone, t) == pytest.approx(sim.wave_z(drones[0], t - k * 6. / 4))
    for _ in range(1000):
        sim.step(.025)
        for drone in drones:
            assert (drone.x, drone.y) == pytest.approx(drone.slot, abs=1e-4)


def test_hover_resume_preserves_phase_and_landing_completes():
    sim = running_sim(mission())
    sim.step(1.)
    assert sim.handle({'action': 'hover'})[0]
    positions = [(d.x, d.y, d.z) for d in sim.drones.values()]
    for _ in range(200):
        sim.step(.025)
    assert positions == [(d.x, d.y, d.z) for d in sim.drones.values()]
    phase = sim.paused['t'] - sim.wave_t0
    assert sim.handle({'action': 'resume'})[0]
    assert sim.t - sim.wave_t0 == pytest.approx(phase)
    assert sim.handle({'action': 'land'})[0]
    for _ in range(200):
        sim.step(.025)
    assert sim.state == 'complete'
    assert all(not d.armed and d.z == 0 for d in sim.drones.values())


@pytest.mark.parametrize('kind', ['line', 'circle'])
@pytest.mark.parametrize('guard', [True, False])
def test_gazebo_uses_current_settings_and_arena(kind, guard):
    args = runner_args(mission(kind, sep_guard=guard, period_s=7.3, speed_mps=.17))
    flags = dict(zip(args[:-1:2], args[1:-1:2]))
    assert flags['--formation'] == kind
    assert float(flags['--freq']) == pytest.approx(1 / closed_circle(mission(kind, period_s=7.3, speed_mps=.17))['period_s'])
    assert float(flags['--speed']) == .17
    assert flags['--sep-guard'] == ('on' if guard else 'off')
    assert float(flags['--sep-floor']) == .15
    assert float(flags['--cam-x-lim']) == pytest.approx(.6)
    assert float(flags['--cam-y-lim']) == pytest.approx(.6)
    assert flags['--sep-zlim'] == '0.25,1.5'
    assert ('--radius' in flags) == (kind == 'circle')
    assert ('--spacing' in flags) == (kind == 'line')


def test_gazebo_switch_does_not_enable_guard_on_live(monkeypatch, tmp_path):
    from app.services import elq
    captured = []
    class FakeProc:
        def __init__(self, *args, **kw):
            captured.extend(kw['cmd'])
        async def start(self):
            pass
    monkeypatch.setattr(elq, 'Proc', FakeProc)
    monkeypatch.setattr(elq, 'swarm_running', lambda: False)
    monkeypatch.setattr(elq, 'links_running', lambda: ['drone1'])
    monkeypatch.setattr(elq, '_logdir', lambda: tmp_path)
    monkeypatch.setattr(elq, 'ecfg', lambda: {})
    monkeypatch.setattr(elq, 'SWARM', {})
    m = mission(n=1, sep_guard=True, radius_m=.505)
    asyncio.run(elq.start_mission(m, ['drone1']))
    radius = float(captured[captured.index('--radius') + 1])
    freq = float(captured[captured.index('--freq') + 1])
    speed = float(captured[captured.index('--speed') + 1])
    crests = 2 * math.pi * radius * freq / speed
    assert radius == .505
    assert crests == pytest.approx(round(crests), abs=1e-12)
    assert captured[captured.index('--sep-guard') + 1] == 'off'


def test_gazebo_launch_selects_model_and_limits_cpu_contention(monkeypatch):
    from app.services import procs
    async def noop(*args, **kw):
        pass
    launch = procs.GazeboLaunch()
    monkeypatch.setattr(launch, 'stop', noop)
    monkeypatch.setattr(launch, 'start', noop)
    monkeypatch.setattr(procs, 'ports_in_use', lambda *args: [])
    asyncio.run(launch.launch(4, .5))
    assert launch.cmd[:3] == ['nice', '-n', '0']
    assert 'camera_model:=synthetic' in launch.cmd
    assert 'drones:=4' in launch.cmd
    assert launch.extra_env['PLUTO_GCS_SIM'] == 'sim2real'
    assert launch.extra_env['OPENBLAS_NUM_THREADS'] == '1'
    assert launch.extra_env['IGN_IP'] == '127.0.0.1'


@pytest.mark.parametrize('speed,period', [(.08, 6), (.3, 7), (1., 2.)])
def test_circle_retraces_the_same_closed_path_across_laps(speed, period):
    sim = running_sim(mission(speed_mps=speed, period_s=period))
    lap = 2 * math.pi * sim.mission['radius_m'] / speed
    for d in sim.drones.values():
        if d.id not in sim.active:
            continue
        for t in [0., .75, 5., 21.]:
            for laps in [1, 2, 5]:
                assert (*sim.slot_xy(d, t), sim.wave_z(d, t)) == pytest.approx(
                    (*sim.slot_xy(d, t + laps * lap), sim.wave_z(d, t + laps * lap)), abs=1e-10)
