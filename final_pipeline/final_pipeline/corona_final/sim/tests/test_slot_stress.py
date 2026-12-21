import math
from pathlib import Path
import sys
import time
import numpy as np
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'swarm'))
import elq_mission as M


@pytest.mark.parametrize('n',[4,5,8,10])
def test_slot_planning_scales_without_sacrificing_separation(n):
    starts=[[.5*math.cos(2*math.pi*i/n),.5*math.sin(2*math.pi*i/n)] for i in range(n)]
    starts=starts[::-1]
    candidates=[M.circle(n,radius=.5,slot0=k*2*math.pi/n/24) for k in range(24)]
    before=time.perf_counter()
    missions,sep,margin,length=M.assign_slots(candidates,starts,.15)
    elapsed=time.perf_counter()-before
    assert elapsed<5
    assert sep>=.15 and margin>=-1e-9
    assert length<1e-8
    assert len({m['m_slot'] for m in missions})==n


def test_vectorized_separation_matches_existing_sampled_checks():
    rng=np.random.default_rng(71)
    for _ in range(30):
        start=rng.uniform(-1,1,(4,2));goal=rng.uniform(-1,1,(4,2))
        sep,margin=M.transit_separation(start,goal,.15)
        distances=[];margins=[]
        for i in range(4):
            for j in range(i+1,4):
                closest=min(np.linalg.norm((start+u*(goal-start))[i]-(start+u*(goal-start))[j])
                            for u in np.linspace(0,1,61))
                distances.append(closest)
                margins.append(closest-min(.15,np.linalg.norm(start[i]-start[j])))
        assert sep==pytest.approx(min(distances),abs=1e-12)
        assert margin==pytest.approx(min(margins),abs=1e-12)


def test_gcs_circle_followers_share_the_leaders_path(monkeypatch):
    import importlib.util
    from types import SimpleNamespace
    root=Path(__file__).resolve().parents[2]
    monkeypatch.setenv('ELQ_HOST',str(root/'swarm'))
    spec=importlib.util.spec_from_file_location('gcs_runner_test',root/'monitoring/gcs/backend/tools/elq_swarm_gcs.py')
    runner=importlib.util.module_from_spec(spec);spec.loader.exec_module(runner)
    a=SimpleNamespace(formation='circle',cx=0,cy=0,radius=.4,height=.8,speed=.08,laps=1,
                      amp=.1,freq=.125,slot0=0,t_move=6,min_sep=.15,cam_x_lim=.6,cam_y_lim=.6)
    missions,_,errors=runner.plan(a,['d1','d2','d3','d4'])
    assert not errors
    for i in range(4):
        delay=2*math.pi*i/4*a.radius/a.speed
        for t in np.linspace(.1,M.t_end(missions[0])-delay-.1,30):
            assert np.allclose(M.evaluate(missions[i],t)[0],M.evaluate(missions[0],t+delay)[0])


@pytest.mark.parametrize('direction',[1,-1])
def test_shared_default_circle_for_live_and_controller_sim(direction):
    mis=M.circle(4,radius=.4,speed=.08,freq=.125,direction=direction)
    for i in range(4):
        delay=direction*2*math.pi*i/4*.4/.08
        lo=max(0,-delay)+.1;hi=min(M.t_end(mis[0]),M.t_end(mis[0])-delay)-.1
        for t in np.linspace(lo,hi,30):
            assert np.allclose(M.evaluate(mis[i],t)[0],M.evaluate(mis[0],t+delay)[0])


def test_legacy_ros_circle_uses_shared_path():
    sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'sim/ros/pluto_swarm/scripts'))
    import oscillation_plan as O
    means=[[.4*math.cos(i*math.pi/2),.4*math.sin(i*math.pi/2),1.] for i in range(4)]
    s=dict(O.DEFAULTS,orbit_period_s=8.,frequency=.125,rate_hz=40.)
    plan=O.Oscillation(s,means,orbit=True)
    for i in range(4):
        delay=plan.angle0[i]/plan.omega
        for t in [10.,12.,14.]:
            plan.reset();a=plan.setpoints(t)[i]
            plan.reset();b=plan.setpoints(t+delay)[0]
            assert np.allclose(a,b,atol=.001)
