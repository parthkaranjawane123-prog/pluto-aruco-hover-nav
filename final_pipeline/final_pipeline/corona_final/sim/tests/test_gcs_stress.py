import asyncio
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import AsyncMock
import time

import pytest
from fastapi import HTTPException
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'monitoring/gcs/backend'))
from app.services import mission_cfg, elq
from app.api import routes
from app.services.state import FleetState


@pytest.mark.parametrize('field,value', [('radius_m',0),('radius_m',-.5),('amplitude_m',-.2),
    ('spacing_m',6),('speed_mps',0),('period_s',0),('height_m',float('nan')),('radius_m',float('inf'))])
def test_reject_malformed_mission(field,value):
    m=dict(mission_cfg.BUILTIN,kind='circle',drones=1)
    m[field]=value
    assert field in mission_cfg.validate(m,10)[1]


@pytest.fixture
def live(monkeypatch):
    st=FleetState('real',persist=False)
    monkeypatch.setattr(routes,'STATES',{'real':st})
    monkeypatch.setattr(elq,'enabled',lambda:True)
    monkeypatch.setattr(elq,'pick',lambda m,online: ['drone1'] if 'drone1' in online else (_ for _ in ()).throw(RuntimeError('offline')))
    start=AsyncMock(return_value={'argv':'fake-runner','log':'fake.log'})
    monkeypatch.setattr(elq,'start_mission',start)
    d=st.drones[1];d.link='ok';d.battery_v=4.;d.battery_t=time.time()
    return st,d,start


@pytest.mark.parametrize('fault',['low','missing','stale','offline'])
def test_live_refuses_unsafe_start(live,fault):
    st,d,start=live
    if fault=='low':d.battery_v=3.2
    if fault=='missing':d.battery_v=None
    if fault=='stale':d.battery_t=time.time()-20
    if fault=='offline':d.link='lost'
    body=routes.Command(source='real',action='start',mission=routes.MissionCfg(**dict(mission_cfg.BUILTIN,kind='circle',drones=1)))
    with pytest.raises(HTTPException):
        asyncio.run(routes.command(body,{'sub':'test','role':'operator'}))
    start.assert_not_called()


def test_live_valid_start_reaches_fake_link(live):
    st,d,start=live
    body=routes.Command(source='real',action='start',mission=routes.MissionCfg(**dict(mission_cfg.BUILTIN,kind='circle',drones=1)))
    asyncio.run(routes.command(body,{'sub':'test','role':'operator'}))
    start.assert_awaited_once()


def test_live_cutoff_requires_confirmation(live):
    with pytest.raises(HTTPException) as err:
        asyncio.run(routes.command(routes.Command(source='real',action='cutoff'),{'sub':'test','role':'operator'}))
    assert err.value.status_code==400


def test_live_repeated_land_is_idempotent(monkeypatch):
    signals=[]
    monkeypatch.setattr(elq,'SWARM',{'proc':SimpleNamespace(running=True,p=SimpleNamespace(pid=123456)),'ints':0})
    monkeypatch.setattr(elq.os,'killpg',lambda *a:signals.append(a))
    for _ in range(100):elq.land()
    assert len(signals)==1


def test_live_concurrent_starts_spawn_only_one_runner(monkeypatch,tmp_path):
    starts=[]
    class FakeProc:
        def __init__(self,*args,**kw):self.running=False
        async def start(self):
            await asyncio.sleep(.01)
            self.running=True;starts.append(self)
    monkeypatch.setattr(elq,'Proc',FakeProc)
    monkeypatch.setattr(elq,'SWARM',{'proc':None})
    monkeypatch.setattr(elq,'links_running',lambda:['drone1'])
    monkeypatch.setattr(elq,'ecfg',lambda:{})
    monkeypatch.setattr(elq,'_logdir',lambda:tmp_path)
    m=dict(mission_cfg.BUILTIN,kind='circle',drones=1)
    async def burst():
        return await asyncio.gather(*[elq.start_mission(m,['drone1']) for _ in range(20)],return_exceptions=True)
    results=asyncio.run(burst())
    assert len(starts)==1
    assert sum(isinstance(r,RuntimeError) for r in results)==19
