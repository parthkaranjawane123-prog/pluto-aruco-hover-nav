import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace

import pytest

pytest.importorskip('rclpy')
pytest.importorskip('drona.msg')
from builtin_interfaces.msg import Time
from std_msgs.msg import String

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('gcs_link_elq', ROOT / 'sim/ros/pluto_swarm/scripts/gcs_link_elq.py')
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)


@pytest.mark.parametrize('age, expected', [(0.04, 1), (0.4, 0), (99., 0)])
def test_synthetic_pose_uses_estimate_and_stops_on_camera_loss(age, expected):
    poses, controls = [], []
    node = SimpleNamespace(status={},
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: Time())),
        cs_pub={'drone1': SimpleNamespace(publish=controls.append)},
        pose_pub={'drone1': SimpleNamespace(publish=poses.append)})
    msg = String(data=json.dumps(dict(est=[.2, -.3, .8], ref=[.2, -.3, .8], vel=[0, 0, 0],
                                      pose_age=age, state='STREAM')))
    mod.GcsLinkElq.on_status(node, 'drone1', msg)
    assert len(controls) == 1
    assert len(poses) == expected
    if expected:
        p = poses[0].poses[0].position
        assert (p.x, p.y, p.z) == pytest.approx((.2, -.3, 3.2))


def test_repeated_land_and_shutdown_send_only_one_interrupt():
    import signal
    sent = []
    node = SimpleNamespace(runner_alive=lambda: True, landing=False,
                           runner=SimpleNamespace(send_signal=sent.append, wait=lambda timeout: None))
    node.request_land = lambda: mod.GcsLinkElq.request_land(node)
    for _ in range(100):
        node.request_land()
    mod.GcsLinkElq.stop(node)
    assert sent == [signal.SIGINT]


@pytest.mark.parametrize('mission_start,stream_start', [(100.,None),(None,100.)])
def test_camera_blackout_in_onboard_and_streamed_missions(mission_start,stream_start,monkeypatch):
    import sys
    monkeypatch.setitem(sys.modules, "elq_sim", SimpleNamespace())
    spec = importlib.util.spec_from_file_location('sitl_link_test', ROOT / 'sim/sim2real/elq_sitl_link.py')
    link = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(link)
    node = SimpleNamespace(t_mission=mission_start,t_stream=stream_start,blackouts=[(5.,.6),(21.,3.)])
    cls = next(v for v in vars(link).values() if isinstance(v,type) and 'in_blackout' in v.__dict__)
    for now,expected in [(104.9,False),(105.,True),(105.5,True),(105.7,False),(122.,True),(124.1,False)]:
        assert cls.in_blackout(node,now) is expected
