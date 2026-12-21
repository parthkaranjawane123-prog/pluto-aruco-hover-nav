import json
import math
import socket
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import shape_tracker as st
import sim_bench as sb


def _run(dist, frames=24, speed=0.0, size=(1920, 1080)):
    loc = st.Locator(size, cam_height=dist + 0.5)
    scene = sb.Scene(loc, dist, size, speed=speed, seed=3)
    tr = st.ShapeTracker(size, loc.f)
    rng = np.random.default_rng(0)
    for _ in range(frames):
        img, truth = scene.frame(_, rng)
        tracks = tr.step(img)
    return loc, tr, tracks, truth


def test_all_ten_ids_locked_and_located_at_3m():
    loc, tr, tracks, truth = _run(3.0)
    ents = st.marker_entries(tr, loc, tracks, 0.0385)
    assert len(ents) == 10
    for tag, P, yaw in truth:
        uv = sb.project(loc, P[None])[0]
        e = min(ents, key=lambda e: math.hypot(e["px"][0] - uv[0], e["px"][1] - uv[1]))
        assert e["tag"] == tag and e["tag_conf"] >= 0.8
        assert abs(e["xyz"][2] - P[2]) < 0.05
        assert math.hypot(e["xyz"][0] - P[0], e["xyz"][1] - P[1]) < 0.03
        assert "yaw" in e and abs(sb.wrap(e["yaw"] - yaw)) < math.radians(3)


def test_classifier_on_clean_outlines():
    for shape in st.SHAPES:
        poly = st.shape_outline(shape) * 40 + 100
        img = np.zeros((200, 200), np.uint8)
        import cv2
        cv2.fillPoly(img, [np.round(poly).astype(np.int32)], 255)
        cnts, _ = cv2.findContours(img, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        c, _ = st._centroid(cnts[0])
        assert st.classify(cnts[0], c, "outer") == shape


def test_packet_matches_pose_contract():
    loc, tr, tracks, _ = _run(3.0, frames=16)
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(("127.0.0.1", 0))
    rx.settimeout(1.0)
    pub = st.Publisher(f"127.0.0.1:{rx.getsockname()[1]}")
    pub.send(tr.frame, 1.0, 2.0, loc.cam_pos, st.marker_entries(tr, loc, tracks, 0.0385))
    pkt = json.loads(rx.recv(65536))
    assert pkt["v"] == 1 and {"seq", "t_capture", "m_capture", "m_sent", "sid", "cam_pos"} <= set(pkt)
    for m in pkt["markers"]:
        assert {"id", "px", "xyz", "ray", "tag", "tag_conf"} <= set(m)
        assert abs(np.linalg.norm(m["ray"]) - 1) < 1e-4


def test_no_markers_no_tracks():
    size = (1280, 720)
    tr = st.ShapeTracker(size, 900.0)
    rng = np.random.default_rng(1)
    for _ in range(20):
        img = np.clip(rng.normal(140, 4, (720, 1280)), 0, 255).astype(np.uint8)
        assert tr.step(img) == []


def test_lost_marker_is_found_again_quickly():
    size, dist = (1920, 1080), 3.5
    loc = st.Locator(size, cam_height=dist + 0.5)
    scene = sb.Scene(loc, dist, size, speed=0.3, seed=4)
    tr = st.ShapeTracker(size, loc.f)
    rng = np.random.default_rng(0)
    back = None
    for k in range(90):
        scene.hidden = {3} if 40 <= k < 50 else set()
        img, truth = scene.frame(k, rng)
        tracks = tr.step(img)
        if k >= 50 and back is None:
            uv = sb.project(loc, [t for t in truth if t[0] == 3][0][1][None])[0]
            if any(math.hypot(*(t.det.c - uv)) < 10 and t.tag == 3 for t in tracks):
                back = k - 50
    assert back is not None and back <= 12, back


def test_coloured_lookalikes_are_not_ours():
    size, dist = (1280, 720), 2.5
    loc = st.Locator(size, cam_height=dist + 0.5)
    scene = sb.Scene(loc, dist, size, speed=0.3, seed=5, decoys=4)
    tr = st.ShapeTracker(size, loc.f)
    rng = np.random.default_rng(0)
    for k in range(30):
        img, truth = scene.frame(k, rng)
        tracks = tr.step(img, scene.last_bgr)
        if k < 12:
            continue
        for t in tracks:
            uv = [sb.project(loc, P[None])[0] for _, P, _ in truth]
            assert min(math.hypot(*(t.det.c - p)) for p in uv) < t.r, "published a coloured look-alike"
    assert len(tracks) >= 8


def test_inner_feature_read_from_ink_when_small():
    import cv2
    for r_px in (10, 12, 15):
        loc = st.Locator((400, 400), hfov_deg=20.0, cam_height=0.5 + 1134.3 * 0.0325 / r_px)
        for tag in range(10):
            img = np.full((400, 400), 200.0)
            sb.render_marker(img, loc, sb.marker_layers(tag, 0.0325), [(np.array([0.0, 0.0, 0.5]), 0.3)])
            img = np.clip(cv2.GaussianBlur(img, (0, 0), 1.0), 0, 255).astype(np.uint8)
            dets = st.detect_region(img, (0, 0), (0.6 * r_px, 1.5 * r_px), "otsu")
            if tag <= 5:
                assert dets, (r_px, tag)
            if dets:
                assert dets[0].inner == (tag >= 5), (r_px, tag, dets[0].ink_frac)


def test_id_clash_goes_to_the_fresher_read():
    tr = st.ShapeTracker((640, 480), 600.0)
    stale = st.Track(tid=0, c=np.array([100.0, 100.0]), r=10, tag=3, hits=50, id_ok=5)
    fresh = st.Track(tid=1, c=np.array([300.0, 300.0]), r=10, tag=3, hits=10, id_ok=40)
    tr.tracks = [stale, fresh]
    tr._resolve_tags()
    assert not fresh.tag_clash and stale.tag_clash and stale.reread


def test_lock_wears_off_when_the_track_slides_onto_a_lookalike():
    size, dist = (1280, 720), 2.5
    loc = st.Locator(size, cam_height=dist + 0.5)
    scene = sb.Scene(loc, dist, size, n=1, speed=0.0, seed=6)
    tr = st.ShapeTracker(size, loc.f)
    rng = np.random.default_rng(0)
    tag = 2
    scene.drones[0]["tag"], scene.drones[0]["layers"] = tag, sb.marker_layers(tag, scene.r_m)
    for k in range(20):
        tracks = tr.step(scene.frame(k, rng)[0])
    assert any(t.tag == tag for t in tracks)
    scene.drones[0]["layers"] = sb.whycon_layers()
    for k in range(20, 50):
        tracks = tr.step(scene.frame(k, rng)[0])
    assert not any(tr.tag_conf(t) >= 0.8 for t in tracks)


def test_yaw_only_trusted_from_a_seen_dot():
    loc, tr, tracks, truth = _run(3.0)
    ents = st.marker_entries(tr, loc, tracks, 0.0385)
    for t, e in zip(tracks, ents):
        if t.det.dot_src not in ("blob",) and "yaw" in e:
            assert e["yaw_conf"] < 0.5 or t.anchor_phi is not None
    tr2 = st.ShapeTracker((640, 480), 600.0)
    t = st.Track(tid=0, c=np.array([100.0, 100.0]), r=15, phi=0.0, phi_frame=0)
    d = st.Det(c=np.array([100.0, 100.0]), r_hole=7.5, r_outer=15.0, fold=(4, 0.02))
    tr2.frame = 5
    tr2._heading(t, d)
    assert d.dot_src == "fold" and d.dot_conf < 0.5


def test_fleet_marker_caught_when_it_flies_back_in():
    size, dist, fps = (1920, 1080), 3.0, 30.0
    loc = st.Locator(size, cam_height=dist + 0.5)
    scene = sb.Scene(loc, dist, size, n=4, speed=0.0, seed=5)
    tr = st.ShapeTracker(size, loc.f, st.Settings(fleet=(0, 1, 2, 3)))
    hw = dist * (size[0] / 2) / loc.f
    d1 = scene.drones[1]
    x_start, x_out, v = float(d1["c"][0]), hw + 0.15, 1.0
    t_go = 1.5
    t_out = t_go + (x_out - x_start) / v
    t_back = t_out + 2.0
    t_home = t_back + (x_out - x_start) / v
    base = scene.pose

    def pose(d, t):
        p, yaw = base(d, t)
        if d is d1 and t > t_go:
            x = x_start + v * (t - t_go) if t < t_out else x_out if t < t_back else max(x_start, x_out - v * (t - t_back))
            p = np.array([x, p[1], p[2]])
        return p, yaw

    scene.pose = pose
    rng = np.random.default_rng(0)
    r_px = loc.f * 0.0385 / dist
    inside_k = back_k = None
    acquire, out, home = [], [], []
    for k in range(int((t_home + 2.0) * fps)):
        img, truth = scene.frame(k, rng)
        tracks = tr.step(img)
        t = k / fps
        if k < 8:
            acquire.append(tr.px["search"])
        elif t_out + 0.5 < t < t_back:
            out.append(tr.px["search"])
        elif t > t_home + 0.5:
            home.append(tr.px["search"])
        uv = sb.project(loc, next(p for tag, p, _ in truth if tag == 1)[None])[0]
        if t > t_back and inside_k is None and uv[0] < size[0] - 2.0 * r_px:
            inside_k = k
        if inside_k is not None and back_k is None and any(
                t_.tag == 1 and math.hypot(*(t_.det.c - uv)) < 8 for t_ in tracks):
            back_k = k
    assert inside_k is not None and back_k is not None and back_k - inside_k <= 8, (inside_k, back_k)
    assert np.mean(out) <= 1.2 * np.mean(acquire), (np.mean(out), np.mean(acquire))
    assert np.mean(np.array(home) > 0) <= 1.0 / tr.s.idle_search_every + 0.05


def test_fleet_ids_only():
    size, dist = (1920, 1080), 3.0
    loc = st.Locator(size, cam_height=dist + 0.5)
    scene = sb.Scene(loc, dist, size, n=6, speed=0.3, seed=3)
    tr = st.ShapeTracker(size, loc.f, st.Settings(fleet=(0, 2, 4)))
    rng = np.random.default_rng(0)
    seen = set()
    for k in range(40):
        img, _ = scene.frame(k, rng)
        seen |= {t.tag for t in tr.step(img)}
    assert seen == {0, 2, 4}, seen
