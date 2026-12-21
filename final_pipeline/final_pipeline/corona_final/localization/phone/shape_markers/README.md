# shape_markers: a cheap marker tracker for the phone camera (wireless mode)

Wireless mode of the phone-as-overhead-camera feature: the phone finds the drones itself and sends only
ID + pose. This folder holds the **Python reference** of the detector and a synthetic benchmark. It runs on a
laptop against live or recorded frames, and uses only plain OpenCV calls, so it ports line by line to the
phone (C++ / Kotlin in `phone_cam/android`, an earlier build).

Why a new marker: the WhyCon + colour-ID pipeline reads colour, needs colour calibration and heated the
phone in our tests. These markers are black on white: the phone works on the luma plane only, and the ID
comes from the outline shape, read a few times and then locked.

| File | What |
|---|---|
| `markers_print_A4.pdf` | The 10 markers (IDs 0-9), print at 100 %, matte paper. Front = the dot. |
| `shape_tracker.py` | Detector + multi-marker tracker + pose, sends `swarm/swarm/pose.py` packets. |
| `sim_bench.py` | Renders 10 moving drones carrying the markers and scores the tracker. |
| `eval_replay.py` | Replays a recorded arena session through the tracker and scores it against hand-labelled truth (found, wrong ID, time to trust, yaw). |
| `test_shape_tracker.py` | `python -m pytest phone_cam/shape_markers -q` (about 40 s). |

## The markers

Units of R (the outer shape's circumradius; 38.0 mm on `markers_print_A4.pdf` at 100 %, 76 mm wide; centres
95.1 mm apart across a page, 135.1 mm down):

- outer shape: circle, triangle, square, pentagon, cross gives IDs 0-4
- hole: the same shape at 0.5 R; inner feature at 0.2 R inside the hole adds 5 (IDs 5-9)
- front dot: radius 0.16 R, 1.30 R in front of the centre

At 3.5 m on a 1080p phone (70° wide) R is about 15 px: the whole shape is 30 px, the dot 5 px.

## Run it

```bash
source drona-env
cd phone_cam/shape_markers
python sim_bench.py                                   # accuracy + cost table, no hardware
python shape_tracker.py --src recording.mp4 --show    # recorded phone footage
python shape_tracker.py --src 0 --show                # a webcam
python shape_tracker.py --src <stream url> --calib camera_calib.npz --floor floor_pose.npz \
       --udp 127.0.0.1:8766                           # feeds the flight stack
```

Without `--calib` / `--floor` it assumes a pinhole camera with `--hfov` (70°) looking straight down from
`--cam-height` (3.5 m), so positions are approximate. The calibration files are the same format as
`overhead_localization/` and `phone_cam/phone_link.py calibrate` produce. `--marker-mm` is the printed width
of the circle (ID 0); measure it after printing.

First test with a real camera (laptop does the computing):
1. Print `markers_print_A4.pdf` at 100 % on matte paper; measure ID 0's outer diameter for `--marker-mm`.
2. Lock the camera's focus and exposure if it allows (auto exposure hunting changes the ink/paper levels).
3. `python shape_tracker.py --src <camera index | stream URL | video file> --show --cam-height <m> --hfov <deg>`.
   Green circle + arrow = ID trusted (>= 0.8) and heading; orange = still voting. The console prints fps,
   ms per frame and each marker's ID, x, y, z and yaw once a second.
4. Check the IDs, then the arrows against the dots, then z against a tape measure (camera to marker).
5. Record a clip of every test (`ffmpeg` or the phone) so it can be replayed with `--src clip.mp4` after a change.

The search looks for markers 0.5-4.5 m from the camera; for a desk test closer than that pass e.g.
`--min-dist 0.3 --max-dist 2`. (It was 1.5 m: a drone climbing to 2 m under a camera at 2.85 m is 0.85 m
away, and such markers were never found again once lost.)

With a colour source (`--src` gives BGR frames) the tracker also checks the ink colour; see below.

`--src` accepts anything OpenCV opens: a camera index (`0`), a video file, or a stream URL
(`http://.../video`, `rtsp://...`). Live sources are read on their own thread and only the newest frame is
processed, so a slow frame never builds a queue.

Output: one JSON datagram per frame in the `pose.py` contract (`xyz`, `ray`, `cam_pos`, `m_capture`, ...),
with `tag` = marker ID 0-9, `tag_conf` >= 0.8 only once the ID is locked, and `yaw` in the world frame
(radians, 0 = +x). The flight stack takes it unchanged: it intersects `ray` with its own low-passed height,
so the noisy size-based z never leaks into x, y.

## On the arena D455 (arena PC)

`d455_view.py` runs the tracker on the overhead D455 without opening the camera: it reads
`live_server.py`'s `/raw` frames, shows the annotated view on http://127.0.0.1:8781/ (the arena PC's
OpenCV has no GUI) and logs every frame and detection to `arena_logs/session_<time>/`. Nothing is sent
on UDP. Logged sessions and their format: [arena_logs/README.md](arena_logs/README.md).

```bash
CAL=../../overhead_localization/calibration
python d455_view.py --calib $CAL/camera_calib.npz --floor $CAL/floor_pose.npz     # sheet printed at 100 %: 76 mm
```

## On real footage (D455, 18 Nov)

`arena_logs/20261118_d455` holds 44 s of the D455 at 2.85 m: marker sheets and cut-out markers moved by
hand, people in striped and printed clothes, cables, tape and paper on the floor, and two markers lying
still on the floor at the end (R ~9 px there). Its `ground_truth.csv` holds 6489 hand-checked marker
positions. `python eval_replay.py --calib ... --floor ...` replays it and scores the current tracker:

| Version | Found, right ID | Wrong ID | Not ours | Trusted within 3 s of appearing | Frames to trust (median / p90) |
|---|---|---|---|---|---|
| 18 Nov run (commit 143b528) | 56 % | 0 | 1045 | 15 of 34 | 14 / 79 |
| Front-dot gate (028c4ff) | 90.9 % | 0 | 33 | 32 of 34 | 2 / 26 |
| Now | 93.9 % | 1 | 40 | 33 of 34 | 1 / 10 |

"Not ours" also counts real markers the labels miss (every one checked so far was such a gap, apart from
two short slides onto a cable). Cross (ID 4): 0 % / 69 % / 92 %.

What the footage showed, and what changed:

- **"Not found until it moves" was clutter holding the same ID.** A locked track never lost its ID: a track
  that slid off a cross onto a hand stayed "ID 4", and the clash (two tracks, one ID) made the tracker
  distrust both, the real cross too, for 130 frames. Now a clash goes to the track whose ID was read most
  recently, the other re-reads every frame, and a lock whose re-reads fail 3 times in a row is dropped.
  A frame with neither dot nor clean ring triggers a re-read at once instead of at the next 10th frame.
- **What makes it one of ours** (needed before an ID is trusted): its front dot seen twice as a blob on
  white card, OR a clean ring three times: outline and hole the same shape, concentric, outline / hole area
  1.9-4.5 (printed 4; blur lowers it: crosses measured 2.6-2.9 and were rejected by the old 2.8). A far
  marker's dot is a 1.5 px smudge, so demanding the dot dropped markers lying on the floor every 4 frames.
- **Ink must be black**: ink / paper grey <= 0.5 (printed black 0.21-0.37 on these frames, clutter median
  0.79). This also drops shapes in light colours (green, yellow, cyan).
- **Ink colour check** (when the frame is in colour: `step(gray, color)`, on the phone the U/V planes): red
  or blue print is as dark as black in luma. The ring's chroma (R - Y, B - Y) must match the hole's, scaled
  to the ring's brightness. In simulation 4 red/blue copies of real IDs gave 228 trusted false markers and
  stole IDs (70 % found) without it; 0 and 98.9 % with it. Not yet tried on real colour frames (the
  recording is grey).
- **Dot on paper**: a dot blob counts only if the card on both sides of it is light; dark spots on clothing
  were confirming clutter.

### xyz on the same footage

Full report: [arena_logs/20261118_d455/xyz_report.md](arena_logs/20261118_d455/xyz_report.md). The printed
markers are 76 mm wide (measured on the PDF; every shape matches the size model to ~0.1 %). The session ran
with `--marker-mm 65`, which put z ~40 cm too high. With 76 mm and the corner-loss correction (below),
markers lying on the floor (2.85 m, 8 px) read z +4.9 / +7.4 cm (pentagon / triangle), sd 0.9 cm; x, y noise
1-2 mm; marker spacing on the sheets right to 1 % (median). A ruler on the print gives 76 mm (21 Nov), so the
common +5-7 cm is not the print: it is in the camera calibration (focal length) or the floor plane.

## How the ID is read

The outer shape (circle, triangle, square, pentagon, cross, from the outline's r(theta) ripple, below)
gives two candidates, k and k + 5. The inner feature is not classified at all: the tracker sums the ink
inside the middle of the hole (the hole outline scaled by 0.6) as a share of its area. Blur spreads a 1.5 px
feature into a faint smudge but keeps its total ink, so the sum still sees it where the grey at the centre
point does not. Real frames (R 8-33 px): <= 0.10 without the feature, >= 0.15 with it; threshold 0.12.
The ID is voted over frames and locked as before.

## Yaw: how it is computed and how accurate it is

1. Heading in the image = direction from the marker's centre to its front dot. The dot is found as
   - a **blob**: a small separate dark contour 1.3 R from the centre, on white card (99 % of readings on the
     real footage), or
   - a **dip**: when the dot is too small or merged to be its own contour, a vote round the circle the dot
     must lie on (48 samples at 1.3 R): the darkest point, if it is clearly dark, has white card 37° either
     side, lines up with one of the outline's n symmetric "front" directions, and is darker than the other
     n - 1 of them (on a small marker the blurred corners reach that circle too). A bump on the outline
     (dot merged into the ring) is accepted only if the dip finds the dot at that bearing.
2. World yaw: the dot's viewing ray is intersected with the marker's own plane (level marker assumed) and
   yaw = atan2 of (dot - centre) in the floor frame.
3. `yaw_conf` (the flight stack uses a yaw only at >= 0.5): blob 0.5-1 by how well its distance fits; a dip
   or bump only when it continues, within 0.35 rad per frame, a heading that traces back to a seen blob in the
   last 10 frames (else 0.3); a heading from the outline's orientation alone is always 0.3.

Accuracy. On the real footage there is no yaw ground truth, but the markers printed on one sheet share their
yaw, so their disagreement is the error (a common error, e.g. the floor calibration's own yaw, is not seen):

| Source | Readings | Median | p90 | p99 | > 10° off |
|---|---|---|---|---|---|
| Blob | 3374 | 0.70° | 1.94° | 3.5° | 0 |
| Dip (anchored) | 21 | 1.95° | 3.59° | 4.2° | 0 |
| Static on the floor, R ~9 px (frame-to-frame noise) | 123 | sd 0.61° | | max 2.5° | |

Before this change the tracker also sent, at `yaw_conf` >= 0.5, yaw from the outline's orientation (55 % of
those readings more than 10° off: a wrong symmetric branch, or 15° off at best) and from outline bumps
(all of them 100-160° off: a finger or the sheet's edge makes a bump too). They are no longer used to fly.
Cost of that: a far marker whose dot never shows as a blob (the floor pentagon at R 9 px) is tracked with
its ID but sends no usable yaw. In simulation (no tilt, exact lens) the blob yaw is 0.2° median, 0.6° p95
at 3-3.5 m on 1080p, and dips carry the heading at R 7-9 px with 0.4° median (`sim_bench.py --camera d455`).
A tilted drone adds a small error from the level-marker assumption: up to ~0.4° at 10° tilt, ~1.8° at 20°.

## How it keeps the phone cool and the latency low

Heat is the constraint that cannot give, then latency. Measured in `sim_bench.py` (10 drones, 3.5 m, 1080p):

| Search setting | Pixels thresholded per frame | Found | Wrong IDs |
|---|---|---|---|
| Full-resolution stripe every frame (first version) | 513 k | 100 % | 0 |
| Half-resolution stripe every frame | 170 k | 99-100 % | 0 |
| Half-resolution, backs off once nothing new appears (default) | ~90 k | 99-100 % | 0 |

The OpenCV pixel work of the default is **0.37 ms per frame** on one laptop core (0.98 ms before). A phone's
small core is a few times slower: still ~1-2 ms per 33 ms frame, a few % of one core. **The CPU is no longer
the heat problem; the camera pipeline is** (sensor + ISP, about half of a camera app's energy, see
phone_cam/RESEARCH.md). So the settings in the next section matter more than any further code tuning.

- **Luma only**: the Y plane straight from the camera; no colour conversion, no preview.
- **Track, don't search** (WhyCon's idea: start where the marker was): each known marker is looked for only
  in a small window around its predicted position (about 60 x 60 px at 3.5 m).
- **Half-resolution rolling search**: new markers are searched for in one stripe per frame (1/8 of the
  frame) at half resolution (2x2 average), so every frame costs about the same: no latency spikes. It only
  nominates candidates; the tracker confirms them at full resolution before anything is published.
- **Search back-off**: after two whole-frame sweeps that find nothing new, one stripe every 4 frames. A lost
  track or a new marker returns it to full rate at once. `--expect N` (fleet size) instead holds full rate
  until all N are seen.
- **Ghosts**: a lost marker with a locked ID is looked for where it was lost for 2 s, in a window growing
  with the time lost. In simulation a drone hidden for 0.3 s or 1.3 s is back, ID trusted, on the frame it
  reappears.
- **ID once**: the shape is read only until the ID locks (4 agreeing reads, or 6 at 80 %), then every 10th
  frame and after any miss. Locked tracks skip the classifier.
- **No added latency on x, y**: every frame's ray is published as measured. Only the size-based height is a
  median of the last 5 frames (the flight stack low-passes height anyway).

## Fleet mode: a drone that flies out is caught when it comes back (`--fleet`)

`--fleet 1,2,3,4` (Settings `fleet`) tells the tracker which IDs are in the arena:
- A fleet marker that is lost (flew out of view, or hidden) is looked for **until it is back**, not for 1 s:
  - where it was lost (for a drone that flew out, that spot is at the frame edge), every 4th frame after the first second;
  - along a band at the frame border, about 5 marker radii deep, on every other search operation. The band
    replaces a stripe, and the strips keep running in between.
- Found again with its clean ring **and** its dot, it gets its ID (and old track id) back at once, with no
  4-6 frames of ID voting.
- IDs outside the fleet are never published (no ID on clutter that is not one of ours).
- With the whole fleet tracked, the search runs every 4th frame only.

Still one search operation per frame at most, so no frame costs more than before. The border band is read at
quarter resolution if half resolution would cost more than a stripe. Without `--fleet` nothing changes: on the
cropped replay below, the tracker publishes exactly the same as before, frame by frame.

**Tested on real footage** (moto g57, 21 Nov, `phone_stream` recording, ID 0 carried around at 2.9 m).
Replayed through the top half of the frame only, so that the marker really leaves and re-enters the view 17
times. Frames from the marker being whole inside until it is published again:

| | Caught within 8 frames | Slowest | Never (held < 1.5 m from the lens, outside the search range) |
|---|---|---|---|
| Before | 8 of 13 | 77 frames (1.3 s) | 4 |
| `--fleet 0` | **13 of 13** | **5 frames** (83 ms) | 4 |

Cost (Python, laptop): while a fleet marker is missing, the search keeps running at full rate instead of
backing off, at about today's full-rate cost. On this recording the marker was missing about a quarter of the
time, so the averages rose: whole frame 61k -> 79k pixels per frame (1.99 -> 2.36 ms). The worst frames did
not rise (p99 9.7 -> 8.5 ms, max 20.9 -> 18.1 ms). With the whole fleet in view it is the same as before.
Tests: `test_fleet_marker_caught_when_it_flies_back_in` (sim: back within 8 frames, search while out <= 1.2x
the full-rate search, idle once back), `test_fleet_ids_only`.

## Phone settings (for the Android port)

From the simulation and the Android documentation (sources below); each one still has to be measured on the
phone with `phone_cam/tools/soak.py`.

| Setting | Why |
|---|---|
| 1920x1080, 30 fps | 720p failed at 3.5 m in simulation (85 % found, an ID never locked). 60 fps doubles the sensor/ISP pixel rate for ~8 ms less average latency. |
| `NOISE_REDUCTION_MODE_OFF` (or `FAST`), `EDGE_MODE_OFF` | Less ISP work. The tracker held 100 % found, 0 wrong IDs, z sd 1.3 cm at 3x the sensor noise (`--noise 9`). Edge enhancement draws halos that bias the outline size. |
| No stabilisation (EIS / OIS off), fixed focus, manual exposure <= 6 ms | A moving lens breaks the calibration; 6 ms keeps a 1 m/s marker within ~2 px. |
| `ImageReader` YUV_420_888, Y plane only, `acquireLatestImage`, 2 buffers, no preview, screen off | No queue = no added latency; the display is a large heat source. |
| Thermal API: `getThermalHeadroom(10)` once a second | Above ~0.85 search every 8th frame only; above ~0.95 drop to 20 fps rather than let the phone throttle itself. |
| Wi-Fi without the low-latency lock first | The phone only sends; 802.11 power save mostly delays traffic *to* a sleeping station. Measure one-way delay from `m_capture` / `m_sent` before paying for `WIFI_MODE_FULL_LOW_LATENCY`. |
| Phone >= 80 % charged, no case, idle between flights | phone_cam/RESEARCH.md: charging and the case trap heat; the camera's heat stays on while it runs. |

Sources: [WhyCon](https://github.com/lrse/whycon) (Nitsche, Krajník et al., on-demand thresholding from the
predicted position), [Android Thermal API](https://developer.android.com/games/optimize/adpf/thermal),
[Camera2 capture requests](https://developer.android.com/training/camera2/capture-sessions-requests),
[Wi-Fi low latency mode](https://source.android.com/docs/core/connect/wifi-low-latency).

## How it stays accurate at 3-3.5 m

- **The hole is the anchor**, not the outer outline. The hole stays clean when the dark drone body touches
  the ring (the printed card leaves only ~3 mm of white at the sides) or when the front dot merges with it.
- **Size without a bias constant**: thresholding, blur and pixel quantisation move the outer edge out by
  some d and the hole edge in by d. `R = (2 R_outer + R_hole) / 3` cancels d to first order, so no ring-bias
  constant has to be tuned per camera. When only the hole is clean, the track's measured d is used. The
  published size is the median of the last 5 frames (rejects a single bad frame, ~2 frames of lag).
- **Corner loss** (why z differed between IDs): straight edges do not move under blur at a mid-level
  threshold, but corners round off (and a curved edge pulls in), so each shape's area reads small by
  c (sigma / R)^2: triangle 3.02, square 1.73, pentagon 1.42, cross 1.27, circle 1.01 (computed on blurred
  renders of the printed shapes). The published R gets it back. sigma is measured per marker on the
  triangle, square and pentagon by fitting lines to the middles of their sides (blur-free) and comparing
  with the area (only on ID re-read frames, ~0.05 ms per marker per frame in Python); circles and crosses
  use the blur measured on the polygons in view. Simulation: spread of z bias between IDs 1.0 -> 0.5 cm
  (phone, 3-3.5 m), 2.2 -> 1.3 cm (D455); z noise 1.2 -> 0.75 cm.
- **Shape from r(θ)**: the outline's radius against angle ripples 3 times per turn for a triangle, 4 for a
  square or cross, 5 for a pentagon, never for a circle. The dominant fold survives blur where corner counting
  and area ratios fail at 15 px.
- **Per-marker threshold**: each tracked marker is thresholded half-way between its own ink and paper levels
  (measured on the previous frame). Otsu on the window jumped between levels as props and the drone body
  moved through it, which moved the edges and the size from frame to frame.
- **Yaw**: see "Yaw: how it is computed" above.
- **Level marker assumed**: off-axis the marker looks smaller by cos(view angle); this is undone. A tilted
  drone (accelerating) reads slightly far.

## Results (synthetic, `sim_bench.py`)

Ten drones (IDs 0-9) carrying the markers exactly as printed, 240 frames at 30 fps, 6 ms exposure, lens blur
0.8 px, a lighting gradient, dark drone bodies and props, default settings (half-resolution search with back-off):

| Case | R | Found | ID right / wrong | All IDs locked by | z bias / sd | x,y from size | Yaw median (p95) | Pixels/frame |
|---|---|---|---|---|---|---|---|---|
| 3.0 m, 1080p, up to 0.8 m/s | 17.6 px | 100 % | 100 % / 0 | frame 8 | +0.2 / 0.7 cm | 0.16 cm | 0.2° (0.6°) | 105 k |
| 3.5 m, 1080p, up to 0.8 m/s | 15.1 px | 100 % | 100 % / 0 | frame 8 | +0.2 / 1.3 cm | 0.27 cm | 0.2° (0.6°) | 87 k |
| 3.5 m, 1440p | 20.1 px | 100 % | 100 % / 0 | frame 8 | +0.4 / 0.7 cm | 0.16 cm | 0.2° (0.5°) | 150 k |
| 3.5 m, 1080p, up to 1.5 m/s, 2x noise | 15.1 px | 100 % | 100 % / 0 | frame 8 | -0.1 / 1.7 cm | 0.32 cm | 0.2° (0.8°) | 112 k |
| 3.5 m, 1080p, 3x noise (ISP noise reduction off) | 15.1 px | 100 % | 100 % / 0 | frame 8 | +0.4 / 1.8 cm | 0.29 cm | 0.2° (0.8°) | 87 k |
| 3.5 m, 720p (rejected) | 10.1 px | 87 % | 85 % / 0 | 9 of 10 | | | | 241 k |

A drone hidden for 10 or 40 frames (0.3 / 1.3 s) while flying is trusted again on the frame it reappears,
with its old track id; no marker was ever published at a wrong place or with a wrong ID (4 scenes).
x,y with the true height (what the flight stack's ray + low-passed height gives) is under 0.1 mm here.

These numbers come from rendered frames: an exact pinhole lens, no rolling shutter, level drones and
perfect print. Real frames will be worse; the x,y numbers in particular show only that the detector itself
adds almost nothing. The ms are Python on a laptop (i5-13420H) and are not phone timings. The C++ port drops
most of the Python overhead: `findContours` and the thresholds are about 1.4 ms of it.

## Known weak points of the printed sheet

The tracker works with the sheet as printed (above), but these are the places where real blur will hurt
first, if we change the markers later:

- **ID 6** (triangle with an inner triangle): the inner triangle is 0.15 R (2.3 px at 3.5 m) from the hole's
  edges and sometimes merges into the ring. It is the slowest ID to lock.
- **Front dot gap**: the dot is 0.14 R (2 px) from the tip of the triangle, pentagon, cross and circle.
  It merges at speed; the tracker then finds it by the dip vote.
- **Small sizes (R < 15 px)**: IDs 6, 7 and 9 can lose the hole itself (the inner feature closes it), so they
  are not detected at all; when they are, the inner reading is right (`test_inner_feature_read_from_ink_when_small`).
  The front dot (0.16 R) is under 1.5 px at R 9 px, so far markers rarely give a usable yaw.
- **ID 0 vs a WhyCon ring**: a plain ring is the shape of ID 0 without its dot. A new track needs its dot or a
  clean ring of the right proportions, but a locked ID 0 track that slides onto a WhyCon ring keeps its ID.
- **Card margins**: 0.08 R (1-1.3 px) of white at the sides and above the dot. On a dark drone the circle
  merges with the drone and the dot with the background. A wider white margin (`sim_bench.py --margin 0.25`)
  made circles a little better in simulation, not the others.

## Next steps

1. Find the common +5-7 cm floor z offset on the D455 session: the print is exact (ruler, 76 mm), so check
   the focal length in `camera_calib.npz` and the camera height in `floor_pose.npz` (the team's calibration).
   A focal length ~2 % too short, or a camera really 5-7 cm lower than calibrated, would both give it.
2. Real footage from the phone itself at 3-3.5 m (fixed focus, fixed exposure <= 8 ms), with markers on
   drones, in colour (to try the colour check), and tape-measured positions. Label it like
   `arena_logs/20261118_d455` and score with `eval_replay.py`.
3. Compare cost on the same frames with `overhead_localization/whycon_detect.py` + `color_id.py`.
4. Port to the phone app (`phone_cam/android`, an earlier build) and measure heat with `tools/soak.py`.
