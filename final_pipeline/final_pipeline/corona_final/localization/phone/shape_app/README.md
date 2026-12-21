# shape_app: Shape Cam, the shape-marker tracker as a phone app

A standalone Android app (Kotlin) that runs the shape-marker tracker on the phone itself (wireless mode).
The phone looks down at the drones, finds the black and white shape markers (IDs 0-9, front dot for heading)
and sends only the poses to the laptop over the network, as `swarm/swarm/pose.py` packets. The flight stack
takes them unchanged on UDP 8766.

The tracker is a line-by-line Kotlin port of `../shape_markers/shape_tracker.py` (same constants, same
OpenCV calls), with **fleet mode on or off**:

- **Fleet off**: every marker that proves it is one of ours (front dot or clean ring, ID voted and locked)
  is published.
- **Fleet on** (pick the IDs in the arena, e.g. 1 2 3 4): only those IDs are published, and a fleet marker
  that is lost (flew out of view, or hidden) is searched for along the frame border until it is back. Found
  again with its ring and dot, it gets its ID back at once. See "Fleet mode" in `../shape_markers/README.md`.

It can also track **AprilTags** instead (Settings > Markers: Shape / AprilTag), with a pipeline of its
own (see "AprilTag mode"). The two never run together: in Shape mode the shape tracker runs exactly as before
and no AprilTag code runs; in AprilTag mode no shape code runs. The shape markers also get a heading
(yaw) reading, the **front vote** (see "Yaw of the shape markers").

Package `com.corona.shapecam`.

| Path | What |
|---|---|
| `app/src/main/java/com/corona/shapecam/vision/` | The port: `Geometry.kt` (shapes, classifier), `Detect.kt` (`detect_region`), `ShapeTracker.kt` (tracker, fleet mode), `Locator.kt` (pixels to world, packet entries) |
| `app/src/main/java/com/corona/shapecam/tag/` | AprilTag mode: `QuadFinder.kt` (new tags), `Quad.kt` (edges, bit read), `TagTracker.kt`, `TagPose.kt` (pose, packets), `TagFamily.kt` + `TagCodes.kt` (codes) |
| `.../CameraController.kt` | Camera2: 1920x1440 (whole sensor) where the phone streams it at the frame rate, else 1920x1080; YUV Y plane, manual exposure / ISO, fixed focus, OIS and stabilisation off, edge enhancement off |
| `.../TrackerService.kt` | Foreground service: camera, tracker and UDP sender; keeps tracking with the screen off |
| `.../Upright.kt` | Sensor pixels to the upright picture (SENSOR_ORIENTATION): previews, the straight-down world axes, the tilt from gravity |
| `.../MainActivity.kt` | Screen, two tabs. Camera: Start / Stop, preview, marker table, settings. Trajectory: formation, wave, Run |
| `.../traj/Trajectory.kt` | Line and circle wave trajectories: a port of `swarm/swarm/formation.py` (see "Trajectory") |
| `.../SetpointSender.kt` | Streams the setpoints at 30 or 60 Hz on its own thread |
| `.../FormationView.kt` | The formation drawing on the Trajectory tab (top view + wave) |
| `.../Replay.kt` | Parity replay (see Testing) |
| `tools/calib_to_json.py` | `.npz` calibration -> `calib.json` for the phone |
| `tools/listen.py` | Laptop side: receive and print the phone's packets |
| `tools/replay_parity.py` | Runs Python and the phone on identical frames and compares them |
| `tools/make_tag_sheet.py` | Printable AprilTags (A4 PDF, exact size at 100 %) |
| `tools/make_tag_families.py` | Writes `TagCodes.kt` from OpenCV's official AprilTag tables |
| `tools/make_vote_fixture.py` | Python's front vote on rendered crops, for `FrontVoteTest` |

## Build and install

Needs JDK 17 and the Android SDK (platform 35). On Linux without Android Studio (no sudo):

```bash
mkdir -p ~/android-tools && cd ~/android-tools
curl -fsSL -o jdk17.tar.gz "https://api.adoptium.net/v3/binary/latest/17/ga/linux/x64/jdk/hotspot/normal/eclipse"
mkdir jdk17 && tar -xzf jdk17.tar.gz -C jdk17 --strip-components=1
curl -fsSL -o cmdtools.zip https://dl.google.com/android/repository/commandlinetools-linux-11076708_latest.zip
mkdir -p sdk/cmdline-tools && unzip -q cmdtools.zip -d sdk/cmdline-tools && mv sdk/cmdline-tools/cmdline-tools sdk/cmdline-tools/latest
export JAVA_HOME=~/android-tools/jdk17
yes | sdk/cmdline-tools/latest/bin/sdkmanager --sdk_root=$HOME/android-tools/sdk --licenses
sdk/cmdline-tools/latest/bin/sdkmanager --sdk_root=$HOME/android-tools/sdk "platform-tools" "platforms;android-35" "build-tools;35.0.0"
```

Then, in this folder (`local.properties` with `sdk.dir=/home/<you>/android-tools/sdk`, not committed):

```bash
JAVA_HOME=~/android-tools/jdk17 ./gradlew assembleRelease
adb install -r app/build/outputs/apk/release/app-release.apk
```

Install the **release** build: the tracker runs several times slower in a debug build.

## Install on a new phone

Once per phone (any Android 10+ phone with a 64-bit ARM chip, i.e. almost every phone from 2019 on):
1. Settings > About phone > tap **Build number** 7 times (Developer options are now on).
2. Settings > System > Developer options > **USB debugging** on.
3. Plug it into the computer, unlock it, and tap **Allow** on "Allow USB debugging?" (tick "Always allow").

Then, on a computer with the toolchain (above):

```bash
phone_cam/shape_app/install.sh          # builds from git and installs on every phone plugged in
```

`install.sh --version <git tag>` builds the app from a tag of the team's git repository instead of this folder.

It grants the camera permission and opens the app. Several phones can be plugged in at once (`-s SERIAL` for
one). The APK is not in git (no build outputs): it is built from this folder each time (~1 min).
Signing: builds are signed with the computer's own debug key. A phone that got Shape Cam from another computer
refuses the update; `install.sh --reinstall` replaces it, deleting the app's settings and loaded calibration
on that phone.

## Use

1. Mount the phone looking straight down, main camera, 3-3.5 m above the floor. Phone charged, no case.
2. Open Shape Cam. Settings (applied on Start, locked while tracking):
   - **Computer IP / Pose port / Setpoint port**: the computer the packets go to. Poses go to the Pose port (8766 feeds the flight stack directly), the Trajectory tab's setpoints to the Setpoint port (8771) on the same computer.
   - **Markers**: **Shape** (the shape markers) or **AprilTag** (see "AprilTag mode").
   - **Fleet**: Off, or On and tap the IDs that are flying (in AprilTag mode: the tag IDs, 0-9).
   - **Marker width** (Shape): 76 mm for `../shape_markers/markers_print_A4.pdf` printed at 100 %.
   - **Yaw** (Shape): **Front vote** (default) or **Nearest** (the older heading checks). See "Yaw of the shape markers".
   - **Tag family, Tag size** (AprilTag): see "AprilTag mode".
   - **Camera height, Field of view**: used only without a calibration (pinhole looking straight down).
     The height also sets the fixed focus distance.
   - **Lens**: **Widest** (default) or **Main**. Widest looks at every back camera the phone lets apps open,
     works out each one's field of view from its reported lens values (`pickCamera`, `cameraFov`) and takes the
     one that covers the most floor while still reaching the frame rate. Main is the main camera, as before:
     the most pixels per degree, so the steadiest positions. What a phone exposes: the **Moto G57 Power**
     lists its ultrawide (camera 2, 96 x 80 deg, 30 fps only), so Widest at 30 fps uses it and at 60 fps uses
     the main camera (68.5 x 54 deg); the **Edge 60 Pro** exposes only its main camera to apps (Motorola hides
     the ultrawide: `dumpsys media.camera` lists 2 "normal" devices), so Widest and Main are the same there.
     The ultrawide has about half the pixels per degree of the main camera (markers ~35-50 % smaller in the
     picture) and stronger lens distortion: calibrate it, and expect noisier positions far from the camera.
     The text under the frame rate buttons says which lens and size each frame rate gives on this phone.
   - **Frame rate**: 30 or 60 fps. The frame is the whole 4:3 sensor, 1920x1440 (the phone camera app's 1x
     view), whenever the phone's YUV stream reaches that frame rate at that size; else 1920x1080, the same width
     with the top and bottom cut off (`frameSize`; the text under the buttons says what this phone gives).
     Edge 60 Pro: 1440 at 30 (73 x 58 deg), only 1080 at 60 (73 x 45 deg). Moto G57 Power: 1440 at both
     (68.5 x 54 deg; measured 60.0 fps, 5.1 ms per frame, 26 Nov). Same width, so the same pixels per degree
     and marker detail. A calibration is for one lens and size: calibrations made in the app record the camera
     (`"camera"` in calib.json; older files count as the main camera), and the app does not use one taken
     with another lens or size and says so. At 60 a marker is found and its ID locked in half the time (the
     tracker needs the same number of reads), and each frame has 16.7 ms; it costs more heat (below). The
     tracker's time limits (clutter veto, lost-marker search, ID lock timeout) are scaled so they last as long
     in seconds; at 30 fps nothing changes (`Settings.forFps`).
   - **Exposure, ISO**: manual; must be shorter than one frame; <= 6 ms keeps a 1 m/s marker sharp. Raise ISO if the markers are dark.
   - **Colour check**: rejects red / blue look-alikes of our markers (U/V planes). Not yet tried on real
     colour frames; turn it off if real markers are rejected.
3. **Start**. The status line shows fps, tracker ms per frame (mean and max), packets sent and the thermal
   headroom (1.0 = the phone starts throttling). The table lists each published marker: ID (green =
   trusted, orange = still voting), x y z in metres, yaw.
4. **Preview** shows a small grey copy of the frame, upright as the phone's camera app shows it with the phone held
   upright (the sensor is mounted turned 90 deg; `Upright.kt` turns the picture, the tracker still works in sensor
   pixels and the packets' `px` are sensor pixels). Circles, heading arrows and IDs. It keeps the
   screen on and costs heat: use it to aim, then switch it off. Tracking goes on with the screen off.
   **Stream** shows the same preview in a browser on another device (see "Watching the preview on another device").
5. On the laptop: `python tools/listen.py` (or the flight stack itself on 8766).

### Sending over Wi-Fi

1. Phone and receiving computer (laptop or arena PC) on the **same Wi-Fi**. Not campus Wi-Fi (eduroam, the
   institute network): it usually blocks devices from reaching each other. The arena router or the phone's
   hotspot work (the hotspot adds heat).
2. Read the computer's IP in its Wi-Fi details (Windows `ipconfig`, IPv4 under Wi-Fi; Linux `hostname -I`).
3. Put it in **Computer IP**, Pose port 8766, Start. The USB cable is not needed.
4. Windows: allow Python through the firewall when asked (private networks), or nothing arrives.
5. Check with `python tools/listen.py` on the computer (flight stack stopped: both use 8766), then run the
   flight stack.

Only the USB-tethering link has been tested so far; the first Wi-Fi run should note `listen.py`'s delay and
loss.

### Watching the preview on another device (Stream)

**Stream** (next to Preview) shows the preview on any other device on the same network, in a browser: the same
picture as the phone's Preview (grey frame, circles, heading arrows, IDs, drawn by the same code at the same size).

1. Phone and the other device (laptop, tablet, another phone) on the same Wi-Fi (or the phone's hotspot; same
   rules as "Sending over Wi-Fi": campus Wi-Fi usually blocks it).
2. Tap **Stream**. The line under the buttons shows the address, e.g. `http://192.168.1.23:8080/   (wlan0)`
   (`wlan0` = Wi-Fi, `ap0` / `swlan0` = the phone's hotspot, `rndis0` = USB tethering), and how many are watching.
3. Open that address in a browser on the other device. `/stream` is the bare MJPEG stream (VLC, `ffplay`,
   OpenCV `cv2.VideoCapture("http://.../stream")`), `/frame.jpg` one picture.

Stream is on its own: it works whether or not Preview is on, with the screen off and the app in the background
(tracking keeps running), and before Start (it says "not tracking"). It costs nothing while nobody watches: the
tracker makes preview frames only when the screen's Preview is on or a viewer is connected, and the JPEGs are made
on their own thread, never on the tracking thread. With a viewer: one JPEG per preview frame (every 3rd camera
frame: 10/s at 30 fps, 20/s at 60 fps, ~50-100 kB each, about 1 MB/s), which costs some heat: check the headroom.
On a laptop without Wi-Fi: USB tethering and the `rndis0` address, or `adb forward tcp:8080 tcp:8080` and
`http://localhost:8080/`. Tap Stream again to stop it.

### Calibration

Without one, positions come from the pinhole model (field of view + height), so they are approximate.

World axes without a floor pose: the camera looks straight down from the camera height, x to the right and y
up on the upright preview, z up, yaw 0 along +x. (Before 26 Nov they followed the sideways sensor image:
a point that read (x, y) then reads (y, -x) now, and yaw is 90 deg less.) A loaded floor pose (R_wc) brings its own axes and is used as is.

**Level from gravity** (Settings, on by default; only without a floor pose): the camera is rarely exactly
straight down, and every degree of tilt moves x, y by ~3.5 cm at 2 m (more towards the edges). The app averages
the accelerometer (plain mean for 2 s, then a ~4 s low-pass) and, once a second, rebuilds the camera's orientation
from it when it changed by more than 0.02 deg: world z truly up, x the upright picture's right edge laid level,
origin the floor point straight under the camera. The status line shows the measured tilt. Beyond 45 deg the
camera is not looking at the floor (phone on its back, held up): the app says so and uses straight down. This matters
because the flight stack positions drones from the published `ray` (cut at its own smoothed height), and the
ray is turned into the world with this orientation. Not corrected: the camera module's own mounting error
inside the phone (Android reports none; typically a few tenths of a degree), and the camera height, which
is still the typed value. Checked with unit tests (`LevelTest`: a tilted camera's floor points come back exact,
straight-down is centimetres off); not yet measured against known floor positions.

**In the app** (no laptop needed): Settings > Calibration > **Load file**, and pick the file on the phone
(Downloads, a WhatsApp or Drive file, ...). It reads:
- the `.npz` from `phone_stream/calib_phone.py` (lens: K, D, model standard / rational / fisheye, size, and the
  phone and fps it was taken with),
- a `floor_pose.npz` (R_wc, cam_pos: where the camera is above the floor),
- or a `calib.json` from `tools/calib_to_json.py`.

Load the lens file and the floor file one after the other: each replaces only its own part. The screen shows
fx, fy, cx, cy, the distortion terms, the image size and the floor pose, with a warning in orange when the file
was taken on another phone, at another fps than the app's 30, or for another image size (then it is not used).
**Clear** goes back to the pinhole model. A new calibration is used from the next Start; the status line then
says "calibrated lens (...)" and "floor pose".

**With adb** (same result):

```bash
python tools/calib_to_json.py <phone>_calib.npz --floor floor_pose.npz -o calib.json
adb push calib.json /sdcard/Android/data/com.corona.shapecam/files/calib.json
```

The reader is `CalibImport.kt` (plain Kotlin: npz/npy, json). Its unit test runs on the laptop:
`JAVA_HOME=~/android-tools/jdk17 ./gradlew testReleaseUnitTest` (files from `tools/make_calib_fixtures.py`:
the same layouts as the real files, made-up numbers).

## Yaw of the shape markers: the front vote

On the 26-27 Nov flights the yaw was right to ~0.1 deg when right, but 2-6 % of in-air readings were 105-140 deg off
at full confidence (`../shape_markers/yaw_analysis_20261127`): a dark spot beside the card (rear arms, spinning props)
or the outline's own corner was taken for the front dot. The older heading checks hold back a heading far from the
tracked one until it has agreed with itself for 0.5 s; but if the track starts on a wrong heading, the right one is
held back instead (2 Dec 05:56: a marker stayed flipped for 3 s+), and ~5 % of frames lose their yaw.

The front vote reads the heading from each frame on its own, from what is printed on the card:

1. Directions tried: the dark spots on the circle the dot lies on (48 samples at 1.3 R round the centre), the
   dot blobs, and for the triangle, square, pentagon and cross the outline's corner directions (its fold).
2. Each direction is scored: the dot (5 samples at 1.3 R) must be dark, and the card must be white on **both**
   sides of it at 0.35, 0.6 and 0.85 R across the radial line. Score = min(darkness, whiteness of the weaker side).
   The card is 2.16 R wide at the dot, so the real dot has 0.85 R of white either side; a prop, arm or corner
   beside the card (all of them near the card's corners) does not.
3. A polygon's dot must lie on one of its corner directions (within 0.2 rad).
4. Best direction: flown on its own (`yaw_conf` = 0.5 + its lead, >= 0.5) when it scores >= 0.4 and leads every
   other direction more than 0.5 rad away by >= 0.1 and >= 40 % of its own score. Otherwise a direction scoring
   >= 0.2 is flown (at 0.5) only if it continues the tracked heading (20 deg + 3 deg per frame since the last one);
   else the yaw goes out at 0.3 (not flown). The tracked heading only ever comes from flown readings, and a clear
   vote is taken whatever the track said before, so a wrong heading cannot stick.
5. Bearing: from the dot's dark centroid (5 x 5 samples over +-0.22 R): about half the error of the blob centre.

Same code in `shape_tracker.py` (`Settings(yaw_vote=True)`, `front_vote`) and the app (`frontVote`, `Settings.yawVote`);
`FrontVoteTest` checks they agree on 60 rendered crops (scores to 1e-3, bearings to 1e-4 rad). Cost: ~70 samples
per marker per frame, nothing next to the rest of the tracker. Results: see Testing.

## AprilTag mode

Settings > Markers > **AprilTag**. Its own pipeline, plain Kotlin on the camera's luma bytes (no OpenCV call, no
copy into a Mat):

1. **New tags** (`QuadFinder`): one horizontal stripe of the frame per frame (4 stripes), at half resolution
   when the farthest tag still has >= 3 px cells. Black / white from each pixel's 3 x 3 tile neighbourhood
   (half-way between the darkest and lightest grey there; flat areas are white), black regions by union-find,
   and for each region of tag size its corners from its extreme pixels in 16 directions.
2. **Edges** (`refineQuad`): along each side, the steepest dark-to-light rise of the grey profile across it (the
   black border meeting the white margin), on the full-resolution frame; a straight line through those points;
   corners where the lines cross. Sub-pixel, from ~100 points per tag.
3. **Bits** (`readTag`): every cell sampled through the corners' homography, threshold half-way between the
   border and the light cells; border >= 85 % dark, margin >= 60 % light; the word against the family in its
   four rotations (36h11: up to 2 bit errors of a minimum distance of 11; 25h9: 1; 16h5: 0). The rotation gives
   the tag's own corner order, so the heading has no ambiguity.
4. **Following** (`TagTracker`), as the shape tracker does:
   - **Each frame:** a tag found once is not searched for again. Its corners move on by its velocity, the four
     edges are found again within a few pixels (the line fit drops outliers from the median residual, so a bar or
     shadow across a side does not pull it), and the bits are re-read against the tag's own code. Up to 4 bit
     errors are accepted there (`knownMaxErr`; a random word is within 4 bits of one given code ~1 in a million),
     so a few covered cells do not lose it. ~0.05 ms a tag.
   - **When the edges are not where expected:** the quad finder on a window round the prediction, as big as the
     tag may have moved: `maxSpeed` (2 m/s) while its velocity is not known yet, like the shape tracker's slack.
   - **Velocity:** measured at every find, the search's too, and kept across finds. The earlier AprilTag tracker wiped it at every search
     find and its window ignored how far a tag may have moved, so a tag first found at speed was never followed:
     at ~1 m/s it was only seen when the search stripe passed over it.
   - **Lost tags ("ghosts"):** a tag lost for more than 5 frames is looked for round where it was last seen for
     30 frames, fleet tags every 4th frame after that, for good. Found again, it is published on that frame.
   - **Back at the frame edge:** in fleet mode, every 2nd search frame while a fleet tag that was seen is
     missing, the four bands along the frame's edges are searched instead of a stripe.
   - **Search:** a tag counts as followed only when it was found in this frame, so in fleet mode the search
     starts again as soon as one goes missing. Once every fleet tag is followed it stops altogether; otherwise
     one stripe every 4 frames.
   - **Height gate:** new tags must be at a plausible height (`Locator.heightGate`, as the shape markers).

   Same-simulator comparison with the shape markers: `~/shapecam_marker_comparison_20261205.md` (local).
   - **Left the frame and came back:** 98.2 % found while in view (earlier AprilTag tracker: 67.8 %, shape: 98.6 %), published at most
     5 frames after being back (earlier: 35, shape: 7).
   - **Limits that remain:** at 2 m/s with 6 ms exposure the tag smears 1.4 cells and its bits cannot be read
     (68 %, shape 96 %; use a shorter exposure). A tag with something lying across it is not *found* in the first
     place: the quad finder works on dark regions, and the bar joins the tag's region. Once followed, a covering
     is ridden out.
5. **Pose** (`locateTag`), closed form for a level tag: the corners' rays cut a level plane λ below the camera;
   λ is the least-squares fit of the four sides and two diagonals to the printed size; centre = the diagonals'
   crossing on that plane; yaw from the front (bottom edge -> top edge) averaged with the left -> right edge
   turned 90 deg, every corner counting. No PnP, no iteration, no flip ambiguity. Same world frame, packet and
   yaw convention as the shape markers (`kind: "apriltag"`, `tag` = the tag ID, `r_px` = half the side).

Settings: **Tag family** (36h11 by default: 587 IDs, the most robust code; 25h9 and 16h5 have bigger cells
for the same size, but weaker codes) and **Tag size** = the black square's side in mm. Print with
`python tools/make_tag_sheet.py --size 60` (A4 PDF, exact at 100 %, white margin 1.5 cells, "front = top edge"):
mount each tag with its **top edge towards the drone's nose**. The white margin must go all round (at least one
cell): the detector needs the black border to meet white paper.

## Trajectory (setpoints from the phone)

The **Trajectory** tab turns the camera's poses into formation setpoints and streams them to the laptop. The phone
does not fly anything itself: whatever receives the setpoints (flight stack, onboard controller) does takeoff and
landing, and decides what to do if setpoints stop. Not yet consumed by anything in the repo.

1. Camera tab: Fleet **On** with the IDs of the drones flying, **Start**.
2. Trajectory tab: **Drones** = how many fly. This fills in spacing, radius and phase step for that number (below);
   edit them after if needed. Run needs exactly that many Fleet IDs, all trusted in view.
3. **Formation**: Line or Circle, and its numbers. **Centre on drones** puts the centre at the drones' mean position.
   The drawing at the top of the tab follows the numbers as they are typed: seen from above (world x right, y up:
   the upright preview's way round when the camera looks straight down), the slots numbered with their yaw, the centre,
   a 0.5 m grid and the fleet drones the camera sees now (filled, with IDs); below it the wave, z against position
   along the line or round the circle, animated at its frequency. While running it shows the setpoints sent (green).
4. **Setpoint rate** 30 or 60 Hz. The setpoints go to the Camera tab's Computer IP and Setpoint port (default 8771).
5. **Run**. The plan starts from where the camera sees each drone (mean of its last 0.5 s):
   `assemble` (one shared min-jerk move into the slots, >= 4 s) -> `hold` -> `wave` (amplitude ramps in, the cycles,
   ramps out) -> `after` (still at the slots, until End). **Hold** freezes every drone at its setpoint of that moment
   (velocity 0) and keeps sending it; **End** stops sending.

The maths is `swarm/swarm/formation.py`'s, ported: slots, squared-distance Hungarian assignment (CAPT), one min-jerk
time scaling for the assembly, vertical wave `z = height + A e(t) sin(2 pi f t - phase_k)` with min-jerk ramps.
Line: `phase_k = k * phase step` (360/N: one wavelength along the line). Circle: `phase_k = crests * 2 pi k / N`.
`TrajectoryTest` compares it with formation.py itself on three cases (`tools/make_traj_fixture.py`, which also runs
main's validator on them): largest difference 1e-16 in position, velocity and acceleration.

**Defaults for N drones** (`defaultsFor`), from `swarm/config/flight.yaml` `mission` and `swarm/swarm/validator.py`:
height 1.0 m, line spacing 0.7 m, circle radius the smallest 5 cm step with neighbours >= 0.7 m apart (2: 0.35,
3: 0.45, 4: 0.50, 5: 0.60, 6: 0.70 ... 10: 1.15 m; flight.yaml's fixed 0.7 m is for 4 drones under the D455 and
the phone sees less), phase step 360/N, 1 crest, wave 0.15 m at 0.2 Hz, 2 cycles, ramps of half a cycle, hold 1 s.

**Refused** (with the reason and the number that would work; nothing is stretched behind your back), the
validator's blocking checks with flight.yaml's limits:
- neighbours in formation under 0.70 m (`sep_warn` 0.6 + `tracking_margin` 0.1);
- any two drones under 0.50 m at any moment, assembly included (`sep_act` 0.4 + 0.1), sampled every 20 ms;
- wave faster than 0.30 m/s up or down (alt-hold limit, ramps included), lowest point under 0.40 m, highest point
  closer to the camera than Nearest marker;
- a fleet drone not trusted in view, or Drones different from the number of Fleet IDs.
The assembly is lengthened when a drone must change height (peak climb <= 0.30 m/s).

**Packet**, one JSON datagram per tick (`python tools/listen.py --port 8771` prints them):

```
{"v": 1, "type": "setpoints", "seq": int, "run": str (new for every Run), "m_sent": s (phone monotonic clock),
 "t_sent": s (phone wall clock), "rate_hz": 30|60, "formation": "line"|"circle",
 "segment": "assemble"|"hold"|"wave"|"after"|"held", "tau": s since Run, "t_end": s (end of the wave),
 "targets": [{"tag": marker ID, "slot": int, "xyz": [m], "vel": [m/s], "acc": [m/s^2], "yaw": rad (0 = +x)}],
 "src": "shape_cam_traj"}
```

`tag` is the same ID as the pose packets' `tag`. Positions are in the same world frame as the poses.

## Testing

All on a Motorola Edge 60 Pro (Android 17), release build, 21 Nov 2026.

### Parity: phone vs Python on identical frames

`tools/replay_parity.py` stores the frames once (gzip of raw grey frames), runs `shape_tracker.py` on the laptop
and the app's replay mode on the phone, and compares every published marker, frame by frame:

```bash
python tools/replay_parity.py make --calib camera_calib.npz --floor floor_pose.npz   # D455 files, see below
python tools/replay_parity.py phone      # pushes ~1.3 GB, runs on the phone (~2 min), pulls the output
python tools/replay_parity.py compare
```

| Clip | Frames | Same markers published on every frame | Markers (Python / phone) | Largest difference |
|---|---|---|---|---|
| D455 arena recording (`20261118_d455`), fleet off | 1323 | 1323 | 6206 / 6206 | 0.01 px (packet rounding); r, xyz, yaw 0 |
| same, fleet 1,3,4,5,6,7,8,9 | 1323 | 1323 | 6288 / 6288 | 0.01 px |
| simulated fly-out scene (the fleet test's), fleet off | 343 | 343 | 1260 / 1260 | 0 |
| same, fleet 0,1,2,3 | 343 | 343 | 1257 / 1257 | 0 |

The D455 clip used the team's D455 calibration (5-term lens model, floor pose and
height gate), so the phone's `undistortPointsIter` path and `calib.json` loading are covered too.

### Live, on the phone's own camera (printed markers on a cluttered desk, phone hand-held 0.2-1 m above)

Packets sent over the phone's USB tethering to the laptop (`tools/listen.py`; the laptop had no Wi-Fi, so the
Wi-Fi path itself is untested, same UDP code).

| | Result |
|---|---|
| Frame rate | 29.6-29.9 fps at 1920x1080 (manual 6 ms, ISO 800) |
| Packets | 6901 received over 3 runs (~4 min), **0 lost** |
| Tracker time per frame | 7.5-11.2 ms mean, max 15-34 ms |
| Thermal headroom | 0.63 -> 0.67 after a few minutes (1.0 = throttling), phone charging and playing music |
| IDs | 4, 5, 6, 7 of the sheet all found and trusted (conf 1.00), heading arrows on the dots |
| Screen off | ~30 s screen off: 30 packets/s and the service running throughout |
| Fleet 4, 5 | only 4 and 5 published (6 and 7 in view); 5 left the frame 8 times (2-65 frames out) and was published **trusted on its first frame back** every time |

### 60 fps, live (same phone and desk, phone charging, preview on, 21 Nov)

| | 30 fps (earlier run) | 60 fps |
|---|---|---|
| Frames delivered | 29.8 fps | **60.0 fps** (camera reports the fixed 60-60 range at 1920x1080) |
| Packets at the laptop | 30/s, 0 lost | 11 836 in 197 s = 59.9/s, **0 lost** |
| Tracker per frame, 4 markers in view | 7.5-11.2 ms | 6.1 ms mean, max 12.7 ms (budget 16.7) |
| Thermal headroom | 0.63-0.67 | 0.72 at start -> **0.81 after ~3 min** |
| Skin / battery temperature | | 38.5 -> 41.0 C / 35 -> 36.9 C; Android thermal status 1 (light) |

With the screen on (preview) 60 fps heats faster: headroom rose by ~0.1 in 3 minutes (1.0 = the phone
throttles itself).

**10 minutes at 60 fps, screen off** (21 Nov, phone pointed at the sheet, plugged in and charging at 100 %,
started warm from the run above):

| | Result |
|---|---|
| Packets | 35 956 in 10.1 min = 59.4/s, **0 lost** |
| Dropped camera frames (gap > 25 ms) | 124 of 35 955 (0.34 %), most when the screen turned off |
| Markers | IDs 4-7 trusted in 100 % of packets |
| Phone delay, start of exposure -> packet sent | median 49.5 ms, p99 70 ms |
| Skin temperature | 39.8 C -> 40.2 C (screen off) -> 41.6 C at 10 min, rise slowing (~0.15 C/min at the end) |
| Battery temperature | 37.0 -> 38.9 C |
| Android thermal status | 1 (light) throughout; never 2 (moderate); throttling starts at 3 |

No heating problem over 10 minutes with the screen off. Still rising slowly at the end: for longer missions run
20-30 minutes to see where it levels off. The app does not step down by itself yet.

### Profile (replay on the phone, warmed up, D455 clip, 12 ms per frame)

`findContours` 3.8 ms and the hole loop 3.8 ms, shape classifier 1.5, threshold 1.4, copies 0.8; nothing else
above 0.5 ms. About 13 small windows per frame, each a few OpenCV calls through the Java bindings
(`findContours` makes one Java object per contour). The Python reference on the laptop takes 3-8 ms on the same
frames. Profiling is on only in replay mode (`vision/Prof.kt`).

### Front vote and AprilTag mode (laptop only, 2 Dec)

Not yet run on a phone or flown. What was checked on the laptop:

**Front vote**, `../shape_markers/yaw_bench.py` (simulated drones with Pluto-like bodies and props, every ID,
1.6-3.5 m, 60 fps; decoys = dark spots beside the card 105-140 deg from the front, as on 27 Nov, plus blockers
merging the dot; 5 ID rotations x 300 frames per distance), all IDs together:

| Decoys | Yaw | Yaw sent | Wrong (> 10 deg) | Wrong runs >= 8 frames | Median error |
|---|---|---|---|---|---|
| none | no checks | 98-100 % | 0-0.01 % | 0 | 0.07-0.31 deg |
| none | older checks | 98-100 % | 0 % | 0 | 0.07-0.31 deg |
| none | front vote | 98-100 % | 0 % | 0 | 0.06-0.10 deg |
| on | no checks | 97-100 % | 7.7-8.4 % | 38-46 | 0.07-0.31 deg |
| on | older checks | 92-95 % | 0.02 % | 0 | 0.07-0.30 deg |
| on | front vote | 98-100 % | 0 % | 0 | 0.06-0.11 deg |

With decoys on a light drone body (`--hard`: each decoy on a white patch 1.0 R wide, which often also covers the
real dot): yaw sent 86-89 % for all three; wrong 0.02 % (no checks), 0 % (older checks), 0-0.01 % (front vote); no wrong
run of 8+ frames for any; median error as above. A dark spot on wide white card at the dot's distance is a perfect
look-alike of the dot, so no test of the card can reject it: this case is decided by the tracked heading.

**Front vote on real frames**, `../shape_markers/yaw_d455.py` (the 18 Nov D455 recording: printed sheets, no
drones or props; sheet 4-7 waved by hand, 8-9 and the floor markers 1, 3 still; "wrong" = > 10 deg from the
mean of the other markers on the sheet, so one bad reading also flags its sheet-mates):

| ID | Yaws sent: no checks / older checks / front vote | Own error sd, deg | Wrong |
|---|---|---|---|
| 1 triangle (floor, R ~14 px) | 123 / 123 / **184** | 0.13 / 0.13 / 0.19 | 0 / 0 / 0 |
| 3 pentagon (floor, R ~14 px) | 0 / 0 / **184** | - / - / 0.35 | - / - / 0 |
| 4 cross (moving sheet) | 523 / 512 / **406** | 0.45 / 0.34 / 0.94 | 0 / 0 / 0.3 % |
| 5 circle +in | 738 / 715 / 760 | 1.26 / 1.17 / 1.38 | 0 / 0 / 0.6 % |
| 6 triangle +in | 709 / 706 / 703 | 1.05 / 1.08 / 1.07 | 0 / 0 / 0.7 % |
| 7 square +in | 603 / 589 / 601 | 1.49 / 1.46 / 1.52 | 0.2 / 0.2 / 0.8 % |
| 8, 9 (still pair) | 732, 501 / 723, 501 / 732, 501 | 0.36 / 0.36 / 0.32 | |

The front vote gives the far floor markers a yaw (the older checks: none for the pentagon), keeps the others' count except the
waved cross (-20 %: a motion-blurred dot is too faint to be flown on its own), and is slightly noisier on the waved
sheet. Its "wrong" readings are 4 frames of one fast wave (frames 95-99 and 198): ID 7 read 90 deg off with a
clear vote, which flags its sheet-mates too. On this sheet every card has the next card's printed dot 1.3 R
behind it and its neighbours' cards beside it (a perfect decoy no drone carries), so the sheet is harder than
flight here; but these are real misreads and the first flights with `YAW=cam` should log them.

**AprilTag**, `TagPipelineTest` (rendered 1920x1080 frames, 73 deg, camera 2.7 m up, 60 mm tags on white cards on
dark drone bodies, heights 0-1.5 m, any yaw, 4x4 supersampling, noise; tags hidden behind another in the picture
not counted):

| Case | Found | Wrong ID / false tags | Position error median / p95 | Yaw error median / p95 | ms per frame (laptop JVM) median / p95 |
|---|---|---|---|---|---|
| 36h11, 8 still | 100 % | 0 / 0 | 0.3 / 5.8 mm | 0.02 / 0.17 deg | 0.6 / 2.7 |
| 36h11, 8 moving to 0.8 m/s, turning, 60 fps | 99.5 % | 0 / 0 | 0.2 / 1.8 mm | 0.03 / 0.12 deg | 1.4 / 4.9 |
| 25h9, 6 moving | 98.8 % | 0 / 0 | 0.4 / 2.3 mm | 0.03 / 0.18 deg | 0.8 / 2.6 |
| 16h5, 6 moving | 100 % | 0 / 0 | 0.4 / 2.8 mm | 0.03 / 0.16 deg | 0.5 / 2.5 |
| 36h11, 4 still + 40 dark squares and bars | 100 % | 0 / 0 | 0.2 / 9.1 mm | 0.02 / 0.04 deg | 0.3 / 4.3 |

`TagTimingTest`: following 8 tags with fleet mode on (no search) takes 0.32 ms a frame on the laptop's JVM
(~0.04 ms a tag); one search stripe (960 x 150 shrunk) 1.5-4 ms. The shape tracker takes 6-15 ms a frame on the
phone (Profile, above). A phone runs plain Kotlin a few times slower than this laptop, so expect ~1-2 ms a frame
in AprilTag mode once all tags are followed: to be measured on the phone. Synthetic frames are cleaner than real
ones (no motion blur, no prop shadows): the first real test is a sheet of tags under the arena camera.

## Not done yet

- **On a phone**: build, Start in both modes, check the fps, ms per frame and headroom in AprilTag mode against
  Shape mode, and the yaw table against the real headings. Then a hover with `YAW=cam`.

- **Speed**: 8-15 ms per frame with worst frames 25-45 ms (replay) is inside a 33 ms frame, but it costs CPU
  and heat. Next step if it matters: move `detectRegion` to C++ (NDK, OpenCV's native library from the same AAR).
- **No calibration of this phone yet**: positions use the pinhole model. Calibrate with
  `phone_stream/calib_phone.py` (team repository) at the **same** camera settings as this app
  (1080p **30** fps; `phone_stream` records at 60, which may be a different sensor mode), then `calib_to_json.py`.
- **Thermal step-down**: the headroom is shown but the app does not slow itself down when it rises (at 60 fps
  it reached 0.81 in 3 minutes). A step-down to 30 fps above ~0.9 would be the next safety feature.
- **Seen in the live test, from the Python reference (not the port)**:
  - Yaw at very close range: a front dot larger than 80 contour points (marker under ~0.65 m from the lens) is
    not taken as a dot, so the yaw falls back to the weak dip (`yaw_conf` 0.3, shown as "-"). Not an issue at 3 m.
  - A cross-shaped object in a cluttered background read as a second ID 4 for ~7 s; the clash made the real 4
    trusted only on every other frame. Not analysed: the app cannot record frames yet.
  - Markers right at the frame edge flicker in and out (`edge_margin` 1.6 R); with fleet on they come back trusted.
- **Wi-Fi**: only the USB-tethering link was tested.
- **Colour check** ran live (on by default) without rejecting real markers; red / blue look-alikes were not tried.
