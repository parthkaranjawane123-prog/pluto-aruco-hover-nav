package com.corona.shapecam

import android.app.Notification
import android.app.NotificationChannel
import android.app.NotificationManager
import android.app.PendingIntent
import android.app.Service
import android.content.Context
import android.content.Intent
import android.content.pm.ServiceInfo
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.media.Image
import android.os.Build
import android.os.IBinder
import android.os.PowerManager
import android.os.SystemClock
import com.corona.shapecam.tag.TagSettings
import com.corona.shapecam.tag.TagTracker
import com.corona.shapecam.tag.tagEntries
import com.corona.shapecam.tag.forFps as tagForFps
import com.corona.shapecam.traj.PlanError
import com.corona.shapecam.traj.buildPlan
import com.corona.shapecam.vision.Chroma
import com.corona.shapecam.vision.Frame
import com.corona.shapecam.vision.Gray
import com.corona.shapecam.vision.Locator
import com.corona.shapecam.vision.Settings
import com.corona.shapecam.vision.ShapeTracker
import com.corona.shapecam.vision.forFps
import com.corona.shapecam.vision.markerEntries
import org.json.JSONArray
import org.json.JSONObject
import org.opencv.android.OpenCVLoader
import org.opencv.core.CvType
import org.opencv.core.Mat
import java.io.File

class Status(
    val running: Boolean,
    val fps: Double = 0.0,
    val msMean: Double = 0.0,
    val msMax: Double = 0.0,
    val sent: Long = 0,
    val headroom: Float = Float.NaN,
    val camera: String = "",
    val locator: String = "",
    val fleet: String = "",
    val markers: JSONArray = JSONArray(),
    val error: String? = null,
)

class PreviewFrame(val w: Int, val h: Int, val scale: Int, val argb: IntArray, val markers: JSONArray, val dots: List<DoubleArray?>,
                   val up: Upright)

class TrackerService : Service() {
    private var camera: CameraController? = null
    private var tracker: ShapeTracker? = null
    private var tagTracker: TagTracker? = null
    private var locator: Locator? = null
    private var pub: Publisher? = null
    private var prefs = Prefs()
    private var wake: PowerManager.WakeLock? = null
    private var mat: Mat? = null
    private var buf = ByteArray(0)
    private var up = Upright(0, 1, 1)
    private var pick: CamChoice? = null
    private var locNote = ""
    private var baseJson: JSONObject? = null
    private var w0 = 0; private var h0 = 0
    private var tiltNote = ""
    private var levelUsed: DoubleArray? = null
    private var sensors: SensorManager? = null
    private val gLock = Any()
    private val gAvg = DoubleArray(3)
    private var gN = 0
    private val gListener = object : SensorEventListener {
        override fun onSensorChanged(e: SensorEvent) {
            synchronized(gLock) {
                gN++
                val k = maxOf(1.0 / gN, 1.0 / 200)
                for (i in 0..2) gAvg[i] += k * (e.values[i] - gAvg[i])
            }
        }
        override fun onAccuracyChanged(s: Sensor?, a: Int) {}
    }
    private var tStats = 0L
    private var nFrames = 0
    private var msSum = 0.0
    private var msMax = 0.0
    private var headroom = Float.NaN
    private val recent = HashMap<Int, ArrayDeque<Pair<Long, DoubleArray>>>()

    override fun onBind(intent: Intent?): IBinder? = null

    override fun onStartCommand(intent: Intent?, flags: Int, startId: Int): Int {
        if (intent?.action == ACTION_STOP) { stopSelf(); return START_NOT_STICKY }
        startInForeground()
        if (camera != null) return START_NOT_STICKY
        instance = this
        OpenCVLoader.initLocal()
        prefs = Prefs.load(this)
        wake = (getSystemService(Context.POWER_SERVICE) as PowerManager)
            .newWakeLock(PowerManager.PARTIAL_WAKE_LOCK, "shapecam:track").apply { acquire() }
        if (prefs.levelGravity) {
            sensors = getSystemService(Context.SENSOR_SERVICE) as SensorManager
            sensors?.getDefaultSensor(Sensor.TYPE_ACCELEROMETER)?.let { sensors?.registerListener(gListener, it, SensorManager.SENSOR_DELAY_GAME) }
                ?: run { tiltNote = ", no accelerometer: straight down" }
        }
        status = Status(true, fleet = fleetText())
        camera = CameraController(this, ::onImage) { msg -> status = copyStatus(error = msg) }.also {
            val c = pickCamera(it.manager, prefs.fps, prefs.widestLens)
            if (c == null) { status = copyStatus(error = "no back camera"); return START_NOT_STICKY }
            pick = c
            it.open(camConfig(c, prefs))
        }
        return START_NOT_STICKY
    }

    private fun fleetText() = if (prefs.fleet.isEmpty()) "off" else prefs.fleet.sorted().joinToString(",")

    private fun startInForeground() {
        val nm = getSystemService(NotificationManager::class.java)
        nm.createNotificationChannel(NotificationChannel(CHANNEL, "Tracking", NotificationManager.IMPORTANCE_LOW))
        val open = PendingIntent.getActivity(this, 0, Intent(this, MainActivity::class.java), PendingIntent.FLAG_IMMUTABLE)
        val n = Notification.Builder(this, CHANNEL).setContentTitle("Shape Cam").setContentText("Tracking markers")
            .setSmallIcon(android.R.drawable.ic_menu_camera).setContentIntent(open).setOngoing(true).build()
        if (Build.VERSION.SDK_INT >= 30) startForeground(1, n, ServiceInfo.FOREGROUND_SERVICE_TYPE_CAMERA)
        else startForeground(1, n)
    }

    private fun setup(w: Int, h: Int) {
        val f = File(getExternalFilesDir(null), "calib.json")
        var file: CalibImport.Calib? = null
        if (f.exists()) {
            try { file = CalibImport.fromJsonText(f.readText()) } catch (e: Exception) { locNote = "calib.json unreadable: ${e.message}; " }
        }
        var lens: CalibImport.Calib? = null
        val lensNote: String
        val sz = file?.size
        val camId = pick?.id ?: "0"
        val mainId = camera?.let { try { backCameraId(it.manager) } catch (e: Exception) { null } } ?: "0"
        val fileCam = file?.camera ?: mainId
        if (file != null && file.hasLens && (sz == null || (sz[0] == w && sz[1] == h)) && fileCam == camId) {
            lens = file; lensNote = "calibrated lens (${file.model ?: "standard"})"
        } else {
            if (file != null && file.hasLens) locNote += if (fileCam != camId) "calibration is for camera $fileCam, not $camId: not used; "
                else "calibration is for ${sz!![0]}x${sz[1]}, not ${w}x$h: not used; "
            lens = camera?.let { factoryCalib(it.manager, camId, w, h) }
            lensNote = if (lens != null) "factory lens (nominal)" else "pinhole ${prefs.hfovDeg} deg"
        }
        val floor = file?.takeIf { it.hasFloor }
        val both = CalibImport.merge(lens, floor ?: CalibImport.Calib())
        up = Upright(camera?.sensorRotation(camId) ?: 0, w, h)
        val down = Locator.DOWN
        val loc = if (both.hasLens || both.hasFloor)
            Locator.fromJson(JSONObject(CalibImport.toJson(both)), prefs.camHeightM, w, h, prefs.hfovDeg, down)
            else Locator.pinhole(w, h, prefs.hfovDeg, prefs.camHeightM, down)
        locNote += lensNote + if (floor != null) ", floor pose" else ", camera ${prefs.camHeightM} m up"
        if (floor == null && sensors != null) { baseJson = JSONObject(CalibImport.toJson(lens ?: CalibImport.Calib())); w0 = w; h0 = h }
        else if (floor != null) { sensors?.unregisterListener(gListener); sensors = null; tiltNote = "" }
        else if (tiltNote.isEmpty()) tiltNote = ", straight down (level from gravity off)"
        locator = loc
        if (prefs.apriltag) {
            val far = minOf(prefs.maxDistM, loc.camPos[2] + 0.3)
            val ts = TagSettings(family = prefs.tagFamily, tagMm = prefs.tagMm, minDistM = prefs.minDistM,
                maxDistM = maxOf(far, prefs.minDistM + 0.1), fleet = prefs.fleet).tagForFps(prefs.fps.toDouble())
            tagTracker = TagTracker(w, h, loc.f, ts).also { it.plausible = loc.heightGate(prefs.tagMm / 2000.0) }
        } else {
            val s = Settings(markerMm = prefs.markerMm, minDistM = prefs.minDistM, maxDistM = prefs.maxDistM,
                fleet = prefs.fleet, yawVote = prefs.yawVote).forFps(prefs.fps.toDouble())
            tracker = ShapeTracker(w, h, loc.f, s).also { it.plausible = loc.heightGate(prefs.markerMm / 2000.0) }
            mat = Mat(h, w, CvType.CV_8UC1)
        }
        buf = ByteArray(w * h)
        pub = try { Publisher(prefs.host, prefs.port) } catch (e: Exception) { status = copyStatus(error = "publisher: ${e.message}"); null }
        tStats = SystemClock.elapsedRealtime()
    }

    private fun onImage(img: Image) {
        val w = img.width; val h = img.height
        if (tracker == null && tagTracker == null) setup(w, h)
        val tt = tagTracker
        if (tt != null) { onTags(img, tt); return }
        val tr = tracker!!; val loc = locator!!; val m = mat!!
        val t0 = System.nanoTime()
        val yp = img.planes[0]
        val yb = yp.buffer
        if (yp.rowStride == w) { yb.position(0); yb.get(buf, 0, w * h) }
        else for (y in 0 until h) { yb.position(y * yp.rowStride); yb.get(buf, y * w, w) }
        m.put(0, 0, buf)
        val chroma = if (prefs.colourCheck) {
            val u = img.planes[1]; val v = img.planes[2]
            Chroma(u.buffer, v.buffer, u.rowStride, u.pixelStride, w / 2, h / 2)
        } else null
        val tracks = tr.step(Frame(m, Gray(buf, 0, w, w, h), chroma))
        val rM = prefs.markerMm / 2000.0
        val ents = markerEntries(tr, loc, tracks, rM)
        pub?.send(tr.frame, img.timestamp, loc.camPos, ents)
        route = pub?.route?.label ?: ""
        remember(SystemClock.elapsedRealtimeNanos(), ents)
        val ms = (System.nanoTime() - t0) / 1e6
        nFrames++; msSum += ms; msMax = maxOf(msMax, ms)
        if (tr.frame % 3 == 0) showPreview(w, h, ents) { tracks.mapNotNull { it.det }.map { it.dot } }
        val now = SystemClock.elapsedRealtime()
        if (now - tStats >= 1000) {
            relevel()
            if (Build.VERSION.SDK_INT >= 30)
                headroom = (getSystemService(Context.POWER_SERVICE) as PowerManager).getThermalHeadroom(10)
            status = Status(true, fps = nFrames * 1000.0 / (now - tStats), msMean = msSum / nFrames, msMax = msMax,
                sent = pub?.sent ?: 0, headroom = headroom, camera = camera?.info ?: "", locator = locNote + tiltNote,
                fleet = fleetText(), markers = ents, error = pub?.lastError?.let { "send: $it" } ?: status?.error)
            tStats = now; nFrames = 0; msSum = 0.0; msMax = 0.0
        } else {
            status = copyStatus(markers = ents)
        }
    }

    private fun onTags(img: Image, tt: TagTracker) {
        val w = img.width; val h = img.height
        val loc = locator!!
        val t0 = System.nanoTime()
        val yp = img.planes[0]
        val yb = yp.buffer
        if (yp.rowStride == w) { yb.position(0); yb.get(buf, 0, w * h) }
        else for (y in 0 until h) { yb.position(y * yp.rowStride); yb.get(buf, y * w, w) }
        val tracks = tt.step(Gray(buf, 0, w, w, h))
        val fronts = ArrayList<DoubleArray?>(tracks.size)
        val ents = tagEntries(tt, loc, tracks, prefs.tagMm / 1000.0, fronts)
        pub?.send(tt.frame, img.timestamp, loc.camPos, ents)
        route = pub?.route?.label ?: ""
        remember(SystemClock.elapsedRealtimeNanos(), ents)
        val ms = (System.nanoTime() - t0) / 1e6
        nFrames++; msSum += ms; msMax = maxOf(msMax, ms)
        if (tt.frame % 3 == 0) showPreview(w, h, ents) { fronts }
        val now = SystemClock.elapsedRealtime()
        if (now - tStats >= 1000) {
            relevel()
            if (Build.VERSION.SDK_INT >= 30)
                headroom = (getSystemService(Context.POWER_SERVICE) as PowerManager).getThermalHeadroom(10)
            status = Status(true, fps = nFrames * 1000.0 / (now - tStats), msMean = msSum / nFrames, msMax = msMax,
                sent = pub?.sent ?: 0, headroom = headroom, camera = camera?.info ?: "",
                locator = "AprilTag ${tt.fam.name} ${prefs.tagMm} mm, search 1/${tt.searchStep}; " + locNote + tiltNote,
                fleet = fleetText(), markers = ents, error = pub?.lastError?.let { "send: $it" } ?: status?.error)
            tStats = now; nFrames = 0; msSum = 0.0; msMax = 0.0
        } else {
            status = copyStatus(markers = ents)
        }
    }

    private fun relevel() {
        val base = baseJson ?: return
        val g: DoubleArray; val n: Int
        synchronized(gLock) { g = gAvg.copyOf(); n = gN }
        if (n < 25) { tiltNote = ", measuring tilt"; return }
        val tilt = tiltDeg(g)
        if (!(tilt <= MAX_TILT_DEG)) {
            if (levelUsed != null) { rebuildDown(base); levelUsed = null }
            tiltNote = ", tilt %.0f deg: camera not looking down (straight down used)".format(tilt); return
        }
        val r = levelRwc(up, g) ?: run { tiltNote = ", tilt unusable: straight down"; return }
        val old = levelUsed
        if (old != null) {
            var t = 0.0; for (i in 0..8) t += old[i] * r[i]
            if (Math.toDegrees(Math.acos(((t - 1) / 2).coerceIn(-1.0, 1.0))) < 0.02) return
        }
        install(base, r)
        levelUsed = r
        tiltNote = ", tilt %.2f deg (gravity)".format(tilt)
    }

    private fun rebuildDown(base: JSONObject) = install(base, up.downRwc())

    private fun install(base: JSONObject, r: DoubleArray) {
        val j = JSONObject(base.toString())
        j.put("R_wc", JSONArray(r.toList()))
        j.put("cam_pos", JSONArray(listOf(0.0, 0.0, prefs.camHeightM)))
        locator = Locator.fromJson(j, prefs.camHeightM, w0, h0, prefs.hfovDeg)
    }

    private fun remember(tNs: Long, ents: JSONArray) {
        synchronized(recent) {
            for (i in 0 until ents.length()) {
                val m = ents.getJSONObject(i)
                if (m.getDouble("tag_conf") < TRUSTED) continue
                val a = m.getJSONArray("xyz")
                recent.getOrPut(m.getInt("tag")) { ArrayDeque() }.addLast(tNs to doubleArrayOf(a.getDouble(0), a.getDouble(1), a.getDouble(2)))
            }
            for (q in recent.values) while (q.isNotEmpty() && tNs - q.first().first > RECENT_NS) q.removeFirst()
        }
    }

    private fun meanPoses(ids: Collection<Int>): Map<Int, DoubleArray> {
        val now = SystemClock.elapsedRealtimeNanos()
        val out = HashMap<Int, DoubleArray>()
        synchronized(recent) {
            for (id in ids) {
                val q = recent[id]?.filter { now - it.first <= RECENT_NS } ?: continue
                if (q.size < MIN_SAMPLES) continue
                out[id] = DoubleArray(3) { d -> q.sumOf { it.second[d] } / q.size }
            }
        }
        return out
    }

    fun fleetPoses(): Map<Int, DoubleArray> = meanPoses(prefs.fleet)

    fun fleetInView(): Pair<List<Int>, List<Int>> {
        val f = prefs.fleet.sorted()
        return f to meanPoses(f).keys.sorted()
    }

    fun fleetCentre(): DoubleArray? {
        val m = meanPoses(prefs.fleet)
        if (m.isEmpty()) return null
        return doubleArrayOf(m.values.sumOf { it[0] } / m.size, m.values.sumOf { it[1] } / m.size)
    }

    fun startRun(tp: TrajPrefs): String? {
        if (runner != null) return "Already running"
        val fleet = prefs.fleet.sorted()
        if (fleet.isEmpty()) return "Switch Fleet on and pick the drones' IDs on the Camera tab (then Start again)"
        if (fleet.size != tp.drones)
            return "Drones is ${tp.drones}, but Fleet has ${fleet.size} IDs (${fleet.joinToString(", ")}): " +
                "pick ${tp.drones} on the Camera tab, or change Drones"
        val poses = meanPoses(fleet)
        val missing = fleet.filter { it !in poses }
        if (missing.isNotEmpty()) return "Not in view and trusted: ID ${missing.joinToString(", ")}"
        val camZ = locator?.camPos?.get(2) ?: prefs.camHeightM
        val plan = try { buildPlan(fleet, fleet.map { poses[it]!! }, tp.params, camZ - prefs.minDistM) }
            catch (e: PlanError) { return e.message }
        runner = SetpointSender(tp.host, tp.port, tp.rateHz, plan).also { it.start() }
        return null
    }

    fun holdRun() { runner?.hold() }

    fun endRun() { runner?.close(); runner = null }

    private inline fun showPreview(w: Int, h: Int, ents: JSONArray, dots: () -> List<DoubleArray?>) {
        val streaming = PreviewStream.wanted
        if (!previewWanted && !streaming) return
        val pv = makePreview(w, h, ents, dots())
        preview = pv
        if (streaming) PreviewStream.offer(pv)
    }

    private fun makePreview(w: Int, h: Int, ents: JSONArray, dots: List<DoubleArray?>): PreviewFrame {
        val sc = 4
        val pw = w / sc; val ph = h / sc
        val small = Upright(up.rot, pw, ph)
        val out = IntArray(pw * ph)
        val h0 = sc / 2 - 1
        for (y in 0 until ph) {
            val r0 = (y * sc + h0) * w; val r1 = r0 + w
            for (x in 0 until pw) {
                val c0 = x * sc + h0
                val g = ((buf[r0 + c0].toInt() and 0xFF) + (buf[r0 + c0 + 1].toInt() and 0xFF) +
                         (buf[r1 + c0].toInt() and 0xFF) + (buf[r1 + c0 + 1].toInt() and 0xFF)) shr 2
                out[small.index(x, y)] = (0xFF shl 24) or (g shl 16) or (g shl 8) or g
            }
        }
        return PreviewFrame(small.uw, small.uh, sc, out, ents, dots, up)
    }

    private fun copyStatus(markers: JSONArray? = null, error: String? = null): Status {
        val s = status ?: Status(true)
        return Status(s.running, s.fps, s.msMean, s.msMax, s.sent, s.headroom, s.camera, s.locator, s.fleet,
            markers ?: s.markers, error ?: s.error)
    }

    override fun onDestroy() {
        sensors?.unregisterListener(gListener)
        endRun()
        instance = null
        camera?.shutdown()
        camera = null
        pub?.close()
        wake?.let { if (it.isHeld) it.release() }
        status = Status(false)
        preview = null
        super.onDestroy()
    }

    companion object {
        @Volatile var route: String = ""
        const val CHANNEL = "tracking"
        const val ACTION_STOP = "stop"
        @Volatile var status: Status? = null
        @Volatile var preview: PreviewFrame? = null
        @Volatile var previewWanted = false
        @Volatile var instance: TrackerService? = null
        @Volatile var runner: SetpointSender? = null
        const val TRUSTED = 0.8
        const val RECENT_NS = 500_000_000L
        const val MIN_SAMPLES = 5
        const val MAX_TILT_DEG = 45.0
    }
}
