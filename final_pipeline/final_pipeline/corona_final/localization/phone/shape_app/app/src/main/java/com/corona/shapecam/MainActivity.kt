package com.corona.shapecam

import android.Manifest
import android.app.Activity
import android.content.Context
import android.content.Intent
import android.content.pm.PackageManager
import android.graphics.Bitmap
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.graphics.Rect
import android.graphics.RectF
import android.graphics.Typeface
import android.graphics.drawable.GradientDrawable
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.text.InputType
import android.util.Log
import android.util.TypedValue
import android.view.Gravity
import android.view.View
import android.view.WindowManager
import android.widget.Button
import android.widget.EditText
import android.widget.LinearLayout
import android.widget.ScrollView
import android.widget.TextView
import com.corona.shapecam.traj.Formation
import com.corona.shapecam.traj.TrajParams
import com.corona.shapecam.traj.defaultsFor
import com.corona.shapecam.traj.neighbourSpacing
import com.corona.shapecam.traj.waveSpeedPeak
import org.opencv.android.OpenCVLoader
import java.io.File
import kotlin.math.cos
import kotlin.math.sin

private const val BG = 0xFF0E0E0E.toInt()
private const val FG = 0xFFE6E6E6.toInt()
private const val DIM = 0xFF8A8A8A.toInt()
private const val LINE = 0xFF2E2E2E.toInt()
private const val FIELD = 0xFF181818.toInt()
private const val OK = 0xFF4CAF50.toInt()
private const val WARN = 0xFFE0A030.toInt()
private const val BAD = 0xFFE05050.toInt()

private const val PICK_CALIB = 2

class MainActivity : Activity() {
    private lateinit var font: Typeface
    private lateinit var fontMed: Typeface
    private lateinit var state: TextView
    private lateinit var stats: TextView
    private lateinit var info: TextView
    private lateinit var error: TextView
    private lateinit var table: LinearLayout
    private lateinit var previewView: PreviewView
    private lateinit var previewBtn: Button
    private lateinit var streamBtn: Button
    private lateinit var streamInfo: TextView
    private lateinit var startBtn: Button
    private lateinit var stopBtn: Button
    private lateinit var settingsBox: LinearLayout
    private val fields = HashMap<String, EditText>()
    private var fleetOn = false
    private val fleetIds = HashSet<Int>()
    private lateinit var fleetOffBtn: Button
    private lateinit var fleetOnBtn: Button
    private val idBtns = ArrayList<Button>()
    private lateinit var colourBtn: Button
    private lateinit var levelBtn: Button
    private var fpsSel = 30
    private var widestOn = false
    private lateinit var lensWideBtn: Button
    private lateinit var lensMainBtn: Button
    private lateinit var fpsHelpText: TextView
    private lateinit var fps30Btn: Button
    private lateinit var fps60Btn: Button
    private lateinit var calibText: TextView
    private lateinit var calibWarn: TextView
    private lateinit var loadBtn: Button
    private lateinit var calibNowBtn: Button
    private lateinit var boardBtn: Button
    private lateinit var clearBtn: Button
    private var colourOn = true
    private var tagsOn = false
    private var yawVoteOn = true
    private var familySel = "tag36h11"
    private lateinit var shapeBtn: Button
    private lateinit var tagBtn: Button
    private lateinit var voteBtn: Button
    private lateinit var nearestBtn: Button
    private val famBtns = LinkedHashMap<String, Button>()
    private lateinit var shapeBox: LinearLayout
    private lateinit var tagBox: LinearLayout
    private lateinit var markersHead: TextView
    private var levelOn = false
    private val ui = Handler(Looper.getMainLooper())
    private var lastPreview: PreviewFrame? = null
    private val trajFields = HashMap<String, EditText>()
    private lateinit var trajBox: LinearLayout
    private lateinit var lineBtn: Button
    private lateinit var circleBtn: Button
    private lateinit var lineBox: LinearLayout
    private lateinit var circleBox: LinearLayout
    private lateinit var centreBtn: Button
    private lateinit var rate30Btn: Button
    private lateinit var rate60Btn: Button
    private lateinit var runBtn: Button
    private lateinit var holdBtn: Button
    private lateinit var endBtn: Button
    private lateinit var runState: TextView
    private lateinit var runInfo: TextView
    private lateinit var runError: TextView
    private lateinit var runTable: LinearLayout
    private var formation = Formation.LINE
    private var rateSel = 30
    private var trajEnabled = true
    private var drones = 4
    private val droneBtns = ArrayList<Button>()
    private lateinit var camLine: TextView
    private lateinit var geomLine: TextView
    private lateinit var formView: FormationView
    private var peakCache = Double.NaN to 0.0
    private lateinit var camTabBtn: Button
    private lateinit var trajTabBtn: Button
    private lateinit var camTab: LinearLayout
    private lateinit var trajTab: View

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        OpenCVLoader.initLocal()
        font = Typeface.Builder(assets, "Inter.ttf").setFontVariationSettings("'wght' 400").build()
        fontMed = Typeface.Builder(assets, "Inter.ttf").setFontVariationSettings("'wght' 600").build()
        window.statusBarColor = BG
        window.navigationBarColor = BG
        setContentView(build())
        loadPrefs(Prefs.load(this))
        handleReplay(intent)
    }

    override fun onNewIntent(intent: Intent) {
        super.onNewIntent(intent)
        handleReplay(intent)
    }

    override fun onResume() {
        super.onResume()
        if (::calibText.isInitialized) refreshCalibration()
        ui.post(tick)
    }

    override fun onPause() {
        super.onPause()
        if (::runError.isInitialized && trajEnabled) readTraj()?.save(this)
        ui.removeCallbacks(tick)
        TrackerService.previewWanted = false
    }

    private fun dp(v: Int) = TypedValue.applyDimension(TypedValue.COMPLEX_UNIT_DIP, v.toFloat(), resources.displayMetrics).toInt()

    private fun text(s: String, size: Float = 14f, color: Int = FG, medium: Boolean = false) = TextView(this).apply {
        text = s; textSize = size; setTextColor(color); typeface = if (medium) fontMed else font
        fontFeatureSettings = "tnum"
    }

    private fun button(label: String, onClick: () -> Unit) = Button(this).apply {
        text = label; isAllCaps = false; textSize = 14f; typeface = fontMed; minHeight = 0; minimumHeight = 0
        minWidth = 0; minimumWidth = 0
        setPadding(dp(14), dp(8), dp(14), dp(8))
        stateListAnimator = null
        setOnClickListener { onClick() }
        styleButton(this, false)
    }

    private fun styleButton(b: Button, selected: Boolean, enabled: Boolean = true) {
        b.background = GradientDrawable().apply {
            cornerRadius = dp(4).toFloat()
            setColor(if (selected) FG else FIELD)
            setStroke(dp(1), if (selected) FG else LINE)
        }
        b.setTextColor(if (!enabled) 0xFF555555.toInt() else if (selected) BG else FG)
        b.isEnabled = enabled
    }

    private fun row(vararg v: View, gap: Int = 8) = LinearLayout(this).apply {
        orientation = LinearLayout.HORIZONTAL; gravity = Gravity.CENTER_VERTICAL
        v.forEachIndexed { i, c ->
            addView(c, LinearLayout.LayoutParams(LinearLayout.LayoutParams.WRAP_CONTENT, LinearLayout.LayoutParams.WRAP_CONTENT)
                .apply { if (i > 0) leftMargin = dp(gap) })
        }
    }

    private fun divider() = View(this).apply { setBackgroundColor(LINE) }

    private fun field(key: String, label: String, numeric: Boolean, hint: String,
                      into: HashMap<String, EditText> = fields, signed: Boolean = false): LinearLayout {
        val e = EditText(this).apply {
            textSize = 14f; setTextColor(FG); typeface = font; setHintTextColor(0xFF555555.toInt()); this.hint = hint
            isSingleLine = true
            inputType = if (numeric) InputType.TYPE_CLASS_NUMBER or InputType.TYPE_NUMBER_FLAG_DECIMAL or
                (if (signed) InputType.TYPE_NUMBER_FLAG_SIGNED else 0) else InputType.TYPE_CLASS_TEXT
            background = GradientDrawable().apply { cornerRadius = dp(4).toFloat(); setColor(FIELD); setStroke(dp(1), LINE) }
            setPadding(dp(10), dp(6), dp(10), dp(6))
        }
        into[key] = e
        return LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL; gravity = Gravity.CENTER_VERTICAL
            addView(text(label, 14f, DIM), LinearLayout.LayoutParams(dp(150), LinearLayout.LayoutParams.WRAP_CONTENT))
            addView(e, LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f))
            setPadding(0, dp(4), 0, dp(4))
        }
    }

    private fun build(): View {
        val col = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL; setPadding(dp(16), dp(16), dp(16), dp(24)) }
        val mw = LinearLayout.LayoutParams.MATCH_PARENT
        val wc = LinearLayout.LayoutParams.WRAP_CONTENT
        var into = col
        fun add(v: View, top: Int = 0, h: Int = wc) = into.addView(v, LinearLayout.LayoutParams(mw, h).apply { topMargin = dp(top) })

        state = text("Stopped", 14f, DIM, true)
        val head = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL; gravity = Gravity.CENTER_VERTICAL
            addView(text("Shape Cam", 20f, FG, true))
            addView(text("", 13f, DIM), LinearLayout.LayoutParams(0, wc, 1f).apply { leftMargin = dp(8) })
            addView(state)
        }
        add(head)
        camTabBtn = button("Camera") { showTab(false) }
        trajTabBtn = button("Trajectory") { showTab(true) }
        add(LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            addView(camTabBtn, LinearLayout.LayoutParams(0, wc, 1f))
            addView(trajTabBtn, LinearLayout.LayoutParams(0, wc, 1f).apply { leftMargin = dp(8) })
        }, 16)
        camTab = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL }
        col.addView(camTab, LinearLayout.LayoutParams(mw, wc))
        trajTab = buildTrajectory()
        col.addView(trajTab, LinearLayout.LayoutParams(mw, wc))
        into = camTab
        startBtn = button("Start") { start() }
        stopBtn = button("Stop") { stop() }
        previewBtn = button("Preview") { togglePreview() }
        streamBtn = button("Stream") { toggleStream() }
        add(row(startBtn, stopBtn, previewBtn, streamBtn), 16)
        streamInfo = text("", 12f, OK).apply { visibility = View.GONE; setTextIsSelectable(true) }
        add(streamInfo, 8)
        stats = text("", 14f)
        add(stats, 16)
        info = text("", 12f, DIM).apply { visibility = View.GONE }
        add(info, 4)
        error = text("", 12f, BAD).apply { visibility = View.GONE }
        add(error, 4)
        previewView = PreviewView(this).apply { visibility = View.GONE }
        add(previewView, 12)
        add(divider(), 16, dp(1))
        markersHead = text("Markers", 14f, DIM, true)
        add(markersHead, 12)
        table = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL }
        add(table, 6)
        add(divider(), 16, dp(1))

        settingsBox = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL }
        fun sAdd(v: View, top: Int = 0) = settingsBox.addView(v, LinearLayout.LayoutParams(mw, wc).apply { topMargin = dp(top) })
        sAdd(text("Settings", 14f, DIM, true), 12)
        shapeBtn = button("Shape") { tagsOn = false; refreshPipeline() }
        tagBtn = button("AprilTag") { tagsOn = true; refreshPipeline() }
        sAdd(LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL; gravity = Gravity.CENTER_VERTICAL
            addView(text("Markers", 14f, DIM), LinearLayout.LayoutParams(dp(150), wc))
            addView(row(shapeBtn, tagBtn, gap = 6))
        }, 6)
        shapeBox = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL }
        tagBox = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL }
        voteBtn = button("Front vote") { yawVoteOn = true; refreshPipeline() }
        nearestBtn = button("Nearest") { yawVoteOn = false; refreshPipeline() }
        shapeBox.addView(field("marker_mm", "Marker width, mm", true, "76"), LinearLayout.LayoutParams(mw, wc).apply { topMargin = dp(6) })
        shapeBox.addView(LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL; gravity = Gravity.CENTER_VERTICAL
            addView(text("Yaw", 14f, DIM), LinearLayout.LayoutParams(dp(150), wc))
            addView(row(voteBtn, nearestBtn, gap = 6))
        }, LinearLayout.LayoutParams(mw, wc).apply { topMargin = dp(6) })
        shapeBox.addView(text("Front vote: the dot is the dark spot 1.3 R out with white card on both sides, on a corner " +
            "direction, clearly better than any other; judged every frame. Nearest: the dot blob nearest the tracked heading.",
            12f, DIM), LinearLayout.LayoutParams(mw, wc).apply { topMargin = dp(4) })
        for (fn in listOf("tag36h11", "tag25h9", "tag16h5")) famBtns[fn] = button(fn.removePrefix("tag")) { familySel = fn; refreshPipeline() }
        tagBox.addView(LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL; gravity = Gravity.CENTER_VERTICAL
            addView(text("Tag family", 14f, DIM), LinearLayout.LayoutParams(dp(150), wc))
            addView(row(*famBtns.values.toTypedArray(), gap = 6))
        }, LinearLayout.LayoutParams(mw, wc).apply { topMargin = dp(6) })
        tagBox.addView(field("tag_mm", "Tag size, mm", true, "60"), LinearLayout.LayoutParams(mw, wc).apply { topMargin = dp(6) })
        tagBox.addView(text("Tag size: the black square's side (not the white margin). Print with a white margin of at " +
            "least one cell. Front = the tag's top edge: mount it with the top towards the drone's nose. Fleet IDs = tag IDs.",
            12f, DIM), LinearLayout.LayoutParams(mw, wc).apply { topMargin = dp(4) })
        sAdd(shapeBox); sAdd(tagBox)
        sAdd(field("host", "Computer IP (Wi-Fi)", false, "empty = USB only"), 10)
        sAdd(field("port", "Pose port", true, "8766"))
        sAdd(field("sp_port", "Setpoint port", true, "8771"))
        fleetOffBtn = button("Off") { fleetOn = false; refreshFleet() }
        fleetOnBtn = button("On") { fleetOn = true; refreshFleet() }
        val fleetRow = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL; gravity = Gravity.CENTER_VERTICAL
            addView(text("Fleet", 14f, DIM), LinearLayout.LayoutParams(dp(150), wc))
            addView(row(fleetOffBtn, fleetOnBtn, gap = 6))
        }
        sAdd(fleetRow, 10)
        val ids = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL }
        for (i in 0..9) {
            val b = button("$i") { if (!fleetIds.remove(i)) fleetIds.add(i); refreshFleet() }
            b.setPadding(0, dp(8), 0, dp(8))
            idBtns.add(b)
            ids.addView(b, LinearLayout.LayoutParams(0, wc, 1f).apply { if (i > 0) leftMargin = dp(4) })
        }
        sAdd(ids, 8)
        sAdd(text("Fleet on: only these IDs are published, and a lost one is searched for along the frame edge until it is back.",
            12f, DIM), 6)
        sAdd(field("cam_height", "Camera height, m", true, "3.0"), 10)
        sAdd(field("hfov", "Field of view, deg", true, "70"))
        lensWideBtn = button("Widest") { widestOn = true; refreshFps(); refreshCalibration() }
        lensMainBtn = button("Main") { widestOn = false; refreshFps(); refreshCalibration() }
        fps30Btn = button("30") { fpsSel = 30; refreshFps(); refreshCalibration() }
        fps60Btn = button("60") { fpsSel = 60; refreshFps(); refreshCalibration() }
        sAdd(LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL; gravity = Gravity.CENTER_VERTICAL
            addView(text("Frame rate, fps", 14f, DIM), LinearLayout.LayoutParams(dp(150), wc))
            addView(row(fps30Btn, fps60Btn, gap = 6))
        }, 6)
        fpsHelpText = text("", 12f, DIM)
        sAdd(fpsHelpText, 4)
        sAdd(field("exposure", "Exposure, ms", true, "6"))
        sAdd(field("iso", "ISO", true, "800"))
        sAdd(field("min_dist", "Nearest marker, m", true, "0.5"))
        sAdd(field("max_dist", "Farthest marker, m", true, "4.5"))
        colourBtn = button("On") { colourOn = !colourOn; styleButton(colourBtn, colourOn); colourBtn.text = if (colourOn) "On" else "Off" }
        sAdd(LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL; gravity = Gravity.CENTER_VERTICAL
            addView(text("Colour check", 14f, DIM), LinearLayout.LayoutParams(dp(150), wc))
            addView(colourBtn)
        }, 6)
        levelBtn = button("On") { levelOn = !levelOn; styleButton(levelBtn, levelOn); levelBtn.text = if (levelOn) "On" else "Off" }
        settingsBox.addView(divider(), LinearLayout.LayoutParams(mw, dp(1)).apply { topMargin = dp(16) })
        sAdd(text("Calibration", 14f, DIM, true), 12)
        calibText = text("", 13f, FG)
        sAdd(calibText, 6)
        calibWarn = text("", 12f, WARN).apply { visibility = View.GONE }
        sAdd(calibWarn, 4)
        calibNowBtn = button("Calibrate now") { startActivity(Intent(this, CalibrateActivity::class.java)) }
        loadBtn = button("Load file") { pickCalibration() }
        clearBtn = button("Clear") { clearCalibration() }
        sAdd(row(calibNowBtn, loadBtn, clearBtn), 10)
        boardBtn = button("Download board PDF") {
            setLine(error, try { BoardPdf.saveAndOpen(this) } catch (e: Exception) { "Board PDF: ${e.message}" })
        }
        sAdd(row(boardBtn), 8)
        sAdd(text("Calibrate now: with the printed chessboard (Download board PDF, print at 100 %), on the phone. Load file: the .npz " +
            "from calib_phone.py (lens), a floor_pose.npz (floor), or a calib.json. Used from the next Start.", 12f, DIM), 6)
        camTab.addView(settingsBox)
        refreshCalibration()
        showTab(false)

        return ScrollView(this).apply {
            setBackgroundColor(BG); addView(col)
            setOnApplyWindowInsetsListener { v, ins ->
                val b = ins.getInsets(android.view.WindowInsets.Type.systemBars() or android.view.WindowInsets.Type.displayCutout())
                v.setPadding(b.left, b.top, b.right, b.bottom)
                ins
            }
        }
    }

    private fun refreshFps() {
        val enabled = settingsBox.isEnabled
        styleButton(fps30Btn, fpsSel == 30, enabled)
        styleButton(lensWideBtn, widestOn, enabled)
        styleButton(lensMainBtn, !widestOn, enabled)
        fpsHelpText.text = fpsHelp()
        styleButton(fps60Btn, fpsSel == 60, enabled)
    }

    private fun refreshPipeline() {
        val enabled = settingsBox.isEnabled
        styleButton(shapeBtn, !tagsOn, enabled); styleButton(tagBtn, tagsOn, enabled)
        styleButton(voteBtn, yawVoteOn, enabled); styleButton(nearestBtn, !yawVoteOn, enabled)
        for ((fn, b) in famBtns) styleButton(b, fn == familySel, enabled)
        shapeBox.visibility = if (tagsOn) View.GONE else View.VISIBLE
        tagBox.visibility = if (tagsOn) View.VISIBLE else View.GONE
        if (::markersHead.isInitialized) markersHead.text = if (tagsOn) "Tags" else "Markers"
    }

    private fun refreshFleet() {
        val enabled = settingsBox.isEnabled
        styleButton(fleetOffBtn, !fleetOn, enabled)
        styleButton(fleetOnBtn, fleetOn, enabled)
        idBtns.forEachIndexed { i, b -> styleButton(b, fleetOn && i in fleetIds, enabled && fleetOn) }
    }

    private fun loadPrefs(p: Prefs) {
        fields["host"]!!.setText(p.host); fields["port"]!!.setText(p.port.toString())
        fields["marker_mm"]!!.setText(fmt(p.markerMm)); fields["cam_height"]!!.setText(fmt(p.camHeightM))
        fields["hfov"]!!.setText(fmt(p.hfovDeg)); fields["exposure"]!!.setText(fmt(p.exposureMs))
        fields["iso"]!!.setText(p.iso.toString()); fields["min_dist"]!!.setText(fmt(p.minDistM))
        fields["max_dist"]!!.setText(fmt(p.maxDistM))
        fleetOn = p.fleetOn; fleetIds.clear(); fleetIds.addAll(p.fleetIds)
        colourOn = p.colourCheck; colourBtn.text = if (colourOn) "On" else "Off"
        levelOn = false; levelBtn.text = if (levelOn) "On" else "Off"
        fpsSel = p.fps
        widestOn = false
        tagsOn = p.apriltag; yawVoteOn = p.yawVote; familySel = p.tagFamily
        fields["tag_mm"]!!.setText(fmt(p.tagMm))
        settingsBox.isEnabled = true
        refreshFleet(); refreshFps(); refreshPipeline(); styleButton(colourBtn, colourOn); styleButton(levelBtn, levelOn)
        refreshCalibration()
        loadTraj(TrajPrefs.load(this, p.host))
    }

    private fun cams() = getSystemService(android.content.Context.CAMERA_SERVICE) as android.hardware.camera2.CameraManager

    private fun picked(fps: Int = fpsSel) = pickCamera(cams(), fps, widestOn)

    private fun fpsHelp(): String {
        fun d(fps: Int): String { val c = picked(fps) ?: return "$fps fps: no back camera"
            return "%d fps: %s, %dx%d%s".format(fps, c.label, c.w, c.h, if (c.h * 4 == c.w * 3) " (whole sensor)" else " (top and bottom cut off)") }
        return "Main camera, 1920x1080 at both. 60 fps: a marker is caught and locked in half the time, but " +
            "twice the frames to process (16.7 ms each) and more heat. Watch the headroom."
    }

    private fun fmt(v: Double) = if (v == Math.rint(v)) v.toInt().toString() else v.toString()

    private fun readPrefs(): Prefs? {
        val d = Prefs()
        fun num(k: String) = fields[k]!!.text.toString().trim().toDoubleOrNull()
        val host = fields["host"]!!.text.toString().trim()
        val p = Prefs(host = host, port = num("port")?.toInt() ?: d.port, fleetOn = fleetOn, fleetIds = fleetIds.toSet(),
            markerMm = num("marker_mm") ?: d.markerMm, camHeightM = num("cam_height") ?: d.camHeightM,
            hfovDeg = num("hfov") ?: d.hfovDeg, exposureMs = num("exposure") ?: d.exposureMs,
            iso = num("iso")?.toInt() ?: d.iso, minDistM = num("min_dist") ?: d.minDistM,
            maxDistM = num("max_dist") ?: d.maxDistM, colourCheck = colourOn, fps = fpsSel,
            levelGravity = levelOn, widestLens = widestOn,
            pipeline = if (tagsOn) "apriltag" else "shape", yawVote = yawVoteOn, tagFamily = familySel,
            tagMm = num("tag_mm") ?: d.tagMm)
        val problem = when {
            p.fleetOn && p.fleetIds.isEmpty() -> "Fleet is on but no ID is selected"
            p.markerMm <= 0 || p.tagMm <= 0 || p.camHeightM <= 0 || p.minDistM <= 0 || p.maxDistM <= p.minDistM -> "Check the sizes and distances"
            p.apriltag && p.fleetOn && p.fleetIds.any { it >= com.corona.shapecam.tag.TagFamily.byName(p.tagFamily).codes.size } ->
                "Fleet has an ID that ${p.tagFamily} does not have"
            p.exposureMs <= 0 || p.exposureMs >= 1000.0 / p.fps -> "Exposure must be shorter than one frame (%.1f ms at %d fps)".format(1000.0 / p.fps, p.fps)
            else -> null
        }
        if (problem != null) { setLine(error, problem); return null }
        return p
    }

    private fun setSettingsEnabled(on: Boolean) {
        settingsBox.isEnabled = on
        fields.values.forEach { it.isEnabled = on; it.setTextColor(if (on) FG else DIM) }
        styleButton(colourBtn, colourOn, on)
        styleButton(levelBtn, levelOn, on)
        refreshFps()
        refreshPipeline()
        styleButton(loadBtn, false, on)
        styleButton(calibNowBtn, false, on)
        styleButton(clearBtn, false, on && calibFile().exists())
        refreshFleet()
    }

    private fun start() {
        val p = readPrefs() ?: return
        p.save(this)
        fields["sp_port"]!!.text.toString().trim().toIntOrNull()?.takeIf { it in 1..65535 }?.let {
            getSharedPreferences("shapecam", MODE_PRIVATE).edit().putInt("sp_port", it).apply()
        }
        val need = mutableListOf(Manifest.permission.CAMERA)
        if (android.os.Build.VERSION.SDK_INT >= 33) need.add(Manifest.permission.POST_NOTIFICATIONS)
        val missing = need.filter { checkSelfPermission(it) != PackageManager.PERMISSION_GRANTED }
        if (Manifest.permission.CAMERA in missing) { requestPermissions(missing.toTypedArray(), 1); return }
        setLine(error, "")
        startForegroundService(Intent(this, TrackerService::class.java))
    }

    private fun calibFile() = File(getExternalFilesDir(null), "calib.json")

    private fun pickCalibration() {
        val i = Intent(Intent.ACTION_OPEN_DOCUMENT).addCategory(Intent.CATEGORY_OPENABLE).setType("*/*")
        @Suppress("DEPRECATION") startActivityForResult(i, PICK_CALIB)
    }

    @Deprecated("startActivityForResult")
    override fun onActivityResult(requestCode: Int, resultCode: Int, data: Intent?) {
        @Suppress("DEPRECATION") super.onActivityResult(requestCode, resultCode, data)
        val uri = data?.data
        if (requestCode != PICK_CALIB || resultCode != RESULT_OK || uri == null) return
        try {
            var name = uri.lastPathSegment ?: "file"
            contentResolver.query(uri, arrayOf(android.provider.OpenableColumns.DISPLAY_NAME), null, null, null)?.use {
                if (it.moveToFirst()) name = it.getString(0) ?: name
            }
            val new = contentResolver.openInputStream(uri)!!.use { CalibImport.read(name, it) }
            val f = calibFile()
            val old = if (f.exists()) try { CalibImport.fromJsonText(f.readText()) } catch (_: Exception) { null } else null
            f.writeText(CalibImport.toJson(CalibImport.merge(old, new)))
            setLine(error, "")
            Log.i("ShapeCam", "calibration loaded from $name")
        } catch (e: Exception) {
            setLine(error, "Calibration not loaded: ${e.message}")
        }
        refreshCalibration()
    }

    private fun clearCalibration() {
        calibFile().delete()
        refreshCalibration()
    }

    private fun refreshCalibration() {
        val f = calibFile()
        val c = if (f.exists()) try { CalibImport.fromJsonText(f.readText()) } catch (e: Exception) { null } else null
        styleButton(clearBtn, false, settingsBox.isEnabled && f.exists())
        if (c == null) {
            val fac = try {
                val cm = getSystemService(android.content.Context.CAMERA_SERVICE) as android.hardware.camera2.CameraManager
                picked()?.let { factoryCalib(cm, it.id, it.w, it.h) }
            } catch (_: Exception) { null }
            calibText.text = if (f.exists()) "calib.json could not be read: Clear it and load again"
                else if (fac != null) "None loaded: the phone's own lens values (nominal: fx %.0f, centre %.0f, %.0f, no distortion), straight down from the camera height. Calibrate for real positions.".format(fac.K!![0], fac.K[2], fac.K[5])
                else "None: pinhole from the field of view, straight down from the camera height"
            setLine(calibWarn, "")
            return
        }
        val lines = ArrayList<String>()
        val warn = ArrayList<String>()
        val k = c.K
        if (k != null && c.D != null) {
            lines.add("Lens: %s, fx %.1f  fy %.1f  cx %.1f  cy %.1f, %d distortion terms".format(
                c.model ?: "standard", k[0], k[4], k[2], k[5], c.D.size))
            c.size?.let { lines.add("Image: ${it[0]}x${it[1]}") }
            if (c.device != null || c.fps != null)
                lines.add("Taken on ${c.device ?: "unknown phone"}" + (c.fps?.let { " at $it fps" } ?: ""))
            val pc = picked()
            val main = try { backCameraId(cams()) } catch (_: Exception) { "0" }
            val cam = c.camera ?: main
            if (pc != null && cam != pc.id)
                warn.add("It is for camera $cam; the Lens setting picks camera ${pc.id} (${pc.label}), so it will not be used. Calibrate now.")
            else if (pc != null && c.size != null && (c.size[0] != pc.w || c.size[1] != pc.h))
                warn.add("It is for ${c.size[0]}x${c.size[1]}; at $fpsSel fps the camera runs at ${pc.w}x${pc.h}, so it will not be used. Calibrate now.")
            if (c.device != null && !samePhone(c.device)) warn.add("It was taken on another phone (${c.device}).")
            if (c.fps != null && c.fps != fpsSel)
                warn.add("It was taken at ${c.fps} fps; the frame rate is set to $fpsSel. Check the sensor mode is the same, or calibrate at $fpsSel.")
        } else {
            lines.add("Lens: none (pinhole from the field of view)")
        }
        val p = c.camPos
        lines.add(if (p != null) "Floor pose: camera at x %.3f  y %.3f  z %.3f m".format(p[0], p[1], p[2])
            else "Floor pose: none (straight down from the camera height)")
        calibText.text = lines.joinToString("\n")
        setLine(calibWarn, warn.joinToString("\n"))
    }

    private fun samePhone(device: String): Boolean {
        val d = device.lowercase().trim()
        val m = android.os.Build.MODEL.lowercase().trim()
        val maker = android.os.Build.MANUFACTURER.lowercase().trim()
        return d.contains(m) || m.contains(d.removePrefix("$maker ").trim())
    }

    override fun onRequestPermissionsResult(requestCode: Int, permissions: Array<out String>, grantResults: IntArray) {
        if (checkSelfPermission(Manifest.permission.CAMERA) == PackageManager.PERMISSION_GRANTED) start()
        else setLine(error, "Camera permission is needed")
    }

    private fun stop() {
        stopService(Intent(this, TrackerService::class.java))
    }

    private fun togglePreview() {
        TrackerService.previewWanted = !TrackerService.previewWanted
        val on = TrackerService.previewWanted
        styleButton(previewBtn, on)
        previewView.visibility = if (on) View.VISIBLE else View.GONE
        if (on) window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        else window.clearFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
    }

    private var addrs: List<Pair<String, String>> = emptyList()
    private var addrsAt = 0L

    private fun toggleStream() {
        addrsAt = 0L
        if (PreviewStream.running) PreviewStream.stop()
        else try { PreviewStream.start() } catch (e: Exception) { setLine(error, "stream: ${e.message}") }
        refreshStream()
    }

    private fun refreshStream() {
        val on = PreviewStream.running
        styleButton(streamBtn, on)
        if (previewView.width > 0) PreviewStream.outWidth = previewView.width
        if (!on) { setLine(streamInfo, ""); return }
        val port = PreviewStream.port
        val now = System.currentTimeMillis()
        if (now - addrsAt > 2000) { addrs = PreviewStream.addresses(); addrsAt = now }
        val urls = if (addrs.isEmpty()) "no network: connect to Wi-Fi (or turn on the hotspot)"
                   else addrs.joinToString("\n") { (iface, ip) -> "http://$ip:$port/   ($iface)" }
        val n = PreviewStream.viewers
        setLine(streamInfo, "Preview stream, open in a browser on the same network:\n$urls\n" +
            if (n == 0) "No viewer" else "$n viewer${if (n > 1) "s" else ""}")
    }

    private val tick = object : Runnable {
        override fun run() {
            refresh()
            ui.postDelayed(this, 100)
        }
    }

    private fun refresh() {
        val s = TrackerService.status
        val running = s?.running == true
        refreshRun(running)
        state.text = if (running) "Tracking" else "Stopped"
        state.setTextColor(if (running) OK else DIM)
        styleButton(startBtn, false, !running)
        styleButton(stopBtn, false, running)
        refreshStream()
        if (settingsBox.isEnabled == running) setSettingsEnabled(!running)
        if (s == null || !running) {
            stats.text = "Not tracking"
            setLine(info, "")
            if (s?.error != null) setLine(error, s.error)
            table.removeAllViews()
            table.addView(text("None", 13f, DIM))
            if (lastPreview != null) { lastPreview = null; previewView.clear() }
            return
        }
        val hr = if (s.headroom.isNaN()) "n/a" else "%.2f".format(s.headroom)
        stats.text = "%.1f fps   %.1f ms (max %.1f)   sent %d   headroom %s".format(s.fps, s.msMean, s.msMax, s.sent, hr)
        val p = Prefs.load(this)
        val to = TrackerService.route.ifEmpty { "${p.host.ifEmpty { "(USB only)" }}:${p.port}" }
        setLine(info, "To $to   Fleet ${s.fleet}\n${s.camera}\n${s.locator}")
        setLine(error, s.error ?: "")
        fillTable(s)
        val pv = TrackerService.preview
        if (pv != null && pv !== lastPreview && previewView.visibility == View.VISIBLE) { lastPreview = pv; previewView.show(pv) }
    }

    private fun setLine(t: TextView, s: String) {
        t.text = s
        t.visibility = if (s.isEmpty()) View.GONE else View.VISIBLE
    }

    private fun cell(s: String, color: Int = FG, w: Float = 1f, medium: Boolean = false) =
        text(s, 13f, color, medium).apply { gravity = Gravity.END; layoutParams = LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, w) }

    private fun fillTable(s: Status) {
        table.removeAllViews()
        val head = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            for ((h, w) in listOf("ID" to 0.6f, "x" to 1f, "y" to 1f, "z" to 1f, "yaw" to 1f, "conf" to 0.8f)) addView(cell(h, DIM, w))
        }
        table.addView(head)
        if (s.markers.length() == 0) { table.addView(text("None in view", 13f, DIM)); return }
        for (i in 0 until s.markers.length()) {
            val m = s.markers.getJSONObject(i)
            val xyz = m.getJSONArray("xyz")
            val conf = m.getDouble("tag_conf")
            val r = LinearLayout(this).apply {
                orientation = LinearLayout.HORIZONTAL
                addView(cell(m.getInt("tag").toString(), if (conf >= 0.8) OK else WARN, 0.6f, true))
                addView(cell("%+.3f".format(xyz.getDouble(0))))
                addView(cell("%+.3f".format(xyz.getDouble(1))))
                addView(cell("%.3f".format(xyz.getDouble(2))))
                addView(cell(if (m.has("yaw") && m.getDouble("yaw_conf") >= 0.5) "%+.0f°".format(Math.toDegrees(m.getDouble("yaw"))) else "-"))
                addView(cell("%.2f".format(conf), DIM, 0.8f))
            }
            table.addView(r)
        }
    }

    private fun labelled(label: String, v: View) = LinearLayout(this).apply {
        orientation = LinearLayout.HORIZONTAL; gravity = Gravity.CENTER_VERTICAL
        addView(text(label, 14f, DIM), LinearLayout.LayoutParams(dp(150), LinearLayout.LayoutParams.WRAP_CONTENT))
        addView(v)
    }

    private fun buildTrajectory(): View {
        val mw = LinearLayout.LayoutParams.MATCH_PARENT
        val wc = LinearLayout.LayoutParams.WRAP_CONTENT
        val box = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL }
        fun bAdd(v: View, top: Int = 0, into: LinearLayout = box) = into.addView(v, LinearLayout.LayoutParams(mw, wc).apply { topMargin = dp(top) })
        val head = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL; gravity = Gravity.CENTER_VERTICAL
            addView(text("Setpoints", 14f, DIM, true), LinearLayout.LayoutParams(0, wc, 1f))
            runState = text("Idle", 14f, DIM, true)
            addView(runState)
        }
        formView = FormationView(this, font, fontMed)
        bAdd(formView, 16)
        bAdd(head, 16)
        camLine = text("", 13f, DIM)
        bAdd(camLine, 6)
        val nRow = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL }
        for (n in 1..10) {
            val b = button("$n") { setDrones(n) }
            b.setPadding(0, dp(8), 0, dp(8))
            droneBtns.add(b)
            nRow.addView(b, LinearLayout.LayoutParams(0, wc, 1f).apply { if (n > 1) leftMargin = dp(4) })
        }
        bAdd(text("Drones", 14f, DIM), 12)
        bAdd(nRow, 6)
        bAdd(text("Sets spacing, radius and phase step for this many drones (swarm/config/flight.yaml and the validator: " +
            "neighbours >= 0.70 m apart); edit them after. Run needs this many Fleet IDs.", 12f, DIM), 4)
        runBtn = button("Run") { runTraj() }
        holdBtn = button("Hold") { TrackerService.instance?.holdRun() }
        endBtn = button("End") { TrackerService.instance?.endRun() }
        bAdd(row(runBtn, holdBtn, endBtn), 14)
        runInfo = text("", 12f, DIM).apply { visibility = View.GONE }
        bAdd(runInfo, 8)
        runError = text("", 12f, BAD).apply { visibility = View.GONE }
        bAdd(runError, 4)
        runTable = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL; visibility = View.GONE }
        bAdd(runTable, 6)
        bAdd(text("Run: each fleet drone flies from where the camera sees it into its slot, holds, waves, then stays in " +
            "its slot. Hold: every drone stops where it is. End: no more setpoints. Takeoff and landing are not sent.", 12f, DIM), 6)

        trajBox = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL }
        lineBtn = button("Line") { formation = Formation.LINE; refreshFormation() }
        circleBtn = button("Circle") { formation = Formation.CIRCLE; refreshFormation() }
        bAdd(labelled("Formation", row(lineBtn, circleBtn, gap = 6)), 10, trajBox)
        bAdd(field("t_cx", "Centre x, m", true, "0", trajFields, signed = true), 6, trajBox)
        bAdd(field("t_cy", "Centre y, m", true, "0", trajFields, signed = true), 0, trajBox)
        centreBtn = button("Centre on drones") { centreOnDrones() }
        bAdd(row(centreBtn), 4, trajBox)
        bAdd(field("t_height", "Height, m", true, "1.0", trajFields), 6, trajBox)
        geomLine = text("", 12f, DIM)
        lineBox = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL }
        bAdd(field("t_heading", "Heading, deg", true, "0", trajFields, signed = true), 0, lineBox)
        bAdd(field("t_spacing", "Spacing, m", true, "0.65", trajFields), 0, lineBox)
        bAdd(field("t_phase_step", "Phase step, deg", true, "360 / N", trajFields, signed = true), 0, lineBox)
        bAdd(lineBox, 0, trajBox)
        circleBox = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL }
        bAdd(field("t_radius", "Radius, m", true, "0.5", trajFields), 0, circleBox)
        bAdd(field("t_start_angle", "First slot, deg", true, "0", trajFields, signed = true), 0, circleBox)
        bAdd(field("t_crests", "Crests", true, "1", trajFields, signed = true), 0, circleBox)
        bAdd(circleBox, 0, trajBox)
        bAdd(geomLine, 4, trajBox)
        bAdd(field("t_amp", "Amplitude, m", true, "0.15", trajFields), 6, trajBox)
        bAdd(field("t_freq", "Frequency, Hz", true, "0.2", trajFields), 0, trajBox)
        bAdd(field("t_cycles", "Cycles", true, "2", trajFields), 0, trajBox)
        bAdd(field("t_ramp", "Ramp, cycles", true, "0.5", trajFields), 0, trajBox)
        bAdd(field("t_hold", "Hold, s", true, "1", trajFields), 0, trajBox)
        bAdd(field("t_yaw", "Yaw, deg", true, "0", trajFields, signed = true), 0, trajBox)
        bAdd(text("Vertical wave: z = height + amplitude sin(2 pi f t - phase). Line: phase = slot x phase step, a wave " +
            "travelling along the line. Circle: phase = crests x slot angle. The amplitude ramps in and out over the " +
            "ramp. Refused when: up/down faster than 0.30 m/s, neighbours under 0.70 m, two drones under 0.50 m at any " +
            "time (assembly too), lowest point under 0.40 m.", 12f, DIM), 4, trajBox)
        rate30Btn = button("30") { rateSel = 30; refreshRate() }
        rate60Btn = button("60") { rateSel = 60; refreshRate() }
        bAdd(labelled("Setpoint rate, Hz", row(rate30Btn, rate60Btn, gap = 6)), 10, trajBox)
        bAdd(text("Setpoints go to the Computer IP and Setpoint port on the Camera tab, at this rate on their own, " +
            "whatever the camera frame rate.", 12f, DIM), 4, trajBox)
        bAdd(trajBox, 0)
        return box
    }

    private fun showTab(traj: Boolean) {
        camTab.visibility = if (traj) View.GONE else View.VISIBLE
        trajTab.visibility = if (traj) View.VISIBLE else View.GONE
        styleButton(camTabBtn, !traj)
        styleButton(trajTabBtn, traj)
    }

    private fun setDrones(n: Int) {
        drones = n
        val f = trajFields
        fun num(k: String) = f[k]!!.text.toString().trim().toDoubleOrNull()
        val d = defaultsFor(n)
        f["t_spacing"]!!.setText(fmt(d.spacing))
        f["t_radius"]!!.setText(fmt(d.radius))
        f["t_phase_step"]!!.setText(fmt(Math.rint(d.phaseStepDeg!! * 100) / 100))
        f["t_crests"]!!.setText(d.crests.toString())
        if (num("t_height") == null) f["t_height"]!!.setText(fmt(d.height))
        refreshDrones()
    }

    private fun refreshDrones() {
        droneBtns.forEachIndexed { i, b -> styleButton(b, i + 1 == drones, trajEnabled) }
    }

    private fun fieldParams(): TrajParams? {
        TrackerService.runner?.let { return it.plan.params }
        val d = TrajParams()
        fun num(k: String, def: Double): Double? {
            val t = trajFields[k]!!.text.toString().trim()
            return if (t.isEmpty()) def else t.toDoubleOrNull()
        }
        val step = trajFields["t_phase_step"]!!.text.toString().trim().let { if (it.isEmpty()) null else it.toDoubleOrNull() ?: return null }
        return TrajParams(formation = formation,
            cx = num("t_cx", d.cx) ?: return null, cy = num("t_cy", d.cy) ?: return null,
            height = num("t_height", d.height) ?: return null,
            headingDeg = num("t_heading", d.headingDeg) ?: return null, spacing = num("t_spacing", d.spacing) ?: return null,
            phaseStepDeg = step,
            radius = num("t_radius", d.radius) ?: return null, startAngleDeg = num("t_start_angle", d.startAngleDeg) ?: return null,
            crests = (num("t_crests", d.crests.toDouble()) ?: return null).toInt(),
            amplitude = num("t_amp", d.amplitude) ?: return null, freqHz = num("t_freq", d.freqHz) ?: return null,
            yawDeg = num("t_yaw", d.yawDeg) ?: return null)
    }

    private fun refreshGeometry() {
        fun num(k: String) = trajFields[k]!!.text.toString().trim().toDoubleOrNull()
        val n = drones
        val p = TrajParams(formation = formation, spacing = num("t_spacing") ?: 0.0, radius = num("t_radius") ?: 0.0)
        val d = neighbourSpacing(p, n)
        val near = if (n < 2) "" else "neighbours %.2f m apart%s".format(d, if (d < 0.7 - 1e-9) " (under 0.70: refused)" else "")
        val size = if (formation == Formation.LINE) "line %.2f m long".format((n - 1) * p.spacing)
            else "circle %.2f m across".format(2 * p.radius)
        val amp = num("t_amp"); val fr = num("t_freq"); val ramp = num("t_ramp") ?: 0.5
        var wave = ""
        if (amp != null && fr != null && amp > 0 && fr > 0 && ramp >= 0) {
            if (peakCache.first != ramp) peakCache = ramp to waveSpeedPeak(ramp)
            val v = peakCache.second * amp * fr
            wave = "\nwave peak %.2f m/s up/down (limit 0.30), period %.2f s, %.2f m to %.2f m".format(
                v, 1 / fr, (num("t_height") ?: 1.0) - amp, (num("t_height") ?: 1.0) + amp)
            if (v > 0.3 + 1e-9) wave += ": too fast, refused (frequency <= %.3f Hz)".format(0.3 / (peakCache.second * amp))
        }
        geomLine.text = "$n drones: $size" + (if (near.isEmpty()) "" else ", $near") + wave
    }

    private fun refreshFormation() {
        styleButton(lineBtn, formation == Formation.LINE, trajEnabled)
        styleButton(circleBtn, formation == Formation.CIRCLE, trajEnabled)
        lineBox.visibility = if (formation == Formation.LINE) View.VISIBLE else View.GONE
        circleBox.visibility = if (formation == Formation.CIRCLE) View.VISIBLE else View.GONE
    }

    private fun refreshRate() {
        styleButton(rate30Btn, rateSel == 30, trajEnabled)
        styleButton(rate60Btn, rateSel == 60, trajEnabled)
    }

    private fun loadTraj(t: TrajPrefs) {
        val p = t.params
        val f = trajFields
        f["t_cx"]!!.setText(fmt(p.cx)); f["t_cy"]!!.setText(fmt(p.cy)); f["t_height"]!!.setText(fmt(p.height))
        f["t_heading"]!!.setText(fmt(p.headingDeg)); f["t_spacing"]!!.setText(fmt(p.spacing))
        f["t_phase_step"]!!.setText(p.phaseStepDeg?.let { fmt(it) } ?: "")
        f["t_radius"]!!.setText(fmt(p.radius)); f["t_start_angle"]!!.setText(fmt(p.startAngleDeg))
        f["t_crests"]!!.setText(p.crests.toString())
        f["t_amp"]!!.setText(fmt(p.amplitude)); f["t_freq"]!!.setText(fmt(p.freqHz)); f["t_cycles"]!!.setText(fmt(p.cycles))
        f["t_ramp"]!!.setText(fmt(p.rampCycles)); f["t_hold"]!!.setText(fmt(p.holdS)); f["t_yaw"]!!.setText(fmt(p.yawDeg))
        fields["sp_port"]!!.setText(t.port.toString())
        formation = p.formation; rateSel = t.rateHz; drones = t.drones
        refreshFormation(); refreshRate(); refreshDrones()
    }

    private fun readTraj(): TrajPrefs? {
        val d = TrajParams()
        val bad = ArrayList<String>()
        fun num(k: String, label: String, def: Double): Double {
            val t = trajFields[k]!!.text.toString().trim()
            if (t.isEmpty()) return def
            return t.toDoubleOrNull() ?: run { bad.add(label); def }
        }
        val stepText = trajFields["t_phase_step"]!!.text.toString().trim()
        val step = if (stepText.isEmpty()) null else stepText.toDoubleOrNull().also { if (it == null) bad.add("Phase step") }
        val p = TrajParams(formation = formation,
            cx = num("t_cx", "Centre x", d.cx), cy = num("t_cy", "Centre y", d.cy), height = num("t_height", "Height", d.height),
            headingDeg = num("t_heading", "Heading", d.headingDeg), spacing = num("t_spacing", "Spacing", d.spacing),
            phaseStepDeg = step,
            radius = num("t_radius", "Radius", d.radius), startAngleDeg = num("t_start_angle", "First slot", d.startAngleDeg),
            crests = num("t_crests", "Crests", d.crests.toDouble()).toInt(),
            amplitude = num("t_amp", "Amplitude", d.amplitude), freqHz = num("t_freq", "Frequency", d.freqHz),
            cycles = num("t_cycles", "Cycles", d.cycles), rampCycles = num("t_ramp", "Ramp", d.rampCycles),
            holdS = num("t_hold", "Hold", d.holdS), yawDeg = num("t_yaw", "Yaw", d.yawDeg))
        val host = fields["host"]!!.text.toString().trim()
        val portText = fields["sp_port"]!!.text.toString().trim()
        val port = if (portText.isEmpty()) 8771 else portText.toIntOrNull() ?: run { bad.add("Setpoint port"); 8771 }
        when {
            bad.isNotEmpty() -> { setLine(runError, "Not a number: ${bad.joinToString(", ")}"); return null }
            port !in 1..65535 -> { setLine(runError, "Setpoint port must be 1-65535"); return null }
            p.amplitude < 0 || p.cycles < 0 || p.holdS < 0 || p.rampCycles < 0 ->
                { setLine(runError, "Amplitude, cycles, ramp and hold must be 0 or more"); return null }
        }
        return TrajPrefs(host, port, rateSel, drones, p)
    }

    private fun runTraj() {
        val svc = TrackerService.instance
        if (svc == null || TrackerService.status?.running != true) { setLine(runError, "Start tracking first"); return }
        val t = readTraj() ?: return
        t.save(this)
        setLine(runError, svc.startRun(t) ?: "")
    }

    private fun centreOnDrones() {
        val c = TrackerService.instance?.fleetCentre()
        if (c == null) { setLine(runError, "No fleet drone in view (tracking on, Fleet on)"); return }
        trajFields["t_cx"]!!.setText("%.3f".format(c[0])); trajFields["t_cy"]!!.setText("%.3f".format(c[1]))
        setLine(runError, "")
    }

    private fun setTrajEnabled(on: Boolean) {
        trajEnabled = on
        trajFields.values.forEach { it.isEnabled = on; it.setTextColor(if (on) FG else DIM) }
        refreshFormation(); refreshRate(); refreshDrones()
    }

    private fun refreshRun(tracking: Boolean) {
        val r = TrackerService.runner
        val active = r != null
        if (trajEnabled == active) setTrajEnabled(!active)
        styleButton(runBtn, false, tracking && !active)
        styleButton(holdBtn, r?.held == true, active && r?.held != true)
        styleButton(endBtn, false, active)
        styleButton(centreBtn, false, tracking && !active)
        val svc = TrackerService.instance
        camLine.text = if (!tracking || svc == null) "Camera stopped: Start it on the Camera tab"
            else svc.fleetInView().let { (f, seen) ->
                if (f.isEmpty()) "Camera tracking, Fleet off: switch it on and pick the IDs on the Camera tab"
                else "Camera tracking. Fleet ${f.joinToString(", ")}: in view ${if (seen.isEmpty()) "none" else seen.joinToString(", ")}"
            }
        refreshGeometry()
        if (trajTab.visibility == View.VISIBLE)
            formView.update(fieldParams(), drones, if (tracking) svc?.fleetPoses() ?: emptyMap() else emptyMap(), r?.status?.targets)
        if (r == null) {
            runState.text = "Idle"; runState.setTextColor(DIM)
            setLine(runInfo, ""); runTable.visibility = View.GONE
            return
        }
        val st = r.status
        runState.text = when (st.segment) { "held" -> "Held"; "after" -> "At slots"; else -> st.segment.replaceFirstChar { it.uppercase() } }
        runState.setTextColor(if (st.segment == "held") WARN else OK)
        setLine(runInfo, "%.1f / %.1f s   sent %d   %d Hz\n%s".format(st.tau, st.tEnd, st.sent, st.rateHz, st.summary))
        if (st.error != null) setLine(runError, st.error)
        runTable.visibility = View.VISIBLE
        runTable.removeAllViews()
        runTable.addView(LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            for ((h, w) in listOf("ID" to 0.6f, "slot" to 0.6f, "x" to 1f, "y" to 1f, "z" to 1f, "vz" to 1f)) addView(cell(h, DIM, w))
        })
        for (t in st.targets) runTable.addView(LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            addView(cell(t.tag.toString(), FG, 0.6f, true)); addView(cell(t.slot.toString(), DIM, 0.6f))
            addView(cell("%+.3f".format(t.p[0]))); addView(cell("%+.3f".format(t.p[1])))
            addView(cell("%.3f".format(t.p[2]))); addView(cell("%+.2f".format(t.v[2])))
        })
    }

    private fun handleReplay(i: Intent?) {
        val clip = i?.getStringExtra("replay") ?: return
        val dir = File(getExternalFilesDir(null), "replay/$clip")
        val out = File(getExternalFilesDir(null), "replay_out/$clip")
        Thread {
            Replay.run(dir, out) { msg -> Log.i("ShapeCam", msg); runOnUiThread { stats.text = msg } }
        }.apply { priority = Thread.MAX_PRIORITY }.start()
    }
}

class PreviewPaints {
    val bmp = Paint(Paint.FILTER_BITMAP_FLAG)
    val ring = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.STROKE; strokeWidth = 3f }
    val text = Paint(Paint.ANTI_ALIAS_FLAG).apply { textSize = 36f }
}

fun previewBitmap(f: PreviewFrame, reuse: Bitmap?): Bitmap {
    val b = reuse?.takeIf { it.width == f.w && it.height == f.h } ?: Bitmap.createBitmap(f.w, f.h, Bitmap.Config.ARGB_8888)
    b.setPixels(f.argb, 0, f.w, 0, 0, f.w, f.h)
    return b
}

fun drawPreview(canvas: Canvas, width: Int, height: Int, b: Bitmap, f: PreviewFrame, p: PreviewPaints) {
    canvas.drawColor(Color.BLACK)
    val fw = (f.w * f.scale).toFloat(); val fh = (f.h * f.scale).toFloat()
    val k = minOf(width / fw, height / fh)
    val ox = (width - fw * k) / 2f; val oy = (height - fh * k) / 2f
    canvas.drawBitmap(b, Rect(0, 0, b.width, b.height), RectF(ox, oy, ox + fw * k, oy + fh * k), p.bmp)
    for (i in 0 until f.markers.length()) {
        val m = f.markers.getJSONObject(i)
        val px = m.getJSONArray("px")
        val c = f.up.map(px.getDouble(0), px.getDouble(1))
        val x = ox + ((c[0] + 0.5) * k).toFloat(); val y = oy + ((c[1] + 0.5) * k).toFloat()
        val r = (m.getDouble("r_px") * k).toFloat()
        val col = if (m.getDouble("tag_conf") >= 0.8) OK else WARN
        p.ring.color = col; p.text.color = col
        canvas.drawCircle(x, y, maxOf(r, 6f), p.ring)
        val dot = f.dots.getOrNull(i)
        if (dot != null) {
            val d = f.up.map(dot[0], dot[1])
            val a = Math.atan2(d[1] - c[1], d[0] - c[0])
            val l = maxOf(r * 1.6f, 14f)
            canvas.drawLine(x, y, x + (l * cos(a)).toFloat(), y + (l * sin(a)).toFloat(), p.ring)
        }
        canvas.drawText(m.getInt("tag").toString(), x + maxOf(r, 6f) + 6f, y + 12f, p.text)
    }
}

class PreviewView(c: Context) : View(c) {
    private var bmp: Bitmap? = null
    private var frame: PreviewFrame? = null
    private val paints = PreviewPaints()

    fun clear() { bmp = null; frame = null; invalidate() }

    fun show(f: PreviewFrame) {
        val b = previewBitmap(f, bmp)
        val old = frame
        bmp = b; frame = f
        if (old == null || old.w != f.w || old.h != f.h) requestLayout()
        invalidate()
    }

    override fun onMeasure(w: Int, h: Int) {
        val width = MeasureSpec.getSize(w)
        val f = frame
        val ratio = if (f != null) f.h.toFloat() / f.w else 4f / 3f
        setMeasuredDimension(width, (width * ratio).toInt())
    }

    override fun onDraw(canvas: Canvas) {
        canvas.drawColor(Color.BLACK)
        val b = bmp ?: return
        val f = frame ?: return
        drawPreview(canvas, width, height, b, f, paints)
    }
}
