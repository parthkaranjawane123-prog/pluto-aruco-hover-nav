package com.corona.shapecam

import android.app.Activity
import android.content.Context
import android.graphics.Bitmap
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.graphics.Rect
import android.graphics.RectF
import android.graphics.Typeface
import android.graphics.drawable.GradientDrawable
import android.media.Image
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.util.TypedValue
import android.view.Gravity
import android.view.View
import android.view.WindowManager
import android.widget.Button
import android.widget.LinearLayout
import android.widget.ScrollView
import android.widget.TextView
import org.json.JSONArray
import org.json.JSONObject
import org.opencv.android.OpenCVLoader
import org.opencv.calib3d.Calib3d
import org.opencv.core.CvType
import org.opencv.core.Mat
import org.opencv.core.MatOfDouble
import org.opencv.core.MatOfPoint2f
import org.opencv.core.MatOfPoint3f
import org.opencv.core.Point
import org.opencv.core.Point3
import org.opencv.core.Size
import org.opencv.core.TermCriteria
import org.opencv.imgproc.Imgproc
import java.io.File
import kotlin.math.abs
import kotlin.math.atan
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.sqrt

class CalibrateActivity : Activity() {
    companion object {
        const val COLS = 9
        const val ROWS = 6
        const val SQUARE_M = 0.025
        const val TILT_DEG = 20.0
        const val GX = 8; const val GY = 5
        const val MIN_VIEWS = 15
        const val MIN_TILTED = 6
        const val MAX_VIEWS = 40
    }

    private val ui = Handler(Looper.getMainLooper())
    private lateinit var font: Typeface
    private lateinit var fontMed: Typeface
    private lateinit var preview: CalibPreview
    private lateinit var counts: TextView
    private lateinit var result: TextView
    private lateinit var solveBtn: Button
    private lateinit var saveBtn: Button
    private lateinit var undoBtn: Button
    private var camera: CameraController? = null
    private var prefs = Prefs()

    private val lock = Any()
    private val views = ArrayList<DoubleArray>()
    private val tiltedFlags = ArrayList<Boolean>()
    private val cover = IntArray(GX * GY)
    private var lastCorners: DoubleArray? = null
    private var lastAcceptMs = 0L
    private var frameN = 0
    private var w = 0; private var h = 0
    private var up = Upright(0, 1, 1)
    private var pick: CamChoice? = null
    private var buf = ByteArray(0)
    private var full: Mat? = null
    @Volatile private var solving = false
    private var solved: CalibImport.Calib? = null
    private var solvedRms = 0.0

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        OpenCVLoader.initLocal()
        font = Typeface.Builder(assets, "Inter.ttf").setFontVariationSettings("'wght' 400").build()
        fontMed = Typeface.Builder(assets, "Inter.ttf").setFontVariationSettings("'wght' 600").build()
        window.statusBarColor = 0xFF0E0E0E.toInt(); window.navigationBarColor = 0xFF0E0E0E.toInt()
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        prefs = Prefs.load(this)
        setContentView(build())
    }

    override fun onResume() {
        super.onResume()
        if (TrackerService.status?.running == true) { result.text = "Stop tracking first: the camera is in use."; return }
        val c = CameraController(this, ::onImage) { msg -> ui.post { result.text = msg } }
        camera = c
        val p = pickCamera(c.manager, prefs.fps, prefs.widestLens) ?: run { result.text = "No back camera"; return }
        pick = p
        c.open(camConfig(p, prefs).copy(autoExposure = true))
    }

    override fun onPause() {
        super.onPause()
        camera?.shutdown(); camera = null
    }

    private fun dp(v: Int) = TypedValue.applyDimension(TypedValue.COMPLEX_UNIT_DIP, v.toFloat(), resources.displayMetrics).toInt()
    private fun text(s: String, size: Float = 14f, color: Int = 0xFFE6E6E6.toInt(), medium: Boolean = false) = TextView(this).apply {
        text = s; textSize = size; setTextColor(color); typeface = if (medium) fontMed else font; fontFeatureSettings = "tnum"
    }
    private fun styleButton(b: Button, enabled: Boolean) {
        b.background = GradientDrawable().apply { cornerRadius = dp(4).toFloat(); setColor(0xFF181818.toInt()); setStroke(dp(1), 0xFF2E2E2E.toInt()) }
        b.setTextColor(if (enabled) 0xFFE6E6E6.toInt() else 0xFF555555.toInt()); b.isEnabled = enabled
    }
    private fun button(label: String, onClick: () -> Unit) = Button(this).apply {
        text = label; isAllCaps = false; textSize = 14f; typeface = fontMed; minHeight = 0; minimumHeight = 0; minWidth = 0; minimumWidth = 0
        setPadding(dp(14), dp(8), dp(14), dp(8)); stateListAnimator = null; setOnClickListener { onClick() }; styleButton(this, true)
    }

    private fun build(): View {
        val col = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL; setPadding(dp(16), dp(16), dp(16), dp(24)) }
        val mw = LinearLayout.LayoutParams.MATCH_PARENT; val wc = LinearLayout.LayoutParams.WRAP_CONTENT
        fun add(v: View, top: Int = 0) = col.addView(v, LinearLayout.LayoutParams(mw, wc).apply { topMargin = dp(top) })
        add(text("Calibrate", 20f, medium = true))
        val boardBtn = button("Download board PDF") {
            result.text = try { BoardPdf.saveAndOpen(this) } catch (e: Exception) { "Board PDF: ${e.message}" }
        }
        add(boardBtn, 8)
        counts = text("Views 0   tilted 0   grid 0 %", 14f)
        add(counts, 8)
        undoBtn = button("Undo last") { undo() }
        solveBtn = button("Solve") { solve() }
        saveBtn = button("Save") { save() }
        val row = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            listOf(undoBtn, solveBtn, saveBtn).forEachIndexed { i, b ->
                addView(b, LinearLayout.LayoutParams(wc, wc).apply { if (i > 0) leftMargin = dp(8) })
            }
        }
        add(row, 10)
        result = text("", 13f)
        add(result, 10)
        preview = CalibPreview(this)
        col.addView(preview, LinearLayout.LayoutParams(wc, wc).apply { topMargin = dp(10); gravity = android.view.Gravity.CENTER_HORIZONTAL })
        add(text("1. Print the board (Download board PDF above) at 100 % and tape it flat on card.\n" +
            "2. Hold the board 1-2 m from the camera, all of it in view. Hold it still: a view is taken when it is still.\n" +
            "3. Fill the grid: move the board so every part of the picture is covered, the corners too.\n" +
            "4. Tilt it 30-45 degrees, left, right, up and down, for at least $MIN_TILTED views.\n" +
            "5. Solve when the grid is filled ($MIN_VIEWS views or more), then Save.\n" +
            "Uses the tracking settings (${prefs.fps} fps, focus at ${prefs.camHeightM} m) with automatic exposure.",
            13f, 0xFF8A8A8A.toInt()), 12)
        styleButton(solveBtn, false); styleButton(saveBtn, false); styleButton(undoBtn, false)
        return ScrollView(this).apply {
            setBackgroundColor(0xFF0E0E0E.toInt()); addView(col)
            setOnApplyWindowInsetsListener { v, ins ->
                val b = ins.getInsets(android.view.WindowInsets.Type.systemBars() or android.view.WindowInsets.Type.displayCutout())
                v.setPadding(b.left, b.top, b.right, b.bottom); ins
            }
        }
    }

    private fun refreshCounts() {
        val n: Int; val t: Int; val g: Int
        synchronized(lock) { n = views.size; t = tiltedFlags.count { it }; g = cover.count { it > 0 } * 100 / cover.size }
        counts.text = "Views $n   tilted $t   grid $g %" + when {
            n < MIN_VIEWS -> "\nSolve needs $MIN_VIEWS views"
            t < MIN_TILTED -> "\nSolve needs $MIN_TILTED tilted views: tilt the board 20-45 deg (left, right, up, down)"
            else -> ""
        }
        styleButton(undoBtn, n > 0 && !solving)
        styleButton(solveBtn, n >= MIN_VIEWS && t >= MIN_TILTED && !solving)
        styleButton(saveBtn, solved != null && !solving)
    }

    private fun onImage(img: Image) {
        frameN++
        if (solving || frameN % (if (prefs.fps >= 60) 4 else 2) != 0) return
        if (w == 0) {
            w = img.width; h = img.height; buf = ByteArray(w * h); full = Mat(h, w, CvType.CV_8UC1)
            up = Upright(camera?.sensorRotation(pick?.id ?: "0") ?: 0, w, h)
        }
        val yp = img.planes[0]; val yb = yp.buffer
        if (yp.rowStride == w) { yb.position(0); yb.get(buf, 0, w * h) } else for (y in 0 until h) { yb.position(y * yp.rowStride); yb.get(buf, y * w, w) }
        val m = full!!; m.put(0, 0, buf)
        val half = Mat(); Imgproc.resize(m, half, Size(), 0.5, 0.5, Imgproc.INTER_AREA)
        val c = MatOfPoint2f()
        val found = Calib3d.findChessboardCorners(half, Size(COLS.toDouble(), ROWS.toDouble()), c,
            Calib3d.CALIB_CB_ADAPTIVE_THRESH or Calib3d.CALIB_CB_NORMALIZE_IMAGE or Calib3d.CALIB_CB_FAST_CHECK)
        var corners: DoubleArray? = null
        var state = "Board not found"
        if (found) {
            val pts = c.toArray().map { Point(it.x * 2 + 0.5, it.y * 2 + 0.5) }
            val cf = MatOfPoint2f(*pts.toTypedArray())
            val sq = hypot(pts[1].x - pts[0].x, pts[1].y - pts[0].y)
            val win = max(3, (sq / 3).toInt())
            Imgproc.cornerSubPix(m, cf, Size(win.toDouble(), win.toDouble()), Size(-1.0, -1.0),
                TermCriteria(TermCriteria.EPS + TermCriteria.COUNT, 40, 0.01))
            val a = cf.toArray()
            corners = DoubleArray(2 * a.size) { if (it % 2 == 0) a[it / 2].x else a[it / 2].y }
            cf.release()
            state = consider(corners)
        } else {
            lastCorners = null
        }
        half.release(); c.release()
        val pv = makePreview(corners)
        ui.post { preview.show(pv, state); refreshCounts() }
    }

    private fun consider(cn: DoubleArray): String {
        val prev = lastCorners
        lastCorners = cn
        if (prev == null) return "Hold still"
        var move = 0.0
        for (i in 0 until cn.size / 2) move = max(move, hypot(cn[2 * i] - prev[2 * i], cn[2 * i + 1] - prev[2 * i + 1]))
        if (move > 2.0) return "Hold still"
        val now = System.currentTimeMillis()
        if (now - lastAcceptMs < 700) return "Hold still"
        val tilted = boardTiltDeg(cn) > TILT_DEG
        synchronized(lock) {
            if (views.size >= MAX_VIEWS) return "Enough views: Solve"
            val cells = HashSet<Int>()
            for (i in 0 until cn.size / 2) cells.add(cellOf(cn[2 * i], cn[2 * i + 1]))
            val newCells = cells.count { cover[it] < 2 }
            val wantTilt = tilted && tiltedFlags.count { it } < 12
            if (newCells == 0 && !wantTilt) return "Move the board somewhere new, or tilt it"
            views.add(cn.copyOf()); tiltedFlags.add(tilted)
            for (k in cells) cover[k]++
            lastAcceptMs = now
        }
        return if (tilted) "View kept (tilted)" else "View kept"
    }

    private fun cellOf(x: Double, y: Double): Int {
        val gx = (x / w * GX).toInt().coerceIn(0, GX - 1); val gy = (y / h * GY).toInt().coerceIn(0, GY - 1)
        return gy * GX + gx
    }

    private var kTilt: Mat? = null

    private fun boardTiltDeg(cn: DoubleArray): Double {
        val k = kTilt ?: run {
            val fac = camera?.let { c -> pick?.let { factoryCalib(c.manager, it.id, w, h) } }
            val f = fac?.K?.get(0) ?: (w / 2.0 / Math.tan(Math.toRadians(35.0)))
            val m = Mat(3, 3, CvType.CV_64F)
            m.put(0, 0, f, 0.0, fac?.K?.get(2) ?: (w / 2.0), 0.0, fac?.K?.get(4) ?: f, fac?.K?.get(5) ?: (h / 2.0), 0.0, 0.0, 1.0)
            kTilt = m; m
        }
        val obj = MatOfPoint3f(*Array(COLS * ROWS) { Point3((it % COLS) * SQUARE_M, (it / COLS) * SQUARE_M, 0.0) })
        val img = MatOfPoint2f(*Array(cn.size / 2) { Point(cn[2 * it], cn[2 * it + 1]) })
        val rv = Mat(); val tv = Mat()
        return try {
            if (!Calib3d.solvePnP(obj, img, k, MatOfDouble(), rv, tv)) Math.toDegrees(Math.atan(tiltOf(cn)))
            else {
                val r = Mat(); Calib3d.Rodrigues(rv, r)
                val r22 = r.get(2, 2)[0]; r.release()
                Math.toDegrees(Math.acos(abs(r22).coerceIn(0.0, 1.0)))
            }
        } finally { obj.release(); img.release(); rv.release(); tv.release() }
    }

    private fun tiltOf(cn: DoubleArray): Double {
        fun p(r: Int, c: Int) = doubleArrayOf(cn[2 * (r * COLS + c)], cn[2 * (r * COLS + c) + 1])
        fun len(a: DoubleArray, b: DoubleArray) = hypot(a[0] - b[0], a[1] - b[1])
        val tl = p(0, 0); val tr = p(0, COLS - 1); val bl = p(ROWS - 1, 0); val br = p(ROWS - 1, COLS - 1)
        val top = len(tl, tr); val bottom = len(bl, br); val left = len(tl, bl); val right = len(tr, br)
        return max(abs(top - bottom) / (top + bottom), abs(left - right) / (left + right)) * 2
    }

    private fun undo() {
        synchronized(lock) {
            if (views.isEmpty()) return
            val cn = views.removeAt(views.size - 1); tiltedFlags.removeAt(tiltedFlags.size - 1)
            val cells = HashSet<Int>()
            for (i in 0 until cn.size / 2) cells.add(cellOf(cn[2 * i], cn[2 * i + 1]))
            for (k in cells) cover[k] = max(0, cover[k] - 1)
        }
        solved = null
        refreshCounts()
    }

    private fun makePreview(corners: DoubleArray?): PreviewData {
        val sc = 4; val pw = w / sc; val ph = h / sc
        val small = Upright(up.rot, pw, ph)
        val px = IntArray(pw * ph)
        for (y in 0 until ph) { val row = y * sc * w; for (x in 0 until pw) { val g = buf[row + x * sc].toInt() and 0xFF; px[small.index(x, y)] = (0xFF shl 24) or (g shl 16) or (g shl 8) or g } }
        val cov: IntArray; synchronized(lock) { cov = cover.copyOf() }
        return PreviewData(small.uw, small.uh, sc, px, corners, cov, up)
    }

    private fun solve() {
        if (solving) return
        solving = true; solved = null
        result.text = "Solving..."
        refreshCounts()
        val data: List<DoubleArray>; synchronized(lock) { data = views.map { it.copyOf() } }
        Thread {
            val r = try { calibrate(data) } catch (e: Exception) { null to (e.message ?: "failed") }
            ui.post {
                solving = false
                val (c, msg) = r
                solved = c
                result.text = msg
                refreshCounts()
            }
        }.start()
    }

    private fun calibrate(data: List<DoubleArray>): Pair<CalibImport.Calib?, String> {
        val obj = MatOfPoint3f(*Array(COLS * ROWS) { Point3((it % COLS) * SQUARE_M, (it / COLS) * SQUARE_M, 0.0) })
        fun run(sel: List<DoubleArray>): Triple<Double, Mat, Mat>? {
            val objs = sel.map { obj as Mat }
            val imgs = sel.map { v -> MatOfPoint2f(*Array(v.size / 2) { Point(v[2 * it], v[2 * it + 1]) }) as Mat }
            val k = Mat(); val d = Mat(); val rv = ArrayList<Mat>(); val tv = ArrayList<Mat>()
            val rms = Calib3d.calibrateCamera(objs, imgs, Size(w.toDouble(), h.toDouble()), k, d, rv, tv, 0)
            val errs = DoubleArray(sel.size)
            for (i in sel.indices) {
                val proj = MatOfPoint2f()
                Calib3d.projectPoints(obj, rv[i], tv[i], k, MatOfDouble(d), proj)
                val a = proj.toArray(); val v = sel[i]
                var s = 0.0
                for (j in a.indices) { val dx = a[j].x - v[2 * j]; val dy = a[j].y - v[2 * j + 1]; s += dx * dx + dy * dy }
                errs[i] = sqrt(s / a.size)
            }
            lastErrs = errs
            return Triple(rms, k, d)
        }
        if (data.size < 10) return null to "Too few views"
        var sel = data
        var res = run(sel) ?: return null to "Solve failed"
        val e = lastErrs.sortedArray(); val med = e[e.size / 2]
        val keep = sel.indices.filter { lastErrs[it] <= max(2.5 * med, 0.6) }
        var dropped = 0
        if (keep.size >= 12 && keep.size < sel.size) {
            dropped = sel.size - keep.size
            sel = keep.map { sel[it] }
            res = run(sel) ?: return null to "Solve failed"
        }
        val (rms, kM, dM) = res
        val k = DoubleArray(9); kM.get(0, 0, k)
        val dd = DoubleArray((dM.total()).toInt()); dM.get(0, 0, dd)
        val d5 = DoubleArray(5) { if (it < dd.size) dd[it] else 0.0 }
        val fovH = Math.toDegrees(2 * atan(w / (2 * k[0])))
        val quality = when { rms < 0.5 -> "good"; rms < 1.0 -> "usable"; else -> "poor: redo with sharper, stiller views" }
        writeViews(sel, rms, k, d5)
        val c = CalibImport.Calib(K = k, D = d5, model = "standard", size = intArrayOf(w, h),
            device = android.os.Build.MODEL, fps = prefs.fps, camera = pick?.id)
        solvedRms = rms
        val msg = "Error %.2f px (%s), %d views%s\nfx %.1f  fy %.1f  cx %.1f  cy %.1f\nk1 %.4f  k2 %.4f  p1 %.5f  p2 %.5f  k3 %.4f\nField of view %.1f deg across".format(
            rms, quality, sel.size, if (dropped > 0) " ($dropped worst dropped)" else "", k[0], k[4], k[2], k[5],
            d5[0], d5[1], d5[2], d5[3], d5[4], fovH)
        return c to msg
    }
    private var lastErrs = DoubleArray(0)

    private fun writeViews(sel: List<DoubleArray>, rms: Double, k: DoubleArray, d: DoubleArray) {
        val j = JSONObject()
        j.put("pattern", JSONArray(listOf(COLS, ROWS))); j.put("square_m", SQUARE_M)
        j.put("size", JSONArray(listOf(w, h))); j.put("fps", prefs.fps); j.put("device", android.os.Build.MODEL)
        j.put("rms", rms); j.put("K", JSONArray(k.toList())); j.put("D", JSONArray(d.toList()))
        j.put("views", JSONArray(sel.map { JSONArray(it.toList()) }))
        File(getExternalFilesDir(null), "calib_views.json").writeText(j.toString())
    }

    private fun save() {
        val c = solved ?: return
        val f = File(getExternalFilesDir(null), "calib.json")
        val old = if (f.exists()) try { CalibImport.fromJsonText(f.readText()) } catch (_: Exception) { null } else null
        f.writeText(CalibImport.toJson(CalibImport.merge(old, c)))
        result.text = result.text.toString() + "\nSaved. Used from the next Start."
        styleButton(saveBtn, false)
        solved = null
    }
}

class PreviewData(val w: Int, val h: Int, val scale: Int, val argb: IntArray, val corners: DoubleArray?, val cover: IntArray,
                  val up: Upright)

class CalibPreview(c: Context) : View(c) {
    private var bmp: Bitmap? = null
    private var data: PreviewData? = null
    private var state = ""
    private val pBmp = Paint(Paint.FILTER_BITMAP_FLAG)
    private val pGrid = Paint().apply { style = Paint.Style.STROKE; strokeWidth = 1f; color = 0x80FFFFFF.toInt() }
    private val pCell = Paint().apply { style = Paint.Style.FILL }
    private val pDot = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = 0xFF4CAF50.toInt() }
    private val pText = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = Color.WHITE; textSize = 34f }

    fun show(d: PreviewData, s: String) {
        val b = bmp?.takeIf { it.width == d.w && it.height == d.h } ?: Bitmap.createBitmap(d.w, d.h, Bitmap.Config.ARGB_8888)
        b.setPixels(d.argb, 0, d.w, 0, 0, d.w, d.h); bmp = b; data = d; state = s
        invalidate()
    }

    override fun onMeasure(w: Int, h: Int) {
        val d = data
        val ratio = if (d != null) d.h.toFloat() / d.w else 4f / 3f
        val maxH = resources.displayMetrics.heightPixels * 0.55f
        val width = minOf(MeasureSpec.getSize(w).toFloat(), maxH / ratio)
        setMeasuredDimension(width.toInt(), (width * ratio).toInt())
    }

    override fun onDraw(canvas: Canvas) {
        canvas.drawColor(Color.BLACK)
        val b = bmp ?: return; val d = data ?: return
        canvas.drawBitmap(b, Rect(0, 0, b.width, b.height), RectF(0f, 0f, width.toFloat(), height.toFloat()), pBmp)
        val up = d.up
        val k = width.toFloat() / up.uw
        val cw = up.w / CalibrateActivity.GX.toDouble(); val ch = up.h / CalibrateActivity.GY.toDouble()
        for (gy in 0 until CalibrateActivity.GY) for (gx in 0 until CalibrateActivity.GX) {
            val a = up.map(gx * cw, gy * ch); val b2 = up.map((gx + 1) * cw, (gy + 1) * ch)
            val r = RectF((minOf(a[0], b2[0]) * k).toFloat(), (minOf(a[1], b2[1]) * k).toFloat(),
                (maxOf(a[0], b2[0]) * k).toFloat(), (maxOf(a[1], b2[1]) * k).toFloat())
            val n = d.cover[gy * CalibrateActivity.GX + gx]
            if (n > 0) {
                pCell.color = if (n >= 2) 0x404CAF50 else 0x204CAF50
                canvas.drawRect(r, pCell)
            }
            canvas.drawRect(r, pGrid)
        }
        d.corners?.let { c -> for (i in 0 until c.size / 2) {
            val p = up.map(c[2 * i], c[2 * i + 1]); canvas.drawCircle((p[0] * k).toFloat(), (p[1] * k).toFloat(), 4f, pDot)
        } }
        canvas.drawText(state, 16f, height - 16f, pText)
    }
}
