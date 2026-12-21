package com.corona.shapecam

import android.content.Context
import android.graphics.Canvas
import android.graphics.DashPathEffect
import android.graphics.Paint
import android.graphics.Path
import android.graphics.Typeface
import android.view.View
import com.corona.shapecam.traj.Formation
import com.corona.shapecam.traj.TrajParams
import com.corona.shapecam.traj.circleSlots
import com.corona.shapecam.traj.lineSlots
import kotlin.math.PI
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin

class FormationView(c: Context, font: Typeface, fontMed: Typeface) : View(c) {
    private var p: TrajParams? = null
    private var n = 1
    private var drones: Map<Int, DoubleArray> = emptyMap()
    private var targets: List<SentTarget>? = null
    private val t0 = System.nanoTime()
    private val dp = resources.displayMetrics.density

    private val grid = Paint().apply { color = 0xFF222222.toInt(); strokeWidth = 1f }
    private val shape = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = 0xFF4A4A4A.toInt(); style = Paint.Style.STROKE; strokeWidth = 1.5f * dp }
    private val slotP = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = 0xFFBDBDBD.toInt(); style = Paint.Style.STROKE; strokeWidth = 1.5f * dp }
    private val fill = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = 0xFFE6E6E6.toInt(); style = Paint.Style.FILL }
    private val sent = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = 0xFF4CAF50.toInt(); style = Paint.Style.FILL }
    private val dim = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = 0xFF8A8A8A.toInt(); textSize = 11f * dp; typeface = font }
    private val label = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = 0xFFE6E6E6.toInt(); textSize = 11f * dp; typeface = fontMed }
    private val dash = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = 0xFF3A3A3A.toInt(); style = Paint.Style.STROKE; strokeWidth = 1f * dp; pathEffect = DashPathEffect(floatArrayOf(4 * dp, 4 * dp), 0f)
    }
    private val curve = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = 0xFF6A6A6A.toInt(); style = Paint.Style.STROKE; strokeWidth = 1.5f * dp }

    fun update(p: TrajParams?, n: Int, drones: Map<Int, DoubleArray>, targets: List<SentTarget>?) {
        this.p = p; this.n = max(1, n); this.drones = drones; this.targets = targets
        invalidate()
    }

    override fun onMeasure(w: Int, h: Int) {
        val width = MeasureSpec.getSize(w)
        setMeasuredDimension(width, (300 * dp).toInt())
    }

    private fun slotsOf(q: TrajParams): List<DoubleArray> =
        if (q.formation == Formation.LINE) lineSlots(q.cx, q.cy, q.headingDeg, q.spacing, n, q.height)
        else circleSlots(q.cx, q.cy, q.radius, n, q.height, q.startAngleDeg)

    private fun phaseOf(q: TrajParams, k: Double): Double = when (q.formation) {
        Formation.LINE -> k * Math.toRadians(q.phaseStepDeg ?: (360.0 / n))
        Formation.CIRCLE -> q.crests * 2 * PI * k / n
    }

    override fun onDraw(canvas: Canvas) {
        val q = p
        if (q == null) { canvas.drawText("Check the numbers below", 0f, 16 * dp, dim); return }
        val sideH = 84 * dp
        val topH = height - sideH - 14 * dp
        drawTop(canvas, q, 0f, 0f, width.toFloat(), topH)
        drawSide(canvas, q, 0f, topH + 14 * dp, width.toFloat(), sideH)
        if (targets == null && q.amplitude > 0 && q.freqHz > 0) postInvalidateDelayed(33)
    }

    private fun drawTop(c: Canvas, q: TrajParams, x0: Float, y0: Float, w: Float, h: Float) {
        val slots = slotsOf(q)
        val pts = ArrayList<DoubleArray>(slots)
        pts.addAll(drones.values); targets?.forEach { pts.add(it.p) }
        pts.add(doubleArrayOf(q.cx, q.cy))
        var xl = pts.minOf { it[0] }; var xh = pts.maxOf { it[0] }
        var yl = pts.minOf { it[1] }; var yh = pts.maxOf { it[1] }
        val span = max(max(xh - xl, yh - yl), 1.0) + 0.4
        val mx = (xl + xh) / 2; val my = (yl + yh) / 2
        val pad = 16 * dp
        val s = min((w - 2 * pad) / span, (h - 2 * pad) / span).toFloat()
        val cx = x0 + w / 2; val cy = y0 + h / 2
        fun px(x: Double) = cx + ((x - mx) * s).toFloat()
        fun py(y: Double) = cy - ((y - my) * s).toFloat()
        xl = mx - (w / 2) / s; xh = mx + (w / 2) / s; yl = my - (h / 2) / s; yh = my + (h / 2) / s
        var g = Math.ceil(xl / 0.5) * 0.5
        while (g <= xh) { c.drawLine(px(g), y0, px(g), y0 + h, grid); g += 0.5 }
        g = Math.ceil(yl / 0.5) * 0.5
        while (g <= yh) { c.drawLine(x0, py(g), x0 + w, py(g), grid); g += 0.5 }
        if (q.formation == Formation.LINE) {
            if (n > 1) c.drawLine(px(slots.first()[0]), py(slots.first()[1]), px(slots.last()[0]), py(slots.last()[1]), shape)
        } else {
            c.drawCircle(px(q.cx), py(q.cy), (q.radius * s).toFloat(), shape)
        }
        val k = 5 * dp
        c.drawLine(px(q.cx) - k, py(q.cy), px(q.cx) + k, py(q.cy), shape)
        c.drawLine(px(q.cx), py(q.cy) - k, px(q.cx), py(q.cy) + k, shape)
        val r = 9 * dp
        val yaw = Math.toRadians(q.yawDeg)
        for ((i, sl) in slots.withIndex()) {
            val x = px(sl[0]); val y = py(sl[1])
            c.drawCircle(x, y, r, slotP)
            c.drawLine(x + (r * cos(yaw)).toFloat(), y - (r * sin(yaw)).toFloat(),
                x + (1.9f * r * cos(yaw)).toFloat(), y - (1.9f * r * sin(yaw)).toFloat(), slotP)
            val t = "$i"
            c.drawText(t, x - dim.measureText(t) / 2, y + 4 * dp, dim)
        }
        for ((id, d) in drones) {
            c.drawCircle(px(d[0]), py(d[1]), 4 * dp, fill)
            c.drawText("$id", px(d[0]) + 6 * dp, py(d[1]) - 6 * dp, label)
        }
        targets?.forEach { t -> c.drawCircle(px(t.p[0]), py(t.p[1]), 3 * dp, sent) }
        val ax = x0 + 4 * dp; val ay = y0 + h - 4 * dp; val l = 18 * dp
        c.drawLine(ax, ay, ax + l, ay, slotP); c.drawLine(ax, ay, ax, ay - l, slotP)
        c.drawText("x", ax + l + 3 * dp, ay + 4 * dp, dim); c.drawText("y", ax - 3 * dp, ay - l - 4 * dp, dim)
        c.drawText("grid 0.5 m", x0 + w - dim.measureText("grid 0.5 m"), y0 + h - 4 * dp, dim)
    }

    private fun drawSide(c: Canvas, q: TrajParams, x0: Float, y0: Float, w: Float, h: Float) {
        val a = max(q.amplitude, 0.0)
        val lab = 44 * dp
        val pl = x0 + lab; val pr = x0 + w - 10 * dp
        val top = y0 + 8 * dp; val bot = y0 + h - 36 * dp
        val zMid = (top + bot) / 2
        val zs = if (a > 0) (bot - top) / 2 / a else 0.0
        fun pz(z: Double) = (zMid - (z - q.height) * zs).toFloat()
        c.drawLine(pl, zMid, pr, zMid, dash)
        c.drawText("%.2f".format(q.height), x0, zMid + 4 * dp, dim)
        if (a > 0) {
            c.drawLine(pl, top, pr, top, grid); c.drawLine(pl, bot, pr, bot, grid)
            c.drawText("%.2f".format(q.height + a), x0, top + 4 * dp, dim)
            c.drawText("%.2f".format(q.height - a), x0, bot + 4 * dp, dim)
        }
        val line = q.formation == Formation.LINE
        val uMax = if (line) max(n - 1, 1).toDouble() else n.toDouble()
        fun pu(u: Double) = (pl + 8 * dp + (u / uMax) * (pr - pl - 16 * dp)).toFloat()
        val cap = if (line) "z along the line, slot 0 to ${n - 1}" else "z round the circle, slot 0 to ${n - 1}"
        c.drawText(cap, pr - dim.measureText(cap), y0 + h - 4 * dp, dim)
        val tg = targets
        if (tg != null) {
            val bySlot = tg.sortedBy { it.slot }
            val path = Path()
            for ((j, t) in bySlot.withIndex()) {
                val x = pu(t.slot.toDouble()); val y = (zMid - (t.p[2] - q.height) * zs).toFloat()
                if (j == 0) path.moveTo(x, y) else path.lineTo(x, y)
            }
            if (!line && bySlot.isNotEmpty()) path.lineTo(pu(n.toDouble()), (zMid - (bySlot[0].p[2] - q.height) * zs).toFloat())
            c.drawPath(path, curve)
            for (t in bySlot) {
                c.drawCircle(pu(t.slot.toDouble()), (zMid - (t.p[2] - q.height) * zs).toFloat(), 4 * dp, sent)
                val s = "${t.slot}"
                c.drawText(s, pu(t.slot.toDouble()) - dim.measureText(s) / 2, bot + 14 * dp, dim)
            }
            return
        }
        if (a <= 0 || q.freqHz <= 0) return
        val wt = 2 * PI * q.freqHz * (System.nanoTime() - t0) / 1e9
        val path = Path()
        val steps = 120
        for (i in 0..steps) {
            val u = uMax * i / steps
            val z = q.height + a * sin(wt - phaseOf(q, u))
            if (i == 0) path.moveTo(pu(u), pz(z)) else path.lineTo(pu(u), pz(z))
        }
        c.drawPath(path, curve)
        for (k in 0 until n) {
            val z = q.height + a * sin(wt - phaseOf(q, k.toDouble()))
            c.drawCircle(pu(k.toDouble()), pz(z), 4 * dp, fill)
            val t = "$k"
            c.drawText(t, pu(k.toDouble()) - dim.measureText(t) / 2, bot + 14 * dp, dim)
        }
    }
}
