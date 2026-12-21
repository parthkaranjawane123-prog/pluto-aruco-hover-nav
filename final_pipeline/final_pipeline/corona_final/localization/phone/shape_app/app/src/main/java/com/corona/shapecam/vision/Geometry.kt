package com.corona.shapecam.vision

import org.opencv.core.Mat
import org.opencv.core.MatOfInt
import org.opencv.core.MatOfPoint
import org.opencv.imgproc.Imgproc
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin
import kotlin.math.sqrt


val SHAPES = arrayOf("circle", "triangle", "square", "pentagon", "cross")
const val CIRCLE = 0
const val TRIANGLE = 1
const val SQUARE = 2
const val PENTAGON = 3
const val CROSS = 4

const val HOLE_SCALE = 0.5
const val INNER_SCALE = 0.2
const val DOT_DIST = 1.30
const val DOT_R = 0.16
const val CROSS_HALF_W = 0.4
const val MARKER_MM = 76.0

const val KIND_OUTER = 0
const val KIND_HOLE = 1

fun shapeOutline(shape: Int): Array<DoubleArray> {
    val t: DoubleArray = when (shape) {
        CIRCLE -> DoubleArray(72) { 2 * PI * it / 72 }
        TRIANGLE, PENTAGON -> { val n = if (shape == TRIANGLE) 3 else 5; DoubleArray(n) { PI / 2 + 2 * PI * it / n } }
        SQUARE -> DoubleArray(4) { PI / 4 + PI / 2 * it }
        CROSS -> {
            val w = CROSS_HALF_W
            return arrayOf(doubleArrayOf(w, 1.0), doubleArrayOf(-w, 1.0), doubleArrayOf(-w, w), doubleArrayOf(-1.0, w),
                doubleArrayOf(-1.0, -w), doubleArrayOf(-w, -w), doubleArrayOf(-w, -1.0), doubleArrayOf(w, -1.0),
                doubleArrayOf(w, -w), doubleArrayOf(1.0, -w), doubleArrayOf(1.0, w), doubleArrayOf(w, w))
        }
        else -> throw IllegalArgumentException("shape $shape")
    }
    return Array(t.size) { doubleArrayOf(cos(t[it]), sin(t[it])) }
}

private fun polyArea(p: Array<DoubleArray>): Double {
    var s = 0.0
    for (i in p.indices) {
        val j = (i + 1) % p.size
        s += p[i][0] * p[j][1] - p[i][1] * p[j][0]
    }
    return 0.5 * abs(s)
}

val UNIT_AREA = DoubleArray(5) { if (it == CIRCLE) PI else polyArea(shapeOutline(it)) }
val HARM_REF = arrayOf(doubleArrayOf(0.27, 0.14, 0.087), doubleArrayOf(0.25, 0.11, 0.07))
val CIRCLE_MAX = doubleArrayOf(0.35, 0.5)
val CROSS_A4 = doubleArrayOf(0.20, 0.15)
val CROSS_SOL = doubleArrayOf(0.86, 0.92)
val CORNER_R = DoubleArray(5) { if (it == CROSS) hypot(1.0, CROSS_HALF_W) else 1.0 }
const val RING_LO = 1.9
const val RING_HI = 4.5
val CORNER_C = doubleArrayOf(1.01, 3.02, 1.73, 1.42, 1.27)
val SIDES = intArrayOf(0, 3, 4, 5, 0)
val FOLD_N = intArrayOf(0, 3, 4, 5, 4)
val FOLD_OFF = doubleArrayOf(0.0, 0.0, PI / 4, 0.0, 0.0)

fun tagOf(shape: Int, inner: Boolean): Int = shape + if (inner) 5 else 0
fun tagShape(tag: Int): Int = tag % 5

fun pmod(a: Double, m: Double): Double { val r = a % m; return if (r < 0) r + m else r }

class Contour(val m: MatOfPoint) {
    val n: Int = m.rows()
    val xy: IntArray by lazy { IntArray(2 * n).also { if (n > 0) m.get(0, 0, it) } }
    fun x(i: Int) = xy[2 * i].toDouble()
    fun y(i: Int) = xy[2 * i + 1].toDouble()

    val area: Double by lazy {
        var s = 0.0
        val p = xy
        if (n > 0) {
            var px = p[2 * (n - 1)].toDouble(); var py = p[2 * (n - 1) + 1].toDouble()
            for (i in 0 until n) {
                val x = p[2 * i].toDouble(); val y = p[2 * i + 1].toDouble()
                s += px * y - py * x
                px = x; py = y
            }
        }
        abs(s * 0.5)
    }

    fun arcLength(): Double {
        var s = 0.0
        if (n == 0) return 0.0
        var px = x(n - 1); var py = y(n - 1)
        for (i in 0 until n) { val x = x(i); val y = y(i); s += hypot(x - px, y - py); px = x; py = y }
        return s
    }

    fun centroid(): DoubleArray {
        val mo = Imgproc.moments(m)
        if (mo.m00 <= 0) {
            var sx = 0.0; var sy = 0.0
            for (i in 0 until n) { sx += x(i); sy += y(i) }
            return doubleArrayOf(sx / n, sy / n, 0.0)
        }
        return doubleArrayOf(mo.m10 / mo.m00, mo.m01 / mo.m00, mo.m00)
    }

    fun hull(): MatOfPoint {
        val idx = MatOfInt()
        Imgproc.convexHull(m, idx)
        val ii = idx.toArray()
        idx.release()
        val out = IntArray(2 * ii.size)
        for (k in ii.indices) { out[2 * k] = xy[2 * ii[k]]; out[2 * k + 1] = xy[2 * ii[k] + 1] }
        val hm = MatOfPoint()
        hm.create(ii.size, 1, org.opencv.core.CvType.CV_32SC2)
        if (ii.isNotEmpty()) hm.put(0, 0, out)
        return hm
    }

    val hullArea: Double by lazy {
        val h = hull()
        val a = Contour(h).area
        h.release()
        a
    }

    fun boundingRect(): IntArray {
        var x0 = Int.MAX_VALUE; var y0 = Int.MAX_VALUE; var x1 = Int.MIN_VALUE; var y1 = Int.MIN_VALUE
        for (i in 0 until n) {
            val x = xy[2 * i]; val y = xy[2 * i + 1]
            if (x < x0) x0 = x; if (x > x1) x1 = x; if (y < y0) y0 = y; if (y > y1) y1 = y
        }
        return intArrayOf(x0, y0, x1 - x0 + 1, y1 - y0 + 1)
    }
}

fun harmonics(c: Contour, cx: Double, cy: Double, rMax: Double? = null): Pair<DoubleArray, Double>? {
    val n = c.n
    val r = DoubleArray(n); val th = DoubleArray(n)
    for (i in 0 until n) { val vx = c.x(i) - cx; val vy = c.y(i) - cy; r[i] = hypot(vx, vy); th[i] = atan2(vy, vx) }
    var c0 = 0.0; var dsum = 0.0
    val re = DoubleArray(3); val im = DoubleArray(3)
    for (i in 0 until n) {
        val nx = th[(i + 1) % n]; val pv = th[(i - 1 + n) % n]
        var dth = abs(pmod(nx - pv + PI, 2 * PI) - PI) * 0.5
        if (rMax != null && r[i] >= rMax) dth = 0.0
        val w = dth * r[i]
        c0 += w; dsum += dth
        for (k in 0 until 3) { val a = (k + 3) * th[i]; re[k] += w * cos(a); im[k] -= w * sin(a) }
    }
    if (c0 <= 0) return null
    val amps = DoubleArray(3) { 2.0 * hypot(re[it], im[it]) / c0 }
    return Pair(amps, dsum / (2 * PI))
}

fun classify(c: Contour, cx: Double, cy: Double, kind: Int, rMax: Double? = null): Int =
    Prof.t(Prof.CLASSIFY) { classify0(c, cx, cy, kind, rMax) }

private fun classify0(c: Contour, cx: Double, cy: Double, kind: Int, rMax: Double?): Int {
    val h = harmonics(c, cx, cy, rMax) ?: return -1
    val (amps, cover) = h
    if (cover < 0.75) return -1
    val a = c.area
    val hullA = c.hullArea
    val sol = if (hullA > 0) a / hullA else 0.0
    if (rMax == null && (sol < CROSS_SOL[kind] || amps[1] > CROSS_A4[kind])) {
        if (amps[1] > 0.6 * CROSS_A4[kind]) return CROSS
    } else if (rMax != null && amps[1] > CROSS_A4[kind]) {
        return CROSS
    }
    val norm = DoubleArray(3) { amps[it] / HARM_REF[kind][it] }
    var i = 0
    for (k in 1 until 3) if (norm[k] > norm[i]) i = k
    if (norm[i] < CIRCLE_MAX[kind]) return CIRCLE
    val srt = norm.sortedArray()
    if (srt[1] > 0.7 * srt[2]) return -1
    return intArrayOf(TRIANGLE, SQUARE, PENTAGON)[i]
}

fun foldAngle(c: Contour, cx: Double, cy: Double, shape: Int, rMax: Double? = null): Pair<Int, Double>? {
    if (shape < 0 || FOLD_N[shape] == 0) return null
    val nf = FOLD_N[shape]; val off = FOLD_OFF[shape]
    val n = c.n
    val r = DoubleArray(n); val th = DoubleArray(n)
    for (i in 0 until n) { val vx = c.x(i) - cx; val vy = c.y(i) - cy; r[i] = hypot(vx, vy); th[i] = atan2(vy, vx) }
    var re = 0.0; var im = 0.0
    for (i in 0 until n) {
        var dth = abs(pmod(th[(i + 1) % n] - th[(i - 1 + n) % n] + PI, 2 * PI) - PI) * 0.5
        if (rMax != null && r[i] >= rMax) dth = 0.0
        val w = dth * r[i]
        re += w * cos(nf * th[i]); im -= w * sin(nf * th[i])
    }
    if (hypot(re, im) <= 0) return null
    return Pair(nf, -atan2(im, re) / nf - off)
}

fun sideFitR(c: Contour, n: Int): Double? {
    if (c.n < 4 * n) return null
    val hull = c.hull()
    val approx = Mat()
    val rough: DoubleArray
    try {
        Imgproc.approxPolyN(hull, approx, n)
        if (approx.total().toInt() != n) return null
        val tmp = Mat()
        approx.convertTo(tmp, org.opencv.core.CvType.CV_64FC2)
        rough = DoubleArray(2 * n)
        tmp.get(0, 0, rough)
        tmp.release()
    } catch (e: Exception) {
        return null
    } finally {
        hull.release(); approx.release()
    }
    val lines = ArrayList<DoubleArray>(n)
    for (k in 0 until n) {
        val ax = rough[2 * k]; val ay = rough[2 * k + 1]
        val bx = rough[2 * ((k + 1) % n)]; val by = rough[2 * ((k + 1) % n) + 1]
        val abx = bx - ax; val aby = by - ay
        val l2 = abx * abx + aby * aby
        if (l2 < 4.0) return null
        val sl = sqrt(l2)
        var cnt = 0; var sx = 0.0; var sy = 0.0
        val selX = DoubleArray(c.n); val selY = DoubleArray(c.n)
        for (i in 0 until c.n) {
            val px = c.x(i) - ax; val py = c.y(i) - ay
            val t = (px * abx + py * aby) / l2
            val dist = abs(px * -aby + py * abx) / sl
            if (t > 0.2 && t < 0.8 && dist < 2.0) { selX[cnt] = c.x(i); selY[cnt] = c.y(i); sx += c.x(i); sy += c.y(i); cnt++ }
        }
        if (cnt < 3) return null
        val mx = sx / cnt; val my = sy / cnt
        var sxx = 0.0; var sxy = 0.0; var syy = 0.0
        for (i in 0 until cnt) { val dx = selX[i] - mx; val dy = selY[i] - my; sxx += dx * dx; sxy += dx * dy; syy += dy * dy }
        val tr = sxx + syy; val det = sxx * syy - sxy * sxy
        val lam = tr / 2 + sqrt(maxOf(tr * tr / 4 - det, 0.0))
        var dx: Double; var dy: Double
        if (abs(sxy) > 1e-12) { dx = lam - syy; dy = sxy } else if (sxx >= syy) { dx = 1.0; dy = 0.0 } else { dx = 0.0; dy = 1.0 }
        val dn = hypot(dx, dy); dx /= dn; dy /= dn
        lines.add(doubleArrayOf(mx, my, dx, dy))
    }
    val vx = DoubleArray(n); val vy = DoubleArray(n)
    for (k in 0 until n) {
        val l1 = lines[(k - 1 + n) % n]; val l2 = lines[k]
        val a11 = l1[2]; val a12 = -l2[2]; val a21 = l1[3]; val a22 = -l2[3]
        val det = a11 * a22 - a12 * a21
        if (abs(det) < 1e-6) return null
        val bx = l2[0] - l1[0]; val by = l2[1] - l1[1]
        val s0 = (bx * a22 - a12 * by) / det
        vx[k] = l1[0] + s0 * l1[2]; vy[k] = l1[1] + s0 * l1[3]
    }
    val cx = vx.average(); val cy = vy.average()
    var s = 0.0
    for (k in 0 until n) s += hypot(vx[k] - cx, vy[k] - cy)
    return s / n
}
