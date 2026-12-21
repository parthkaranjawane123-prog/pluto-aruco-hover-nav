package com.corona.shapecam.tag

import com.corona.shapecam.vision.Gray
import kotlin.math.abs
import kotlin.math.ceil
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sqrt


fun sampleAt(img: Gray, x: Double, y: Double): Double {
    if (x < 0.0 || y < 0.0 || x > img.w - 1.001 || y > img.h - 1.001) return -1.0
    val xi = x.toInt(); val yi = y.toInt()
    val fx = x - xi; val fy = y - yi
    val d = img.data; val i = img.base + yi * img.stride + xi
    val a = (d[i].toInt() and 0xFF); val b = (d[i + 1].toInt() and 0xFF)
    val c = (d[i + img.stride].toInt() and 0xFF); val e = (d[i + img.stride + 1].toInt() and 0xFF)
    return (a + (b - a) * fx) * (1 - fy) + (c + (e - c) * fx) * fy
}

class Homography {
    var a = 0.0; var b = 0.0; var c = 0.0; var d = 0.0; var e = 0.0; var f = 0.0; var g = 0.0; var h = 0.0
    var x = 0.0; var y = 0.0

    fun set(q: DoubleArray): Boolean {
        val x0 = q[0]; val y0 = q[1]; val x1 = q[2]; val y1 = q[3]; val x2 = q[4]; val y2 = q[5]; val x3 = q[6]; val y3 = q[7]
        val sx = x0 - x1 + x2 - x3; val sy = y0 - y1 + y2 - y3
        val dx1 = x1 - x2; val dx2 = x3 - x2; val dy1 = y1 - y2; val dy2 = y3 - y2
        val den = dx1 * dy2 - dx2 * dy1
        if (abs(den) < 1e-9) return false
        g = (sx * dy2 - dx2 * sy) / den; h = (dx1 * sy - sx * dy1) / den
        a = x1 - x0 + g * x1; b = x3 - x0 + h * x3; c = x0
        d = y1 - y0 + g * y1; e = y3 - y0 + h * y3; f = y0
        return true
    }

    fun map(u: Double, v: Double) {
        val w = g * u + h * v + 1.0
        x = (a * u + b * v + c) / w; y = (d * u + e * v + f) / w
    }
}

class QuadScratch {
    val ex = DoubleArray(32); val ey = DoubleArray(32); val ew = DoubleArray(32)
    val prof = DoubleArray(64)
    val lines = DoubleArray(16)
    val hom = Homography()
    val vals = DoubleArray(64)
    val sorted = DoubleArray(64)
    var rms = 0.0
}

fun quadArea2(q: DoubleArray): Double {
    var s = 0.0
    for (k in 0 until 4) { val j = (k + 1) and 3; s += q[2 * k] * q[2 * j + 1] - q[2 * j] * q[2 * k + 1] }
    return s
}

fun quadSide(q: DoubleArray): Double {
    var s = 0.0
    for (k in 0 until 4) { val j = (k + 1) and 3; s += hypot(q[2 * j] - q[2 * k], q[2 * j + 1] - q[2 * k + 1]) }
    return s / 4
}

fun quadCentre(q: DoubleArray, out: DoubleArray) {
    val ax = q[0]; val ay = q[1]; val bx = q[4] - ax; val by = q[5] - ay
    val cx = q[2]; val cy = q[3]; val dx = q[6] - cx; val dy = q[7] - cy
    val den = bx * dy - by * dx
    if (abs(den) < 1e-9) { out[0] = (q[0] + q[2] + q[4] + q[6]) / 4; out[1] = (q[1] + q[3] + q[5] + q[7]) / 4; return }
    val t = ((cx - ax) * dy - (cy - ay) * dx) / den
    out[0] = ax + t * bx; out[1] = ay + t * by
}

private fun convexCw(q: DoubleArray): Boolean {
    for (k in 0 until 4) {
        val a = k; val b = (k + 1) and 3; val c = (k + 2) and 3
        val cr = (q[2 * b] - q[2 * a]) * (q[2 * c + 1] - q[2 * b + 1]) - (q[2 * b + 1] - q[2 * a + 1]) * (q[2 * c] - q[2 * b])
        if (cr <= 0) return false
    }
    return true
}

fun refineQuad(img: Gray, q: DoubleArray, range: Double, out: DoubleArray, s: QuadScratch, minGrad: Double = 8.0): Boolean {
    val cx = (q[0] + q[2] + q[4] + q[6]) * 0.25; val cy = (q[1] + q[3] + q[5] + q[7]) * 0.25
    val steps = min(28, max(2, ceil(range / 0.5).toInt()))
    val np = 2 * steps + 1
    var rmsSum = 0.0
    for (k in 0 until 4) {
        val ax = q[2 * k]; val ay = q[2 * k + 1]
        val j = (k + 1) and 3
        val ex = q[2 * j] - ax; val ey = q[2 * j + 1] - ay
        val len = hypot(ex, ey)
        if (len < 6.0) return false
        var nx = ey / len; var ny = -ex / len
        if ((ax + 0.5 * ex - cx) * nx + (ay + 0.5 * ey - cy) * ny < 0) { nx = -nx; ny = -ny }
        val m = (len / 2.5).toInt().coerceIn(6, 32)
        var n = 0
        for (i in 0 until m) {
            val t = 0.12 + 0.76 * (i + 0.5) / m
            val sx = ax + ex * t; val sy = ay + ey * t
            var bad = false
            for (p in 0 until np) {
                val o = (p - steps) * 0.5
                val v = sampleAt(img, sx + nx * o, sy + ny * o)
                if (v < 0) { bad = true; break }
                s.prof[p] = v
            }
            if (bad) continue
            var best = -1; var bg = minGrad
            for (p in 1 until np - 1) {
                val gr = s.prof[p + 1] - s.prof[p - 1]
                if (gr > bg) { bg = gr; best = p }
            }
            if (best < 0) continue
            var dp = 0.0
            if (best in 2 until np - 2) {
                val gm = s.prof[best] - s.prof[best - 2]; val gp = s.prof[best + 2] - s.prof[best]
                val den = gm - 2 * bg + gp
                if (den < -1e-9) dp = (0.5 * (gm - gp) / den).coerceIn(-0.5, 0.5)
            }
            val off = (best - steps + dp) * 0.5
            s.ex[n] = sx + nx * off; s.ey[n] = sy + ny * off; s.ew[n] = bg
            n++
        }
        if (n < 4) return false
        var keep = n
        var mx = 0.0; var my = 0.0; var dx = 0.0; var dy = 0.0; var rms = 0.0
        for (pass in 0 until 2) {
            var sw = 0.0; mx = 0.0; my = 0.0
            for (i in 0 until n) { val w = s.ew[i]; if (w <= 0) continue; sw += w; mx += w * s.ex[i]; my += w * s.ey[i] }
            if (sw <= 0) return false
            mx /= sw; my /= sw
            var sxx = 0.0; var sxy = 0.0; var syy = 0.0
            for (i in 0 until n) {
                val w = s.ew[i]; if (w <= 0) continue
                val ux = s.ex[i] - mx; val uy = s.ey[i] - my
                sxx += w * ux * ux; sxy += w * ux * uy; syy += w * uy * uy
            }
            val tr = sxx + syy; val det = sxx * syy - sxy * sxy
            val lam = tr / 2 + sqrt(max(tr * tr / 4 - det, 0.0))
            if (abs(sxy) > 1e-12) { dx = lam - syy; dy = sxy } else if (sxx >= syy) { dx = 1.0; dy = 0.0 } else { dx = 0.0; dy = 1.0 }
            val dn = hypot(dx, dy); dx /= dn; dy /= dn
            var r2 = 0.0
            for (i in 0 until n) {
                if (s.ew[i] <= 0) continue
                val r = (s.ex[i] - mx) * -dy + (s.ey[i] - my) * dx
                r2 += r * r
            }
            rms = sqrt(r2 / keep)
            if (pass == 0) {
                var na = 0
                for (i in 0 until n) {
                    if (s.ew[i] <= 0) continue
                    s.prof[na++] = abs((s.ex[i] - mx) * -dy + (s.ey[i] - my) * dx)
                }
                java.util.Arrays.sort(s.prof, 0, na)
                val med = s.prof[na / 2]
                val lim = max(0.6, min(2.5 * rms, 4.0 * 1.4826 * med))
                for (i in 0 until n) {
                    if (s.ew[i] <= 0) continue
                    val r = (s.ex[i] - mx) * -dy + (s.ey[i] - my) * dx
                    if (abs(r) > lim) { s.ew[i] = 0.0; keep-- }
                }
                if (keep < 4) return false
            }
        }
        if (rms > 0.25 * range + 0.5) return false
        s.lines[4 * k] = mx; s.lines[4 * k + 1] = my; s.lines[4 * k + 2] = dx; s.lines[4 * k + 3] = dy
        rmsSum += rms
    }
    var maxMove = 0.0
    val nq = s.vals
    for (k in 0 until 4) {
        val a = 4 * ((k + 3) and 3); val b = 4 * k
        val d1x = s.lines[a + 2]; val d1y = s.lines[a + 3]; val d2x = s.lines[b + 2]; val d2y = s.lines[b + 3]
        val den = d1x * -d2y - (-d2x) * d1y
        if (abs(den) < 0.2) return false
        val bx = s.lines[b] - s.lines[a]; val by = s.lines[b + 1] - s.lines[a + 1]
        val t = (bx * -d2y - (-d2x) * by) / den
        nq[2 * k] = s.lines[a] + t * d1x; nq[2 * k + 1] = s.lines[a + 1] + t * d1y
        maxMove = max(maxMove, hypot(nq[2 * k] - q[2 * k], nq[2 * k + 1] - q[2 * k + 1]))
    }
    if (maxMove > 2.0 * range + 2.0) return false
    for (i in 0 until 8) out[i] = nq[i]
    if (!convexCw(out)) return false
    s.rms = rmsSum / 4
    return true
}

class TagRead(val id: Int, val hamming: Int, val corners: DoubleArray, val contrast: Double)

fun readTag(img: Gray, q: DoubleArray, fam: TagFamily, s: QuadScratch, minContrast: Double = 15.0,
            expect: Int = -1, maxErr: Int = 0): TagRead? {
    val hm = s.hom
    if (!hm.set(q)) return null
    val nC = fam.cells.toDouble(); val d = fam.d
    var nb = 0
    val nbTot = 4 * (fam.cells - 1)
    val border = s.sorted
    for (k in 0 until fam.cells - 1) {
        for (side in 0 until 4) {
            val cxC: Double; val cyC: Double
            when (side) {
                0 -> { cxC = k + 0.5; cyC = 0.5 }
                1 -> { cxC = nC - 0.5; cyC = k + 0.5 }
                2 -> { cxC = nC - 0.5 - k; cyC = nC - 0.5 }
                else -> { cxC = 0.5; cyC = nC - 0.5 - k }
            }
            hm.map(cxC / nC, cyC / nC)
            val v = sampleAt(img, hm.x, hm.y)
            if (v < 0) return null
            border[nb++] = v
        }
    }
    java.util.Arrays.sort(border, 0, nb)
    val black = border[nb / 2]
    val nd = d * d
    val vals = s.vals
    val o = 0.22
    for (i in 0 until d) for (j in 0 until d) {
        val u = j + 1.5; val v = i + 1.5
        var sum = 0.0
        for (t in 0 until 5) {
            val du = when (t) { 1 -> -o; 2 -> o; 3 -> -o; 4 -> o; else -> 0.0 }
            val dv = when (t) { 1 -> -o; 2 -> -o; 3 -> o; 4 -> o; else -> 0.0 }
            hm.map((u + du) / nC, (v + dv) / nC)
            val g = sampleAt(img, hm.x, hm.y)
            if (g < 0) return null
            sum += g
        }
        vals[i * d + j] = sum / 5
    }
    val srt = DoubleArray(nd)
    System.arraycopy(vals, 0, srt, 0, nd)
    java.util.Arrays.sort(srt)
    val white = srt[(nd * 8) / 10]
    if (white - black < minContrast) return null
    val th = 0.5 * (white + black)
    var dark = 0
    for (k in 0 until nb) if (border[k] < th) dark++
    if (dark < 0.85 * nbTot) return null
    var light = 0; var nm = 0
    for (k in 0 until fam.cells) {
        val a = (k + 0.5) / nC; val e = -0.4 / nC; val f = 1 + 0.4 / nC
        for (side in 0 until 4) {
            when (side) { 0 -> hm.map(a, e); 1 -> hm.map(f, a); 2 -> hm.map(a, f); else -> hm.map(e, a) }
            val g = sampleAt(img, hm.x, hm.y)
            if (g < 0) continue
            nm++; if (g > th) light++
        }
    }
    if (nm < 2 * fam.cells || light < 0.6 * nm) return null
    var w = 0L
    for (k in 0 until nd) w = (w shl 1) or (if (vals[k] < th) 1L else 0L)
    val m = (if (expect >= 0) fam.decodeAs(w, expect, maxErr) else fam.decode(w)) ?: return null
    val c = DoubleArray(8)
    for (i in 0 until 4) { val src = (i + m.rot) and 3; c[2 * i] = q[2 * src]; c[2 * i + 1] = q[2 * src + 1] }
    return TagRead(m.id, m.hamming, c, white - black)
}
