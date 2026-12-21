package com.corona.shapecam.tag

import com.corona.shapecam.vision.Gray
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min

class QuadFinder {
    var minContrast = 20
    private var g = ByteArray(0)
    private var bin = ByteArray(0)
    private var par = IntArray(0)
    private var cnt = IntArray(0)
    private var bx0 = IntArray(0); private var bx1 = IntArray(0); private var by0 = IntArray(0); private var by1 = IntArray(0)
    private var roots = IntArray(0)
    private var tmin = IntArray(0); private var tmax = IntArray(0); private var dmin = IntArray(0); private var dmax = IntArray(0)
    private val ext = IntArray(32)
    private val extV = IntArray(16)
    var pixels = 0L

    private fun ensure(n: Int) {
        if (g.size >= n) return
        val m = n + n / 4
        g = ByteArray(m); bin = ByteArray(m); par = IntArray(m); cnt = IntArray(m)
        bx0 = IntArray(m); bx1 = IntArray(m); by0 = IntArray(m); by1 = IntArray(m); roots = IntArray(m)
    }

    private fun find(i0: Int): Int {
        var i = i0
        while (par[i] != i) { par[i] = par[par[i]]; i = par[i] }
        return i
    }

    fun find(img: Gray, x0: Int, y0: Int, x1: Int, y1: Int, step: Int, tile: Int, sideLo: Double, sideHi: Double,
             out: MutableList<DoubleArray>) {
        val w = (x1 - x0) / step; val h = (y1 - y0) / step
        if (w < 8 || h < 8) return
        val n = w * h
        ensure(n)
        pixels += n.toLong()
        val src = img.data; val st = img.stride
        if (step == 1) {
            for (y in 0 until h) System.arraycopy(src, img.base + (y0 + y) * st + x0, g, y * w, w)
        } else if (step == 2) {
            for (y in 0 until h) {
                var r0 = img.base + (y0 + 2 * y) * st + x0; var r1 = r0 + st
                val o = y * w
                for (x in 0 until w) {
                    val s = (src[r0].toInt() and 0xFF) + (src[r0 + 1].toInt() and 0xFF) + (src[r1].toInt() and 0xFF) + (src[r1 + 1].toInt() and 0xFF)
                    g[o + x] = (s shr 2).toByte()
                    r0 += 2; r1 += 2
                }
            }
        } else {
            val k2 = step * step
            for (y in 0 until h) for (x in 0 until w) {
                var s = 0
                for (dy in 0 until step) {
                    val r = img.base + (y0 + y * step + dy) * st + x0 + x * step
                    for (dx in 0 until step) s += src[r + dx].toInt() and 0xFF
                }
                g[y * w + x] = (s / k2).toByte()
            }
        }
        val t = max(2, tile)
        val tw = (w + t - 1) / t; val th = (h + t - 1) / t
        val nt = tw * th
        if (tmin.size < nt) { tmin = IntArray(nt * 2); tmax = IntArray(nt * 2); dmin = IntArray(nt * 2); dmax = IntArray(nt * 2) }
        for (ty in 0 until th) for (tx in 0 until tw) {
            var lo = 255; var hi = 0
            val ya = ty * t; val yb = min(h, ya + t); val xa = tx * t; val xb = min(w, xa + t)
            for (y in ya until yb) {
                val r = y * w
                for (x in xa until xb) { val v = g[r + x].toInt() and 0xFF; if (v < lo) lo = v; if (v > hi) hi = v }
            }
            tmin[ty * tw + tx] = lo; tmax[ty * tw + tx] = hi
        }
        for (ty in 0 until th) for (tx in 0 until tw) {
            var lo = 255; var hi = 0
            for (yy in max(0, ty - 1)..min(th - 1, ty + 1)) for (xx in max(0, tx - 1)..min(tw - 1, tx + 1)) {
                val k = yy * tw + xx
                if (tmin[k] < lo) lo = tmin[k]; if (tmax[k] > hi) hi = tmax[k]
            }
            dmin[ty * tw + tx] = lo; dmax[ty * tw + tx] = hi
        }
        val mc = minContrast
        for (y in 0 until h) {
            val tr = (y / t) * tw; val r = y * w
            for (x in 0 until w) {
                val k = tr + x / t
                val lo = dmin[k]; val hi = dmax[k]
                bin[r + x] = if (hi - lo < mc) 0 else if ((g[r + x].toInt() and 0xFF) * 2 < lo + hi) 1 else 0
            }
        }
        for (y in 0 until h) {
            val r = y * w
            for (x in 0 until w) {
                val i = r + x
                if (bin[i].toInt() == 0) { par[i] = -1; continue }
                val left = x > 0 && bin[i - 1].toInt() != 0
                val up = y > 0 && bin[i - w].toInt() != 0
                if (left) {
                    par[i] = par[i - 1]
                    if (up) {
                        val a = find(i - 1); val b = find(i - w)
                        if (a != b) { if (a < b) par[b] = a else par[a] = b }
                    }
                } else if (up) par[i] = par[i - w] else par[i] = i
            }
        }
        var nr = 0
        for (y in 0 until h) {
            val r = y * w
            for (x in 0 until w) {
                val i = r + x
                if (par[i] < 0) continue
                val root = find(i)
                par[i] = root
                if (cnt[root] == 0) {
                    roots[nr++] = root
                    bx0[root] = x; bx1[root] = x; by0[root] = y; by1[root] = y
                } else {
                    if (x < bx0[root]) bx0[root] = x; if (x > bx1[root]) bx1[root] = x
                    by1[root] = y
                }
                cnt[root]++
            }
        }
        val sLo = sideLo / step; val sHi = sideHi / step
        for (ri in 0 until nr) {
            val root = roots[ri]
            val c = cnt[root]; cnt[root] = 0
            val xa = bx0[root]; val xb = bx1[root]; val ya = by0[root]; val yb = by1[root]
            if (xa == 0 || ya == 0 || xb == w - 1 || yb == h - 1) continue
            val bw = xb - xa + 1; val bh = yb - ya + 1
            val big = max(bw, bh); val small = min(bw, bh)
            if (big < 0.7 * sLo || big > 1.5 * sHi + 2 || small < 0.5 * sLo) continue
            if (c < 0.25 * sLo * sLo) continue
            val fill = c.toDouble() / (bw * bh)
            if (fill < 0.2 || fill > 0.97) continue
            quad(w, xa, xb, ya, yb, root, c, x0, y0, step)?.let { out.add(it) }
        }
    }

    private val dirX = IntArray(8) { Math.round(256 * Math.cos(Math.PI * it / 8)).toInt() }
    private val dirY = IntArray(8) { Math.round(256 * Math.sin(Math.PI * it / 8)).toInt() }

    private fun quad(w: Int, xa: Int, xb: Int, ya: Int, yb: Int, root: Int, count: Int, x0: Int, y0: Int, step: Int): DoubleArray? {
        for (k in 0 until 8) { extV[2 * k] = Int.MAX_VALUE; extV[2 * k + 1] = Int.MIN_VALUE }
        for (y in ya..yb) {
            val r = y * w
            for (x in xa..xb) {
                if (par[r + x] != root) continue
                for (k in 0 until 8) {
                    val p = x * dirX[k] + y * dirY[k]
                    if (p < extV[2 * k]) { extV[2 * k] = p; ext[4 * k] = x; ext[4 * k + 1] = y }
                    if (p > extV[2 * k + 1]) { extV[2 * k + 1] = p; ext[4 * k + 2] = x; ext[4 * k + 3] = y }
                }
            }
        }
        var mx = 0.0; var my = 0.0
        for (k in 0 until 16) { mx += ext[2 * k]; my += ext[2 * k + 1] }
        mx /= 16; my /= 16
        var i0 = 0; var bd = -1.0
        for (k in 0 until 16) { val d = sq(ext[2 * k] - mx) + sq(ext[2 * k + 1] - my); if (d > bd) { bd = d; i0 = k } }
        val ax = ext[2 * i0].toDouble(); val ay = ext[2 * i0 + 1].toDouble()
        var i2 = 0; bd = -1.0
        for (k in 0 until 16) { val d = sq(ext[2 * k] - ax) + sq(ext[2 * k + 1] - ay); if (d > bd) { bd = d; i2 = k } }
        val cx = ext[2 * i2] - ax; val cy = ext[2 * i2 + 1] - ay
        val diag2 = cx * cx + cy * cy
        if (diag2 < 16) return null
        var i1 = -1; var i3 = -1; var s1 = 0.0; var s3 = 0.0
        for (k in 0 until 16) {
            val s = (ext[2 * k] - ax) * cy - (ext[2 * k + 1] - ay) * cx
            if (s > s1) { s1 = s; i1 = k }
            if (s < s3) { s3 = s; i3 = k }
        }
        if (i1 < 0 || i3 < 0 || s1 < 0.25 * diag2 || -s3 < 0.25 * diag2) return null
        val q = DoubleArray(8)
        val idx = intArrayOf(i0, i1, i2, i3)
        for (k in 0 until 4) { q[2 * k] = ext[2 * idx[k]].toDouble(); q[2 * k + 1] = ext[2 * idx[k] + 1].toDouble() }
        if (quadArea2(q) < 0) { swap(q, 1, 3) }
        var lo = Double.MAX_VALUE; var hi = 0.0
        for (k in 0 until 4) {
            val j = (k + 1) and 3
            val l = hypot(q[2 * j] - q[2 * k], q[2 * j + 1] - q[2 * k + 1]); lo = min(lo, l); hi = max(hi, l)
        }
        if (lo < 0.5 * hi) return null
        val area = 0.5 * quadArea2(q) + (lo + hi)
        val f = count / area
        if (f < 0.35 || f > 1.1) return null
        val qx = (q[0] + q[2] + q[4] + q[6]) / 4; val qy = (q[1] + q[3] + q[5] + q[7]) / 4
        for (k in 0 until 4) {
            val dx = q[2 * k] - qx; val dy = q[2 * k + 1] - qy; val dl = max(hypot(dx, dy), 1e-6)
            q[2 * k] = x0 + (q[2 * k] + 0.5 + 0.7 * dx / dl) * step
            q[2 * k + 1] = y0 + (q[2 * k + 1] + 0.5 + 0.7 * dy / dl) * step
        }
        return q
    }

    private fun sq(v: Double) = v * v
    private fun swap(q: DoubleArray, a: Int, b: Int) {
        val tx = q[2 * a]; val ty = q[2 * a + 1]; q[2 * a] = q[2 * b]; q[2 * a + 1] = q[2 * b + 1]; q[2 * b] = tx; q[2 * b + 1] = ty
    }
}
