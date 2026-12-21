package com.corona.shapecam.vision

import org.opencv.core.Core
import org.opencv.core.CvType
import org.opencv.core.Mat
import org.opencv.core.MatOfPoint
import org.opencv.core.Point
import org.opencv.core.Scalar
import org.opencv.imgproc.Imgproc
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin
import kotlin.math.sqrt

class Gray(val data: ByteArray, val base: Int, val stride: Int, val w: Int, val h: Int) {
    fun at(x: Int, y: Int): Int = data[base + y * stride + x].toInt() and 0xFF
    fun crop(x0: Int, y0: Int, x1: Int, y1: Int) = Gray(data, base + y0 * stride + x0, stride, x1 - x0, y1 - y0)

    companion object {
        fun of(m: Mat): Gray {
            val c = if (m.isContinuous) m else m.clone()
            val b = ByteArray((c.total() * c.channels()).toInt())
            c.get(0, 0, b)
            if (c !== m) c.release()
            return Gray(b, 0, m.cols(), m.cols(), m.rows())
        }
    }
}

class Plane(val mat: Mat, val px: Gray)

class Det(
    var cx: Double, var cy: Double,
    val rHole: Double,
    val rOuter: Double?,
) {
    var shape: Int = -1
    var inner: Boolean? = null
    var innerConf = 0.0
    var dot: DoubleArray? = null
    var dotConf = 0.0
    var dotSrc = ""
    val dotCands = ArrayList<DoubleArray>(2)
    var fold: Pair<Int, Double>? = null
    var levels: DoubleArray? = null
    var ringOk = false
    var ringRatio = 0.0
    var rSide: Double? = null
    var inkFrac = 0.0
    var vote: List<DoubleArray>? = null
    var bandPx: DoubleArray? = null
    var paperPx: DoubleArray? = null
}

const val INK_INNER = 0.12
const val INK_RATIO_MAX = 0.5
const val DIP_N = 48
const val CHROMA_MAX = 30.0
const val FOLD_YAW_CONF = 0.3
const val MAX_YAW_STEP = 0.35
fun dotSeen(src: String) = src == "blob" || src == "bump"

sealed class Thresh {
    class Level(val v: Double) : Thresh()
    object Otsu : Thresh()
    class Adaptive(val block: Int, val c: Int) : Thresh()
}


private fun sampleCount(img: Gray, pts: DoubleArray, pred: (Int) -> Boolean): Int {
    var n = 0
    for (i in 0 until pts.size / 2) {
        val x = Math.rint(pts[2 * i]).toInt().coerceIn(0, img.w - 1)
        val y = Math.rint(pts[2 * i + 1]).toInt().coerceIn(0, img.h - 1)
        if (pred(img.at(x, y))) n++
    }
    return n
}

private fun sampleValues(img: Gray, pts: DoubleArray): IntArray = IntArray(pts.size / 2) {
    val x = Math.rint(pts[2 * it]).toInt().coerceIn(0, img.w - 1)
    val y = Math.rint(pts[2 * it + 1]).toInt().coerceIn(0, img.h - 1)
    img.at(x, y)
}

fun bilinear(img: Gray, x: Double, y: Double): Double {
    val xc = x.coerceIn(0.0, img.w - 1.001); val yc = y.coerceIn(0.0, img.h - 1.001)
    val x0 = xc.toInt(); val y0 = yc.toInt()
    val fx = xc - x0; val fy = yc - y0
    return (img.at(x0, y0) * (1 - fx) + img.at(x0 + 1, y0) * fx) * (1 - fy) +
        (img.at(x0, y0 + 1) * (1 - fx) + img.at(x0 + 1, y0 + 1) * fx) * fy
}

private fun scaled(cx: Double, cy: Double, pts: DoubleArray, k: Double, edge: Double = 0.5): DoubleArray {
    val out = DoubleArray(pts.size)
    for (i in 0 until pts.size / 2) {
        val vx = pts[2 * i] - cx; val vy = pts[2 * i + 1] - cy
        val d = max(hypot(vx, vy), 1e-6)
        val s = k * max(d - edge, 0.1) / d
        out[2 * i] = cx + vx * s; out[2 * i + 1] = cy + vy * s
    }
    return out
}

private fun onPaper(g: Gray, cx: Double, cy: Double, px: Double, py: Double, r: Double, white: Double, black: Double): Boolean {
    val l = max(hypot(px - cx, py - cy), 1e-6)
    val ux = (px - cx) / l; val uy = (py - cy) / l
    val tx = -uy; val ty = ux
    val lim = black + 0.55 * (white - black)
    val s = arrayOf(
        doubleArrayOf(px + 0.32 * r * tx, py + 0.32 * r * ty),
        doubleArrayOf(px - 0.32 * r * tx, py - 0.32 * r * ty),
        doubleArrayOf(px + 0.28 * r * tx - 0.15 * r * ux, py + 0.28 * r * ty - 0.15 * r * uy),
        doubleArrayOf(px - 0.28 * r * tx - 0.15 * r * ux, py - 0.28 * r * ty - 0.15 * r * uy))
    for (p in s) if (bilinear(g, p[0], p[1]) < lim) return false
    return true
}

private fun inkInside(g: Gray, cx: Double, cy: Double, pts: DoubleArray, white: Double, black: Double, k: Double = 0.6): Double {
    val poly = scaled(cx, cy, pts, k)
    var mnx = Double.MAX_VALUE; var mny = Double.MAX_VALUE; var mxx = -Double.MAX_VALUE; var mxy = -Double.MAX_VALUE
    for (i in 0 until poly.size / 2) {
        mnx = min(mnx, poly[2 * i]); mxx = max(mxx, poly[2 * i])
        mny = min(mny, poly[2 * i + 1]); mxy = max(mxy, poly[2 * i + 1])
    }
    val x0 = max(0, mnx.toInt()); val y0 = max(0, mny.toInt())
    val x1 = min(g.w, mxx.toInt() + 2); val y1 = min(g.h, mxy.toInt() + 2)
    if (x1 - x0 < 1 || y1 - y0 < 1) return 0.0
    val mw = x1 - x0; val mh = y1 - y0
    val mask = Mat.zeros(mh, mw, CvType.CV_8UC1)
    val ip = IntArray(poly.size)
    for (i in 0 until poly.size / 2) {
        ip[2 * i] = Math.rint((poly[2 * i] - x0) * 16).toInt()
        ip[2 * i + 1] = Math.rint((poly[2 * i + 1] - y0) * 16).toInt()
    }
    val mp = MatOfPoint()
    mp.create(poly.size / 2, 1, CvType.CV_32SC2)
    mp.put(0, 0, ip)
    Imgproc.fillPoly(mask, listOf(mp), Scalar(1.0), Imgproc.LINE_8, 4, Point(0.0, 0.0))
    val mb = ByteArray(mw * mh)
    mask.get(0, 0, mb)
    mask.release(); mp.release()
    var n = 0; var s = 0.0
    val span = white - black
    for (y in 0 until mh) for (x in 0 until mw) {
        if (mb[y * mw + x].toInt() == 0) continue
        n++
        val ink = ((white - g.at(x0 + x, y0 + y)) / span).coerceIn(0.0, 1.0)
        s += ink
    }
    return if (n == 0) 0.0 else s / n
}

private fun dotDip(g: Gray, cx: Double, cy: Double, r: Double, white: Double, black: Double, fold: Pair<Int, Double>?): DoubleArray? {
    val p = DoubleArray(DIP_N)
    var i = 0
    for (k in 0 until DIP_N) {
        val th = k * (2 * PI / DIP_N)
        p[k] = bilinear(g, cx + DOT_DIST * r * cos(th), cy + DOT_DIST * r * sin(th))
        if (p[k] < p[i]) i = k
    }
    val span = white - black
    val depth = (white - p[i]) / span
    val flank = (white - min(p[(i - 5 + DIP_N) % DIP_N], p[(i + 5) % DIP_N])) / span
    if (depth < (if (fold != null) 0.2 else 0.35) || flank > 0.5 * depth || flank > 0.3) return null
    val thi = i * (2 * PI / DIP_N)
    if (fold != null) {
        val (n, a) = fold
        val step = 2 * PI / n
        val off = pmod(thi - a + 0.5 * step, step) - 0.5 * step
        if (abs(off) > 0.3) return null
        var mo = Double.MAX_VALUE
        for (j in 1 until n) {
            val t = thi + step * j
            mo = min(mo, bilinear(g, cx + DOT_DIST * r * cos(t), cy + DOT_DIST * r * sin(t)))
        }
        if ((mo - p[i]) / span < 0.5 * depth) return null
    }
    val pm = p[(i - 1 + DIP_N) % DIP_N]; val p0 = p[i]; val pp = p[(i + 1) % DIP_N]
    val den = pm - 2 * p0 + pp
    val di = if (den > 1e-6) 0.5 * (pm - pp) / den else 0.0
    val a = (i + di.coerceIn(-0.5, 0.5)) * 2 * PI / DIP_N
    return doubleArrayOf(cx + DOT_DIST * r * cos(a), cy + DOT_DIST * r * sin(a))
}

private fun darkBlobs(cnts: List<Contour>, hier: IntArray, rLo: Double, rHi: Double, offX: Double, offY: Double,
                      out: MutableList<DoubleArray>) {
    val aLo = 0.6 * rLo * rLo; val aHi = 3.2 * (rHi + 1.0) * (rHi + 1.0)
    for (i in cnts.indices) {
        if (hier[4 * i + 3] != -1) continue
        val c = cnts[i]
        if (c.n < 6) continue
        val a = c.area
        if (!(aLo < a && a < aHi)) continue
        val br = c.boundingRect()
        val lo = min(br[2], br[3]).toDouble(); val hi = max(br[2], br[3]).toDouble()
        if (lo < 1.2 * rLo || hi > 3.2 * rHi + 2 || hi > 2.0 * lo) continue
        out.add(doubleArrayOf(br[0] + 0.5 * br[2] + offX, br[1] + 0.5 * br[3] + offY, 0.5 * lo))
    }
}

private fun dotCandidates(cnts: List<Contour>, hier: IntArray, aLo: Double, aHi: Double): List<DoubleArray> {
    val res = ArrayList<DoubleArray>()
    for (j in cnts.indices) {
        if (hier[4 * j + 3] != -1 || hier[4 * j + 2] != -1) continue
        val cj = cnts[j]
        if (cj.n > 80) continue
        val a = cj.area + 0.5 * cj.arcLength() + 1.0
        if (!(aLo < a && a < aHi)) continue
        val p = cj.centroid()
        res.add(doubleArrayOf(p[0], p[1], a, j.toDouble()))
    }
    return res
}

private fun isRound(cj: Contour): Boolean {
    if (cj.n < 5) return true
    val pts = org.opencv.core.MatOfPoint2f()
    cj.m.convertTo(pts, org.opencv.core.CvType.CV_32F)
    val sz = Imgproc.minAreaRect(pts).size
    pts.release()
    val w = sz.width; val h = sz.height
    return max(w, h) <= 1.8 * max(min(w, h), 1.0) + 0.6
}


fun detectRegion(
    g: Plane, offX: Double, offY: Double, rLo: Double, rHi: Double, threshold: Thresh,
    needId: Boolean = true, wantDot: Boolean = true, ringBlackFrac: Double = 0.75, betaHint: Double = -0.45,
    shapeHint: Int = -1, blobs: MutableList<DoubleArray>? = null, shapeCheck: Boolean = false, yawVote: Boolean = false,
): List<Det> {
    val bwm = Mat()
    Prof.t(Prof.THRESH) { when (threshold) {
        is Thresh.Level -> Imgproc.threshold(g.mat, bwm, threshold.v, 255.0, Imgproc.THRESH_BINARY_INV)
        is Thresh.Otsu -> Imgproc.threshold(g.mat, bwm, 0.0, 255.0, Imgproc.THRESH_BINARY_INV + Imgproc.THRESH_OTSU)
        is Thresh.Adaptive -> Imgproc.adaptiveThreshold(g.mat, bwm, 255.0, Imgproc.ADAPTIVE_THRESH_MEAN_C,
            Imgproc.THRESH_BINARY_INV, threshold.block, threshold.c.toDouble())
    } }
    val bw = Prof.t(Prof.GRAYOF) { Gray.of(bwm) }
    val raw = ArrayList<MatOfPoint>()
    val hm = Mat()
    Prof.t(Prof.FIND) { Imgproc.findContours(bwm, raw, hm, Imgproc.RETR_CCOMP, Imgproc.CHAIN_APPROX_NONE) }
    bwm.release()
    val out = ArrayList<Det>()
    try {
        if (hm.empty() || raw.isEmpty()) return out
        val hier = IntArray(4 * raw.size)
        val cnts = Prof.t(Prof.WRAP) { hm.get(0, 0, hier); raw.map { Contour(it) } }
        if (blobs != null) Prof.t(Prof.BLOBS) { darkBlobs(cnts, hier, rLo, rHi, offX, offY, blobs) }
        val tHoles = if (Prof.on) System.nanoTime() else 0L
        val aLo = 0.25 * UNIT_AREA[TRIANGLE] * (0.5 * rLo) * (0.5 * rLo)
        val aHi = 1.4 * PI * (0.5 * rHi + 1.0) * (0.5 * rHi + 1.0)
        var dots: List<DoubleArray>? = null
        val gi = g.px
        for (i in cnts.indices) {
            val parent = hier[4 * i + 3]
            if (parent == -1) continue
            val hole = cnts[i]
            val aH = hole.area
            if (!(aLo < aH && aH < aHi) || hole.n < 6) continue
            val ch = hole.centroid()
            val chx = ch[0]; val chy = ch[1]
            val step = if (hole.n > 48) hole.n / 48 + 1 else 1
            val np = (hole.n + step - 1) / step
            val pts = DoubleArray(2 * np)
            for (k in 0 until np) { pts[2 * k] = hole.x(k * step); pts[2 * k + 1] = hole.y(k * step) }
            val band = scaled(chx, chy, pts, 1.5)
            if (sampleCount(bw, band) { it > 0 }.toDouble() / np < ringBlackFrac) continue
            val inside = scaled(chx, chy, pts, 0.72)
            if (sampleCount(bw, inside) { it == 0 }.toDouble() / np < 0.6) continue
            var shapeH = if (shapeHint >= 0 && !needId) shapeHint else classify(hole, chx, chy, KIND_HOLE)
            val rEst: Double
            if (shapeH >= 0) {
                rEst = 2.0 * sqrt(aH / UNIT_AREA[shapeH]) + 2.0 * betaHint
            } else {
                var dmax = 0.0
                for (k in 0 until hole.n) dmax = max(dmax, hypot(hole.x(k) - chx, hole.y(k) - chy))
                rEst = 2.0 * (dmax - 0.5)
            }
            if (!(0.7 * rLo < rEst && rEst < 1.3 * rHi)) continue
            val outer = cnts[parent]
            var shape = -1; var rOuter: Double? = null; var cx = chx; var cy = chy
            var mergedDot: DoubleArray? = null; var ringOk = false
            val firstChild = hier[4 * parent + 2]
            val singleHole = hier[4 * firstChild + 0] == -1
            val aO = outer.area
            var rFar = 0.0
            if (singleHole && aO < 8.0 * aH) {
                var dmax = 0.0
                val d = DoubleArray(outer.n)
                for (k in 0 until outer.n) { d[k] = hypot(outer.x(k) - chx, outer.y(k) - chy); dmax = max(dmax, d[k]) }
                val shp = if (shapeHint >= 0) shapeHint else shapeH
                rFar = (if (shp >= 0) CORNER_R[shp] * sqrt(aO / UNIT_AREA[shp]) else 1.1 * rEst) + 1.0
                if (dmax < rFar) {
                    val co = outer.centroid()
                    if (hypot(co[0] - chx, co[1] - chy) < 0.12 * rEst && RING_LO < aO / max(aH, 1.0) && aO / max(aH, 1.0) < RING_HI) {
                        shape = if (shapeHint >= 0 && !needId) shapeH else classify(outer, co[0], co[1], KIND_OUTER)
                        if (shape >= 0) {
                            rOuter = sqrt(aO / UNIT_AREA[if (shapeHint >= 0) shapeHint else shape])
                            cx = (2.0 * co[0] + chx) / 3.0; cy = (2.0 * co[1] + chy) / 3.0
                            ringOk = shapeH < 0 || shapeH == shape
                        }
                    }
                } else if (dmax < 1.65 * rEst) {
                    if (needId || shapeHint < 0) {
                        shape = classify(outer, chx, chy, KIND_OUTER, rFar)
                        if (shape >= 0 && shapeH >= 0 && shape != shapeH) { shape = -1; shapeH = -1 }
                    }
                    var nf = 0; var sc = 0.0; var ss = 0.0
                    for (k in 0 until outer.n) if (d[k] > rFar) {
                        val a = atan2(outer.y(k) - chy, outer.x(k) - chx)
                        sc += cos(a); ss += sin(a); nf++
                    }
                    if (nf >= 2) {
                        val mc = sc / nf; val ms = ss / nf; val hl = hypot(mc, ms)
                        if (hl > 0.85) mergedDot = doubleArrayOf(chx + DOT_DIST * rEst * mc / hl, chy + DOT_DIST * rEst * ms / hl)
                    }
                }
            }
            if (shape < 0) shape = shapeH
            val sizeShape = if (shapeHint >= 0) shapeHint else shape
            val rHole = if (sizeShape >= 0) 2.0 * sqrt(aH / UNIT_AREA[sizeShape]) else rEst
            val det = Det(cx + offX, cy + offY, rHole, rOuter)
            det.shape = if (needId) shape else -1
            det.ringOk = ringOk
            det.ringRatio = if (singleHole) aO / max(aH, 1.0) else 0.0
            if (needId && rOuter != null && sizeShape >= 0 && SIDES[sizeShape] > 0) {
                val so = Prof.t(Prof.SIDE) { sideFitR(outer, SIDES[sizeShape]) }
                val sh = Prof.t(Prof.SIDE) { sideFitR(hole, SIDES[sizeShape]) }
                if (so != null && sh != null && abs(so / rOuter - 1) < 0.15 && abs(2 * sh / rHole - 1) < 0.15)
                    det.rSide = (2.0 * so + 2.0 * sh) / 3.0
            }
            val rNow = if (rOuter != null) (2 * rOuter + rHole) / 3 else rHole + 2 * betaHint
            val paper = scaled(chx, chy, pts, 0.6)
            val ws = sampleValues(gi, paper).also { it.sort() }
            val bs = sampleValues(gi, band).also { it.sort() }
            val white = ws[(9 * ws.size) / 10].toDouble(); val black = bs[bs.size / 10].toDouble()
            if (black > INK_RATIO_MAX * white) continue
            det.levels = doubleArrayOf(black, white)
            det.bandPx = DoubleArray(band.size) { band[it] + if (it % 2 == 0) offX else offY }
            det.paperPx = DoubleArray(paper.size) { paper[it] + if (it % 2 == 0) offX else offY }
            if (needId && white - black > 20) {
                det.inkFrac = Prof.t(Prof.INK) { inkInside(gi, chx, chy, pts, white, black) }
                det.inner = det.inkFrac > INK_INNER
                det.innerConf = min(1.0, abs(det.inkFrac - INK_INNER) / INK_INNER)
            }
            if (wantDot) {
                if (dots == null) dots = Prof.t(Prof.DOTC) { dotCandidates(cnts, hier,
                    0.3 * PI * (DOT_R * rLo) * (DOT_R * rLo), 2.5 * PI * (DOT_R * rHi + 1.0) * (DOT_R * rHi + 1.0)) }
                var bestErr = 0.0; var best: DoubleArray? = null
                for (p in dots) {
                    val dist = hypot(p[0] - cx, p[1] - cy)
                    val err = abs(dist - DOT_DIST * rNow) / rNow
                    val aRel = p[2] / (PI * (DOT_R * rNow) * (DOT_R * rNow))
                    if (err < 0.18 && 0.3 < aRel && aRel < 2.5 && onPaper(gi, cx, cy, p[0], p[1], rNow, white, black) &&
                        (!shapeCheck || isRound(cnts[p[3].toInt()]))) {
                        det.dotCands.add(doubleArrayOf(err, p[0] + offX, p[1] + offY))
                        if (best == null || err < bestErr) { bestErr = err; best = p }
                    }
                }
                if (best != null) {
                    det.dot = doubleArrayOf(best[0] + offX, best[1] + offY)
                    det.dotConf = 1.0 - bestErr / 0.18 * 0.5
                    det.dotSrc = "blob"
                } else {
                    val hasFold = sizeShape >= 0 && FOLD_N[sizeShape] > 0
                    if (hasFold) {
                        det.fold = when {
                            rOuter != null -> foldAngle(outer, cx, cy, sizeShape)
                            singleHole && aO < 8.0 * aH -> foldAngle(outer, chx, chy, sizeShape, rFar)
                            else -> foldAngle(hole, chx, chy, sizeShape)
                        }
                    }
                    var p: DoubleArray? = null
                    if (white - black > 20) p = dotDip(gi, cx, cy, rNow, white, black, if (hasFold) det.fold else null)
                    if (mergedDot != null) {
                        if (p != null) {
                            val b = atan2(mergedDot[1] - cy, mergedDot[0] - cx)
                            val a = atan2(p[1] - cy, p[0] - cx)
                            if (abs(pmod(a - b + PI, 2 * PI) - PI) < 0.35) {
                                det.dot = doubleArrayOf(p[0] + offX, p[1] + offY); det.dotConf = 0.6; det.dotSrc = "bump"
                            }
                        }
                    } else if (p != null) {
                        det.dot = doubleArrayOf(p[0] + offX, p[1] + offY); det.dotConf = 0.5; det.dotSrc = "dip"
                    }
                }
                if (yawVote && white - black > 20) Prof.t(Prof.VOTE) {
                    val hasFold = sizeShape >= 0 && FOLD_N[sizeShape] > 0
                    if (det.fold == null && hasFold) {
                        det.fold = when {
                            rOuter != null -> foldAngle(outer, cx, cy, sizeShape)
                            singleHole && aO < 8.0 * aH -> foldAngle(outer, chx, chy, sizeShape, rFar)
                            else -> foldAngle(hole, chx, chy, sizeShape)
                        }
                    }
                    val cands = DoubleArray(2 * det.dotCands.size)
                    for (k in det.dotCands.indices) { cands[2 * k] = det.dotCands[k][1] - offX; cands[2 * k + 1] = det.dotCands[k][2] - offY }
                    det.vote = frontVote(gi, cx, cy, rNow, white, black, if (hasFold) det.fold else null, cands)
                }
            }
            out.add(det)
        }
        if (Prof.on) { Prof.ns[Prof.HOLES] += System.nanoTime() - tHoles; Prof.calls[Prof.HOLES]++ }
        return out
    } finally {
        hm.release()
        for (c in raw) c.release()
    }
}


const val VOTE_N = 48
val VOTE_FLANK = doubleArrayOf(0.35, 0.6, 0.85)
const val VOTE_FOLD_TOL = 0.2
const val VOTE_MIN = 0.2
const val VOTE_FLY = 0.4
const val VOTE_MARGIN = 0.1
const val VOTE_MARGIN_REL = 0.4
const val VOTE_SEP = 0.5

private fun voteScore(g: Gray, cx: Double, cy: Double, r: Double, th: Double, white: Double, black: Double): Double {
    val span = white - black
    val ux = cos(th); val uy = sin(th); val tx = -uy; val ty = ux
    val px = cx + DOT_DIST * r * ux; val py = cy + DOT_DIST * r * uy
    val q = 0.07 * r
    val dot = (bilinear(g, px, py) + bilinear(g, px + q * ux, py + q * uy) + bilinear(g, px - q * ux, py - q * uy) +
        bilinear(g, px + q * tx, py + q * ty) + bilinear(g, px - q * tx, py - q * ty)) / 5
    var a = 0.0; var b = 0.0
    for (k in VOTE_FLANK) {
        a += bilinear(g, px + k * r * tx, py + k * r * ty); b += bilinear(g, px - k * r * tx, py - k * r * ty)
    }
    val f = min(a, b) / VOTE_FLANK.size
    return min((white - dot) / span, (f - black) / span)
}

fun frontVote(g: Gray, cx: Double, cy: Double, r: Double, white: Double, black: Double, fold: Pair<Int, Double>?,
              cands: DoubleArray): List<DoubleArray>? {
    val span = white - black
    if (span <= 20 || r < 3) return null
    val ring = DoubleArray(VOTE_N)
    for (k in 0 until VOTE_N) {
        val th = k * (2 * PI / VOTE_N)
        ring[k] = bilinear(g, cx + DOT_DIST * r * cos(th), cy + DOT_DIST * r * sin(th))
    }
    val hyp = ArrayList<Double>(12)
    for (i in 0 until VOTE_N) {
        val im = (i - 1 + VOTE_N) % VOTE_N; val ip = (i + 1) % VOTE_N
        val d = (white - ring[i]) / span
        if (d >= 0.25 && ring[i] <= ring[im] && ring[i] <= ring[ip]) {
            val den = ring[im] - 2 * ring[i] + ring[ip]
            val di = if (den > 1e-6) 0.5 * (ring[im] - ring[ip]) / den else 0.0
            hyp.add((i + di.coerceIn(-0.5, 0.5)) * 2 * PI / VOTE_N)
        }
    }
    for (k in 0 until cands.size / 2) hyp.add(atan2(cands[2 * k + 1] - cy, cands[2 * k] - cx))
    if (fold != null) {
        val (n, a) = fold
        val step = 2 * PI / n
        for (k in 0 until n) hyp.add(a + k * step)
        hyp.removeAll { abs(pmod(it - a + 0.5 * step, step) - 0.5 * step) > VOTE_FOLD_TOL }
    }
    if (hyp.isEmpty()) return null
    val sc = hyp.map { doubleArrayOf(voteScore(g, cx, cy, r, it, white, black), it) }.sortedByDescending { it[0] }
    if (sc[0][0] < VOTE_MIN) return null
    val b0 = sc[0][1]
    val ux = cos(b0); val uy = sin(b0); val tx = -uy; val ty = ux
    val px = cx + DOT_DIST * r * ux; val py = cy + DOT_DIST * r * uy
    var sw = 0.0; var sx = 0.0; var sy = 0.0
    for (i in 0 until 5) for (j in 0 until 5) {
        val a = (-0.22 + 0.11 * i) * r; val b = (-0.22 + 0.11 * j) * r
        val x = px + a * ux + b * tx; val y = py + a * uy + b * ty
        val w = max(0.0, (white - bilinear(g, x, y)) / span - 0.35)
        sw += w; sx += w * x; sy += w * y
    }
    if (sw > 0.5) sc[0][1] = atan2(sy / sw - cy, sx / sw - cx)
    return sc
}

fun voteClear(v: List<DoubleArray>): Boolean = v[0][0] >= VOTE_FLY && voteMargin(v) >= max(VOTE_MARGIN, VOTE_MARGIN_REL * v[0][0])

fun voteMargin(v: List<DoubleArray>): Double {
    val b0 = v[0][1]
    var other = 0.0
    for (k in 1 until v.size) if (abs(pmod(v[k][1] - b0 + PI, 2 * PI) - PI) > VOTE_SEP) other = max(other, v[k][0])
    return v[0][0] - other
}
