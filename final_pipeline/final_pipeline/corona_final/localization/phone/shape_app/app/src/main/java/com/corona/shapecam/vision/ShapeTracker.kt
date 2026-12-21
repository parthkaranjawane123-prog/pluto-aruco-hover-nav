package com.corona.shapecam.vision

import org.opencv.core.Mat
import org.opencv.core.Size
import org.opencv.imgproc.Imgproc
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.ceil
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.ln
import kotlin.math.max
import kotlin.math.min
import kotlin.math.pow
import kotlin.math.sin

data class Settings(
    var markerMm: Double = MARKER_MM,
    var stripes: Int = 8,
    var maxMarkers: Int = 10,
    var minDistM: Double = 0.5,
    var maxDistM: Double = 4.5,
    var adaptC: Int = 12,
    var ringBlackFrac: Double = 0.75,
    var maxMiss: Int = 5,
    var confirmHits: Int = 2,
    var dotConfirm: Int = 2,
    var ringConfirm: Int = 3,
    var dotTimeout: Int = 4,
    var idFailUnlock: Int = 3,
    var vetoFrames: Int = 45,
    var maxVerify: Int = 8,
    var vetoVerify: Int = 15,
    var lockTimeout: Int = 30,
    var publishUntrusted: Boolean = false,
    var voteWindow: Int = 15,
    var lockVotes: Int = 6,
    var lockFast: Int = 4,
    var lockFrac: Double = 0.8,
    var verifyEvery: Int = 10,
    var edgeMargin: Double = 1.6,
    var fps: Double = 30.0,
    var searchScale: Int = 2,
    var searchBin: Boolean = true,
    var expect: Int = 0,
    var fleet: Set<Int> = emptySet(),
    var idleSearchEvery: Int = 4,
    var ghostFrames: Int = 30,
    var ghostMaxR: Double = 5.0,
    var quietSweeps: Int = 2,
    var maxSpeed: Double = 2.0,
    var blurPx: Double = 1.0,
    var yawFix: Boolean = true,
    var yawGateDeg: Double = 20.0,
    var yawGateRate: Double = 3.0,
    var yawSwitchS: Double = 0.5,
    var yawVote: Boolean = true,
)

fun Settings.forFps(fps: Double): Settings {
    val k = fps / 30.0
    fun f(n: Int) = Math.round(n * k).toInt()
    return copy(fps = fps, vetoFrames = f(vetoFrames), vetoVerify = f(vetoVerify), ghostFrames = f(ghostFrames),
        lockTimeout = f(lockTimeout))
}

class Ghost(val cx: Double, val cy: Double, val r: Double, val tag: Int, val tid: Int, val level: Double?,
            val contrast: Double, val beta: Double, val frame: Int)

class Track(var tid: Int, var cx: Double, var cy: Double, var r: Double, voteWindow: Int = 15) {
    var vx = 0.0; var vy = 0.0
    var beta = -0.45
    val votes = BoundedDeque(voteWindow)
    var tag = -1
    var hits = 0
    var miss = 0
    var lastHit = 0
    var det: Det? = null
    var phi: Double? = null
    var level: Double? = null
    var contrast = 0.0
    var dotHits = 0
    var ringHits = 0
    var born = 0
    var idOk = -1_000_000_000
    var idFail = 0
    var reread = false
    var suspect = false
    var anchorPhi: Double? = null
    var blur2 = 0.0
    var blurN = 0
    var anchorFrame = -1_000_000_000
    val rHist = ArrayDeque<Double>()
    var phiFrame = -1_000_000_000
    var tagClash = false
    var jumpPhi: Double? = null
    var jumpN = 0
    var jumpFrame = -1_000_000_000
}

class BoundedDeque(private val cap: Int) : Iterable<Int> {
    private val d = ArrayDeque<Int>()
    val size get() = d.size
    fun add(v: Int) { d.addLast(v); while (d.size > cap) d.removeFirst() }
    fun clear() = d.clear()
    fun count(v: Int) = d.count { it == v }
    fun isEmpty() = d.isEmpty()
    override fun iterator() = d.iterator()
    fun mostCommon(): Pair<Int, Int> {
        val order = LinkedHashMap<Int, Int>()
        for (v in d) order[v] = (order[v] ?: 0) + 1
        var best = -1; var n = -1
        for ((k, c) in order) if (c > n) { best = k; n = c }
        return Pair(best, n)
    }
}

class Frame(val mat: Mat, val px: Gray, val chroma: Chroma? = null)

class Chroma(val u: java.nio.ByteBuffer, val v: java.nio.ByteBuffer, val rowStride: Int, val pixelStride: Int,
             val w: Int, val h: Int) {
    fun u(x: Int, y: Int) = u.get(y * rowStride + x * pixelStride).toInt() and 0xFF
    fun v(x: Int, y: Int) = v.get(y * rowStride + x * pixelStride).toInt() and 0xFF
}

class ShapeTracker(val W: Int, val H: Int, fPx: Double, val s: Settings = Settings()) {
    val rMin: Double
    val rMax: Double
    private val block: Int
    val fleet: Set<Int> = s.fleet.toSet()
    val tracks = ArrayList<Track>()
    private var nextId = 0
    var frame = 0
        private set
    var msTrack = 0.0; var msSearch = 0.0
    var pxTrack = 0; var pxSearch = 0
    val ghosts = ArrayList<Ghost>()
    private val veto = HashMap<Long, Int>()
    var plausible: ((Double, Double, Double) -> Boolean)? = null
    var blur2 = s.blurPx * s.blurPx
    private var blurN = 0
    private var quiet = 0
    private var nTracksSeen = 0
    private var nSearch = 0
    private var nRot = 0
    private var chroma: Chroma? = null

    init {
        val rM = s.markerMm / 2000.0
        rMin = fPx * rM / s.maxDistM
        rMax = fPx * rM / s.minDistM
        block = (4 * rMax).toInt() or 1
    }

    fun step(f: Frame): List<Track> {
        frame += 1
        chroma = f.chroma
        curPx = f.px
        pxTrack = 0; pxSearch = 0
        val t0 = System.nanoTime()
        for (tr in ArrayList(tracks)) trackOne(f, tr)
        ghostsStep(f)
        val t1 = System.nanoTime()
        search(f)
        dedupe()
        val t2 = System.nanoTime()
        msTrack = (t1 - t0) / 1e6; msSearch = (t2 - t1) / 1e6
        resolveTags()
        prune()
        return tracks.filter {
            it.lastHit == frame && confirmed(it) && (it.tag >= 0 || s.publishUntrusted) &&
                (fleet.isEmpty() || it.tag < 0 || it.tag in fleet)
        }
    }

    private fun crop(f: Frame, x0: Int, y0: Int, x1: Int, y1: Int) =
        Plane(f.mat.submat(y0, y1, x0, x1), f.px.crop(x0, y0, x1, y1))

    private fun trackOne(f: Frame, tr: Track) {
        val gap = frame - tr.lastHit
        val px = tr.cx + tr.vx * gap; val py = tr.cy + tr.vy * gap
        val speed = hypot(tr.vx, tr.vy)
        val slack = if (tr.hits < 2) tr.r / (s.markerMm / 2000.0) * s.maxSpeed / s.fps else 1.5 * speed
        val half = (1.65 * tr.r + slack + 4) * 1.4.pow(min(tr.miss, 3))
        val gate = if (tr.hits >= 2) max(0.8 * tr.r, 2.0 * speed + 0.5 * tr.r) else slack + 0.8 * tr.r
        val x0 = max(0.0, px - half).toInt(); val x1 = min(W.toDouble(), px + half + 1).toInt()
        val y0 = max(0.0, py - half).toInt(); val y1 = min(H.toDouble(), py + half + 1).toInt()
        var best: Det? = null; var bestE = 0.0
        val locked = tr.tag >= 0
        var needId = false
        if (x1 - x0 > 8 && y1 - y0 > 8) {
            needId = !locked || tr.miss > 0 || tr.reread || tr.idFail > 0 || tr.suspect ||
                frame % s.verifyEvery == tr.tid % s.verifyEvery
            val th = tr.level?.let { Thresh.Level(it) } ?: Thresh.Otsu
            pxTrack += (x1 - x0) * (y1 - y0)
            val pl = crop(f, x0, y0, x1, y1)
            val dets = detectRegion(pl, x0.toDouble(), y0.toDouble(), 0.7 * tr.r, 1.4 * tr.r, th, needId = needId,
                wantDot = true, shapeCheck = s.yawFix, yawVote = s.yawVote, ringBlackFrac = s.ringBlackFrac, betaHint = tr.beta,
                shapeHint = if (locked) tagShape(tr.tag) else -1)
            pl.mat.release()
            for (d in dets) {
                val lv = d.levels
                if (tr.contrast != 0.0 && (lv == null || lv[1] - lv[0] < 0.5 * tr.contrast)) continue
                if (locked && tr.miss > 0 && (d.shape < 0 || d.inner == null || tagOf(d.shape, d.inner!!) != tr.tag)) continue
                var e = hypot(d.cx - px, d.cy - py)
                if (locked && needId && d.shape >= 0 && d.inner != null && tagOf(d.shape, d.inner!!) != tr.tag) e += gate
                if (e < gate * 1.4.pow(min(tr.miss, 3)) && (best == null || e < bestE)) { best = d; bestE = e }
            }
        }
        if (best == null) {
            tr.miss += 1
            if (tr.miss > s.maxMiss || (!confirmed(tr) && tr.miss >= 2)) {
                tracks.remove(tr)
                if (tr.tag >= 0) ghosts.add(Ghost(tr.cx, tr.cy, tr.r, tr.tag, tr.tid, tr.level, tr.contrast, tr.beta, frame))
            }
            return
        }
        val d = best
        if (needId && !colourOk(d)) {
            tracks.remove(tr)
            vetoAt(d.cx, d.cy)
            return
        }
        tr.suspect = locked && !(d.ringOk || dotSeen(d.dotSrc))
        if (locked && needId) {
            val read = if (d.shape >= 0 && d.inner != null) tagOf(d.shape, d.inner!!) else null
            if (read == tr.tag) {
                tr.idOk = frame; tr.idFail = 0
            } else if (read != null || !(d.ringOk || dotSeen(d.dotSrc))) {
                tr.idFail += 1
                if (tr.idFail >= s.idFailUnlock) {
                    tr.tag = -1; tr.idFail = 0; tr.reread = false
                    tr.votes.clear()
                    tr.born = frame
                }
            }
        }
        update(tr, d)
    }

    private fun colourOk(d: Det): Boolean {
        val c = chroma ?: return true
        val band = d.bandPx ?: return true
        val paper = d.paperPx ?: return true
        fun ch(pts: DoubleArray): DoubleArray {
            var su = 0.0; var sv = 0.0; var sy = 0.0
            val n = pts.size / 2
            for (i in 0 until n) {
                val x = Math.rint(pts[2 * i]).toInt().coerceIn(0, W - 1)
                val y = Math.rint(pts[2 * i + 1]).toInt().coerceIn(0, H - 1)
                val cx = (x / 2).coerceAtMost(c.w - 1); val cy = (y / 2).coerceAtMost(c.h - 1)
                su += c.u(cx, cy) - 128.0
                sv += c.v(cx, cy) - 128.0
                sy += currentY(x, y)
            }
            return doubleArrayOf(sv / n / 0.713, su / n / 0.564, sy / n)
        }
        val ci = ch(band); val cp = ch(paper)
        val k = ci[2] / max(cp[2], 1.0)
        return hypot(ci[0] - cp[0] * k, ci[1] - cp[1] * k) < CHROMA_MAX
    }

    private var curPx: Gray? = null
    private fun currentY(x: Int, y: Int) = curPx?.at(x, y)?.toDouble() ?: 0.0

    private fun cellKey(x: Double, y: Double): Long {
        val cx = Math.floorDiv(x.toInt(), VETO_CELL).toLong(); val cy = Math.floorDiv(y.toInt(), VETO_CELL).toLong()
        return (cx shl 32) xor (cy and 0xffffffffL)
    }

    private fun vetoAt(x: Double, y: Double, frames: Int? = null) { veto[cellKey(x, y)] = frame + (frames ?: s.vetoFrames) }
    private fun vetoed(x: Double, y: Double) = (veto[cellKey(x, y)] ?: -1) >= frame

    private fun prune() {
        for (t in ArrayList(tracks)) {
            val age = frame - t.born
            if ((t.dotHits == 0 && t.ringHits == 0 && age >= s.dotTimeout) || (t.tag < 0 && age >= s.lockTimeout)) {
                tracks.remove(t)
                vetoAt(t.cx, t.cy)
            }
        }
        if (veto.size > 512) veto.entries.removeIf { it.value < frame }
    }

    private fun ghostsStep(f: Frame) {
        val keep = ArrayList<Ghost>()
        for (g in ghosts) {
            val age = frame - g.frame
            if (tracks.any { it.tag == g.tag }) continue
            if (age > s.ghostFrames) {
                if (g.tag !in fleet) continue
                if (frame % 4 != 0) { keep.add(g); continue }
            }
            val pxPerM = g.r / (s.markerMm / 2000.0)
            val half = min(1.65 * g.r + pxPerM * s.maxSpeed * age / s.fps + 4, s.ghostMaxR * g.r + 8)
            val x0 = max(0.0, g.cx - half).toInt(); val x1 = min(W.toDouble(), g.cx + half + 1).toInt()
            val y0 = max(0.0, g.cy - half).toInt(); val y1 = min(H.toDouble(), g.cy + half + 1).toInt()
            if (x1 - x0 < 8 || y1 - y0 < 8) { keep.add(g); continue }
            pxTrack += (x1 - x0) * (y1 - y0)
            val pl = crop(f, x0, y0, x1, y1)
            val dets = detectRegion(pl, x0.toDouble(), y0.toDouble(), 0.7 * g.r, 1.4 * g.r,
                g.level?.let { Thresh.Level(it) } ?: Thresh.Otsu, needId = true, wantDot = true, shapeCheck = s.yawFix, yawVote = s.yawVote,
                ringBlackFrac = s.ringBlackFrac, betaHint = g.beta)
            pl.mat.release()
            var hit: Det? = null
            for (d in dets) {
                if (d.shape < 0 || d.inner == null || tagOf(d.shape, d.inner!!) != g.tag) continue
                val lv = d.levels
                if (g.contrast != 0.0 && (lv == null || lv[1] - lv[0] < 0.5 * g.contrast)) continue
                if (tracks.any { hypot(d.cx - it.cx, d.cy - it.cy) < 1.5 * it.r } || !colourOk(d)) continue
                if (hit == null || hypot(d.cx - g.cx, d.cy - g.cy) < hypot(hit.cx - g.cx, hit.cy - g.cy)) hit = d
            }
            if (hit == null) { keep.add(g); continue }
            val tr = Track(g.tid, hit.cx, hit.cy, rOf(hit, g.beta), s.voteWindow)
            tr.beta = g.beta
            repeat(s.lockFast) { tr.votes.add(g.tag) }
            tr.tag = g.tag; tr.lastHit = frame; tr.hits = s.confirmHits - 1; tr.level = g.level
            tr.contrast = g.contrast; tr.dotHits = s.dotConfirm; tr.born = frame
            update(tr, hit)
            tracks.add(tr)
        }
        ghosts.clear(); ghosts.addAll(keep)
    }

    private fun update(tr: Track, d: Det) {
        val gap = frame - tr.lastHit
        if (tr.hits != 0 && gap > 0) {
            tr.vx = 0.5 * tr.vx + 0.5 * (d.cx - tr.cx) / gap
            tr.vy = 0.5 * tr.vy + 0.5 * (d.cy - tr.cy) / gap
        }
        val ro = d.rOuter
        if (ro != null && ro != 0.0) {
            val b = (ro - d.rHole) / 3.0
            if (abs(b) < 0.25 * ro) tr.beta = 0.8 * tr.beta + 0.2 * b
        }
        val r = rOf(d, tr.beta)
        tr.r = if (tr.hits == 0) r else 0.7 * tr.r + 0.3 * r
        tr.rHist.addLast(r); while (tr.rHist.size > 5) tr.rHist.removeFirst()
        val shp = if (tr.tag >= 0) tagShape(tr.tag) else d.shape
        val rs = d.rSide
        if (rs != null && ro != null && ro != 0.0 && shp >= 0 && SIDES[shp] > 0 && r >= 6.0) {
            var s2 = (1.0 - r / rs) * rs * rs / CORNER_C[shp]
            if (s2 > -1.0 && s2 < 9.0) {
                s2 = max(s2, 0.0)
                tr.blurN += 1
                var k = max(0.1, 1.0 / tr.blurN)
                tr.blur2 = (1 - k) * tr.blur2 + k * s2
                blurN += 1
                k = max(0.05, 1.0 / blurN)
                blur2 = (1 - k) * blur2 + k * s2
            }
        }
        tr.cx = d.cx; tr.cy = d.cy
        tr.hits += 1
        tr.miss = 0
        tr.lastHit = frame
        tr.det = d
        val was = confirmed(tr)
        if (d.dot != null && dotSeen(d.dotSrc)) tr.dotHits += 1
        if (d.ringOk) tr.ringHits += 1
        val lv = d.levels
        if (lv != null && lv[1] - lv[0] > 30) {
            val mid = 0.5 * (lv[0] + lv[1])
            tr.level = tr.level?.let { 0.7 * it + 0.3 * mid } ?: mid
            val con = lv[1] - lv[0]
            tr.contrast = if (tr.contrast == 0.0) con else 0.8 * tr.contrast + 0.2 * con
        }
        heading(tr, d)
        if (d.shape >= 0 && d.inner != null) tr.votes.add(tagOf(d.shape, d.inner!!))
        val wasTag = tr.tag
        tr.tag = lockedTag(tr)
        if (tr.tag >= 0 && wasTag != tr.tag) { tr.idOk = frame; tr.idFail = 0 }
        if (!was && confirmed(tr)) quiet = 0
    }

    private fun wrap(a: Double) = pmod(a + PI, 2 * PI) - PI

    private fun blobOk(tr: Track, d: Det): Boolean {
        fun bearing(x: Double, y: Double) = atan2(y - d.cy, x - d.cx)
        fun dev(a: Double, b: Double) = abs(wrap(a - b))
        val gap = frame - tr.phiFrame
        val last = tr.phi
        if (last == null || gap > 30) {
            if (d.dotCands.size > 1) d.dotConf = min(d.dotConf, FOLD_YAW_CONF)
            return true
        }
        if (d.dotCands.size > 1) {
            val c = d.dotCands.minByOrNull { dev(bearing(it[1], it[2]), last) }!!
            d.dot = doubleArrayOf(c[1], c[2]); d.dotConf = 1.0 - c[0] / 0.18 * 0.5
        }
        val dot = d.dot!!
        val phi = bearing(dot[0], dot[1])
        val lim = Math.toRadians(s.yawGateDeg + s.yawGateRate * gap)
        if (dev(phi, last) <= lim) { tr.jumpN = 0; return true }
        val jp = tr.jumpPhi
        tr.jumpN = if (jp != null && frame - tr.jumpFrame <= 2 && dev(phi, jp) <= Math.toRadians(s.yawGateDeg)) tr.jumpN + 1 else 1
        tr.jumpPhi = phi; tr.jumpFrame = frame
        if (tr.jumpN >= max(2, Math.round(s.yawSwitchS * s.fps).toInt())) { tr.jumpN = 0; return true }
        d.dot = null; d.dotSrc = ""; d.dotConf = 0.0
        return false
    }

    private fun headingVote(tr: Track, d: Det) {
        fun dev(a: Double, b: Double) = abs(wrap(a - b))
        d.dot = null; d.dotSrc = ""; d.dotConf = 0.0
        val v = d.vote
        val gap = frame - tr.phiFrame
        val last = tr.phi
        if (v != null) {
            var phi = v[0][1]; var conf = FOLD_YAW_CONF
            val m = voteMargin(v)
            if (voteClear(v)) conf = min(1.0, 0.5 + m)
            else if (last != null && gap <= 30) {
                val lim = Math.toRadians(s.yawGateDeg + s.yawGateRate * gap)
                val near = v.filter { it[0] >= VOTE_MIN && dev(it[1], last) <= lim }.maxByOrNull { it[0] }
                if (near != null) { phi = near[1]; conf = 0.5 }
            }
            val r = rOf(d, tr.beta)
            d.dot = doubleArrayOf(d.cx + DOT_DIST * r * cos(phi), d.cy + DOT_DIST * r * sin(phi))
            d.dotConf = conf; d.dotSrc = "vote"
            if (conf >= 0.5) { tr.phi = phi; tr.phiFrame = frame }
            return
        }
        val fold = d.fold
        if (fold == null || last == null || gap > 60) return
        val (n, a) = fold
        val step = 2 * PI / n
        val phi = a + Math.rint((last - a) / step) * step
        if (dev(phi, last) > 0.35 * step) return
        val r = rOf(d, tr.beta)
        d.dot = doubleArrayOf(d.cx + DOT_DIST * r * cos(phi), d.cy + DOT_DIST * r * sin(phi))
        d.dotConf = FOLD_YAW_CONF; d.dotSrc = "fold"
    }

    private fun heading(tr: Track, d: Det) {
        if (s.yawVote) { headingVote(tr, d); return }
        if (d.dot != null && s.yawFix && d.dotSrc == "blob" && !blobOk(tr, d)) return
        val dot = d.dot
        if (dot != null) {
            val phi = atan2(dot[1] - d.cy, dot[0] - d.cx)
            val gap = frame - tr.phiFrame
            val last = tr.phi
            if ((d.dotSrc == "dip" || d.dotSrc == "bump") && last != null && gap <= 10 && abs(wrap(phi - last)) > MAX_YAW_STEP * gap) {
                d.dot = null; d.dotSrc = ""; d.dotConf = 0.0
            } else {
                tr.phi = phi
                tr.phiFrame = frame
                if (d.dotSrc == "blob") {
                    tr.anchorPhi = phi; tr.anchorFrame = frame
                } else {
                    val ga = frame - tr.anchorFrame
                    val ap = tr.anchorPhi
                    if (ap != null && ga <= 10 && abs(wrap(phi - ap)) <= MAX_YAW_STEP * ga) {
                        tr.anchorPhi = phi; tr.anchorFrame = frame
                    } else {
                        d.dotConf = FOLD_YAW_CONF
                    }
                }
                return
            }
        }
        val fold = d.fold
        val last = tr.phi
        if (fold == null || last == null || frame - tr.phiFrame > 60) return
        val (n, a) = fold
        val step = 2 * PI / n
        val k = Math.rint((last - a) / step)
        val phi = a + k * step
        if (abs(wrap(phi - last)) > 0.35 * step) return
        tr.phi = phi
        val r = rOf(d, tr.beta)
        d.dot = doubleArrayOf(d.cx + DOT_DIST * r * cos(phi), d.cy + DOT_DIST * r * sin(phi))
        d.dotConf = FOLD_YAW_CONF
        d.dotSrc = "fold"
    }

    fun confirmed(tr: Track) = tr.hits >= s.confirmHits && (tr.dotHits >= s.dotConfirm || tr.ringHits >= s.ringConfirm)

    fun rPub(tr: Track): Double {
        val sorted = tr.rHist.sorted()
        val n = sorted.size
        var r = if (n % 2 == 1) sorted[n / 2] else 0.5 * (sorted[n / 2 - 1] + sorted[n / 2])
        if (tr.tag >= 0) {
            val shp = tagShape(tr.tag)
            val b2 = if (tr.blurN >= 3) tr.blur2 else blur2
            r /= max(1.0 - CORNER_C[shp] * b2 / (r * r), 0.8)
        }
        return r
    }

    private fun lockedTag(tr: Track): Int {
        if (tr.votes.isEmpty() || !confirmed(tr)) return -1
        val (top, n) = tr.votes.mostCommon()
        val len = tr.votes.size
        if (tr.tag >= 0 && tr.votes.count(tr.tag) >= 0.5 * len) return tr.tag
        if (n >= s.lockVotes && n >= s.lockFrac * len) return top
        if (n == len && len >= s.lockFast) return top
        return -1
    }

    fun tagConf(tr: Track): Double {
        if (tr.votes.isEmpty()) return 0.0
        if (tr.tag < 0) return min(0.79, tr.votes.mostCommon().second.toDouble() / tr.votes.size)
        if (tr.tagClash) return 0.5
        return max(0.8, tr.votes.count(tr.tag).toDouble() / tr.votes.size)
    }

    private fun resolveTags() {
        val by = LinkedHashMap<Int, MutableList<Track>>()
        for (t in tracks) {
            t.tagClash = false
            if (t.tag >= 0) by.getOrPut(t.tag) { ArrayList() }.add(t)
        }
        for (ts in by.values) {
            if (ts.size < 2) { for (t in ts) t.reread = false; continue }
            val sorted = ts.sortedWith(compareByDescending<Track> { it.idOk }.thenByDescending { it.hits })
            sorted[0].reread = false
            for (t in sorted.drop(1)) { t.tagClash = true; t.reread = true }
        }
    }

    private fun missing(): MutableSet<Int> {
        if (fleet.isEmpty()) return HashSet()
        val have = tracks.filter { it.tag >= 0 && confirmed(it) }.map { it.tag }.toSet()
        return fleet.filter { it !in have }.toMutableSet()
    }

    private fun halve(src: Mat, times: Int): Mat {
        var g = src
        repeat(times) {
            val dst = Mat()
            if (s.searchBin) Imgproc.resize(g, dst, Size(), 0.5, 0.5, Imgproc.INTER_AREA)
            else Imgproc.resize(g, dst, Size(), 0.5, 0.5, Imgproc.INTER_NEAREST)
            if (g !== src) g.release()
            g = dst
        }
        return g
    }

    private fun border(f: Frame, lost: Set<Int>): List<DoubleArray> {
        var q = s.searchScale
        val rs = ghosts.filter { it.tag in lost }.map { it.r }
        val rb = (rs.maxOrNull() ?: rMin).coerceIn(rMin, rMax)
        val d = min(5.0 * rb, H / 2.0).toInt()
        val stripe = W * (ceil(H.toDouble() / max(1, s.stripes)).toInt() + (3.4 * rMax).toInt())
        if (2.0 * d * (W + H) > 1.1 * stripe) q *= 2
        val rLo = max(rMin, 0.6 * rb); val rHi = min(rMax, 1.6 * rb)
        val noms = ArrayList<DoubleArray>()
        val halvings = Math.rint(ln(q.toDouble()) / ln(2.0)).toInt()
        for (b in arrayOf(intArrayOf(0, 0, W, d), intArrayOf(0, H - d, W, H), intArrayOf(0, d, d, H - d), intArrayOf(W - d, d, W, H - d))) {
            val (x0, y0, x1, y1) = b
            if (x1 <= x0 || y1 <= y0) continue
            val sub = f.mat.submat(y0, y1, x0, x1)
            val g = Prof.t(Prof.RESIZE) { halve(sub, halvings) }
            if (min(g.rows(), g.cols()) < 8) { if (g !== sub) g.release(); sub.release(); continue }
            pxSearch += g.rows() * g.cols()
            val blobs = ArrayList<DoubleArray>()
            val holes = detectRegion(Plane(g, Prof.t(Prof.GRAYOF) { Gray.of(g) }), 0.0, 0.0, rLo / q, rHi / q,
                Thresh.Adaptive(max(3, (4 * rHi / q).toInt() or 1), s.adaptC), needId = false, wantDot = false,
                ringBlackFrac = 0.6, blobs = blobs)
            if (g !== sub) g.release()
            sub.release()
            for (dt in holes) noms.add(doubleArrayOf(dt.cx * q + x0, dt.cy * q + y0, rOf(dt, -0.45 / q) * q))
            for (bl in blobs) noms.add(doubleArrayOf(bl[0] * q + x0, bl[1] * q + y0, bl[2] * q))
        }
        return noms
    }

    private fun check(f: Frame, noms: List<DoubleArray>): List<Det> {
        val dets = ArrayList<Det>()
        for (nm in noms) {
            if (dets.size >= s.maxVerify) break
            val cx = nm[0]; val cy = nm[1]; val r = nm[2]
            if (tracks.any { hypot(cx - it.cx, cy - it.cy) < 1.5 * it.r } || vetoed(cx, cy) ||
                dets.any { hypot(cx - it.cx, cy - it.cy) < r }) continue
            val d = verify(f, cx, cy, r)
            if (d == null) vetoAt(cx, cy, s.vetoVerify) else dets.add(d)
        }
        return dets
    }

    private fun adopt(dets: List<Det>, missing: MutableSet<Int>) {
        for (d in dets) {
            if (tracks.any { hypot(d.cx - it.cx, d.cy - it.cy) < 1.5 * it.r }) continue
            if (!d.ringOk && (d.dot == null || !dotSeen(d.dotSrc))) continue
            val r = rOf(d, -0.45)
            val nConf = tracks.count { confirmed(it) }
            if (nearEdge(d.cx, d.cy, r) || nConf >= s.maxMarkers || vetoed(d.cx, d.cy)) continue
            if (!colourOk(d)) { vetoAt(d.cx, d.cy); continue }
            val pl = plausible
            if (pl != null && !pl(d.cx, d.cy, r)) { vetoAt(d.cx, d.cy); continue }
            val tag = if (d.shape >= 0 && d.inner != null) tagOf(d.shape, d.inner!!) else -1
            val g = if (tag in missing) ghosts.firstOrNull { it.tag == tag } else null
            val tr: Track
            if (g != null && d.ringOk && d.dot != null && dotSeen(d.dotSrc)) {
                tr = Track(g.tid, d.cx, d.cy, r, s.voteWindow)
                tr.beta = g.beta
                repeat(s.lockFast) { tr.votes.add(tag) }
                tr.tag = tag; tr.lastHit = frame; tr.hits = s.confirmHits - 1; tr.level = g.level
                tr.contrast = g.contrast; tr.dotHits = s.dotConfirm; tr.born = frame
                missing.remove(tag)
            } else {
                tr = Track(nextId, d.cx, d.cy, r, s.voteWindow)
                tr.lastHit = frame; tr.born = frame
                nextId += 1
            }
            update(tr, d)
            tracks.add(tr)
        }
    }

    private fun search(f: Frame) {
        val n = max(1, s.stripes)
        val nTracks = tracks.count { confirmed(it) }
        if (nTracks < nTracksSeen) quiet = 0
        nTracksSeen = nTracks
        val missing = missing()
        val idle = when {
            fleet.isNotEmpty() -> missing.isEmpty()
            s.expect > 0 -> tracks.count { confirmed(it) } >= s.expect
            else -> quiet >= s.quietSweeps * n
        }
        if (idle && frame % s.idleSearchEvery != 0) return
        nSearch += 1
        quiet += 1
        val ghostTags = ghosts.map { it.tag }.toSet()
        val lost = missing.filter { it in ghostTags }.toSet()
        if (lost.isNotEmpty() && nSearch % 2 == 0 && s.searchScale > 1) {
            adopt(check(f, border(f, lost)), missing)
            return
        }
        nRot += 1
        val k = nRot % n
        val sh = ceil(H.toDouble() / n).toInt()
        val overlap = (3.4 * rMax).toInt()
        val y0 = max(0, k * sh - overlap / 2)
        val y1 = min(H, (k + 1) * sh + overlap / 2)
        val q = s.searchScale
        val dets: List<Det>
        if (q > 1) {
            val sub = f.mat.submat(y0, y1, 0, W)
            val g = Mat()
            Prof.t(Prof.RESIZE) { Imgproc.resize(sub, g, Size(), 1.0 / q, 1.0 / q, if (s.searchBin) Imgproc.INTER_AREA else Imgproc.INTER_NEAREST) }
            sub.release()
            val blobs = ArrayList<DoubleArray>()
            val holes = detectRegion(Plane(g, Prof.t(Prof.GRAYOF) { Gray.of(g) }), 0.0, 0.0, rMin / q, rMax / q,
                Thresh.Adaptive((block / q) or 1, s.adaptC), needId = false, wantDot = false, ringBlackFrac = 0.6, blobs = blobs)
            pxSearch += g.rows() * g.cols()
            g.release()
            val noms = ArrayList<DoubleArray>()
            for (d in holes) noms.add(doubleArrayOf(d.cx * q, d.cy * q + y0, rOf(d, -0.45 / q) * q))
            for (b in blobs) noms.add(doubleArrayOf(b[0] * q, b[1] * q + y0, b[2] * q))
            dets = check(f, noms)
        } else {
            val pl = crop(f, 0, y0, W, y1)
            dets = detectRegion(pl, 0.0, y0.toDouble(), rMin, rMax, Thresh.Adaptive(block, s.adaptC), needId = true,
                wantDot = true, shapeCheck = s.yawFix, yawVote = s.yawVote, ringBlackFrac = s.ringBlackFrac)
            pl.mat.release()
            pxSearch += W * (y1 - y0)
        }
        adopt(dets, missing)
    }

    private fun verify(f: Frame, cx: Double, cy: Double, r: Double): Det? {
        val half = 1.9 * r + 4
        val x0 = max(0.0, cx - half).toInt(); val x1 = min(W.toDouble(), cx + half + 1).toInt()
        val y0 = max(0.0, cy - half).toInt(); val y1 = min(H.toDouble(), cy + half + 1).toInt()
        if (x1 - x0 < 8 || y1 - y0 < 8) return null
        pxSearch += (x1 - x0) * (y1 - y0)
        val pl = crop(f, x0, y0, x1, y1)
        val dets = detectRegion(pl, x0.toDouble(), y0.toDouble(), max(rMin, 0.6 * r), min(rMax, 1.7 * r), Thresh.Otsu,
            needId = true, wantDot = true, shapeCheck = s.yawFix, yawVote = s.yawVote, ringBlackFrac = s.ringBlackFrac)
        pl.mat.release()
        return dets.filter { hypot(it.cx - cx, it.cy - cy) < max(r, 4.0) }.minByOrNull { hypot(it.cx - cx, it.cy - cy) }
    }

    private fun nearEdge(cx: Double, cy: Double, r: Double): Boolean {
        val m = s.edgeMargin * r
        return cx < m || cy < m || cx > W - m || cy > H - m
    }

    private fun dedupe() {
        val keep = ArrayList<Track>()
        for (t in tracks.sortedBy { -it.hits }) {
            if (keep.all { hypot(t.cx - it.cx, t.cy - it.cy) > 0.8 * min(t.r, it.r) }) keep.add(t)
        }
        tracks.retainAll(keep.toSet())
    }

    companion object {
        const val VETO_CELL = 24
        fun rOf(d: Det, beta: Double): Double {
            val ro = d.rOuter
            return if (ro != null && ro != 0.0) (2.0 * ro + d.rHole) / 3.0 else d.rHole + 2.0 * beta
        }
    }
}
