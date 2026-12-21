package com.corona.shapecam.tag

import com.corona.shapecam.vision.Gray
import kotlin.math.ceil
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min

data class TagSettings(
    var family: String = "tag36h11",
    var tagMm: Double = 60.0,
    var minDistM: Double = 0.5,
    var maxDistM: Double = 4.5,
    var stripes: Int = 4,
    var fleet: Set<Int> = emptySet(),
    var expect: Int = 0,
    var idleSearchEvery: Int = 4,
    var quietSweeps: Int = 2,
    var maxMiss: Int = 5,
    var confirmHits: Int = 2,
    var minContrast: Int = 20,
    var fps: Double = 30.0,
    var maxSpeed: Double = 2.0,
    var ghostFrames: Int = 30,
    var ghostMaxSides: Double = 2.5,
    var knownMaxErr: Int = 4,
)

fun TagSettings.forFps(fps: Double): TagSettings = copy(fps = fps, maxMiss = Math.round(maxMiss * fps / 30.0).toInt(),
    ghostFrames = Math.round(ghostFrames * fps / 30.0).toInt())

class TagTrack(val tid: Int, val id: Int) {
    val q = DoubleArray(8)
    val c = DoubleArray(2)
    var vx = 0.0; var vy = 0.0
    var vN = 0
    var hits = 0; var miss = 0; var lastHit = 0; var born = 0
    var hamming = 0
    var side = 0.0
    var src = ""
    var rms = 0.0
}

class TagGhost(val tid: Int, val id: Int, val cx: Double, val cy: Double, val side: Double, val frame: Int)

class TagTracker(val W: Int, val H: Int, fPx: Double, val s: TagSettings = TagSettings()) {
    val fam = TagFamily.byName(s.family)
    val sideMin = fPx * s.tagMm / 1000.0 / s.maxDistM
    val sideMax = fPx * s.tagMm / 1000.0 / s.minDistM
    val searchStep = if (sideMin / fam.cells >= 3.0) 2 else 1
    private val searchTile = (ceil(0.6 * sideMax / fam.cells / searchStep).toInt()).coerceIn(4, 12)
    val fleet: Set<Int> = s.fleet.toSet()
    val tracks = ArrayList<TagTrack>()
    val ghosts = ArrayList<TagGhost>()
    var plausible: ((Double, Double, Double) -> Boolean)? = null
    var frame = 0
        private set
    var msTrack = 0.0; var msSearch = 0.0
    var nEdge = 0L; var nRoi = 0L; var nMiss = 0L; var nFound = 0L; var nGhost = 0L; var nBorder = 0L
    private var nextTid = 0
    private var nRot = 0
    private var nSearch = 0
    private var quiet = 0
    private var nSeen = 0
    private val tagM = s.tagMm / 1000.0
    private val finder = QuadFinder().also { it.minContrast = s.minContrast }
    private val sc = QuadScratch()
    private val quads = ArrayList<DoubleArray>()
    private val tmp = DoubleArray(8)
    private val cc = DoubleArray(2)
    val pixels get() = finder.pixels

    fun step(img: Gray): List<TagTrack> {
        frame++
        finder.pixels = 0
        val t0 = System.nanoTime()
        for (tr in ArrayList(tracks)) follow(img, tr)
        ghostsStep(img)
        val t1 = System.nanoTime()
        search(img)
        val t2 = System.nanoTime()
        msTrack = (t1 - t0) / 1e6; msSearch = (t2 - t1) / 1e6
        return tracks.filter { it.lastHit == frame && it.hits >= s.confirmHits }
    }

    private fun maxStep(side: Double) = side / tagM * s.maxSpeed / s.fps

    private fun follow(img: Gray, tr: TagTrack) {
        val gap = frame - tr.lastHit
        for (k in 0 until 4) { tmp[2 * k] = tr.q[2 * k] + tr.vx * gap; tmp[2 * k + 1] = tr.q[2 * k + 1] + tr.vy * gap }
        val cell = tr.side / fam.cells
        val speed = hypot(tr.vx, tr.vy)
        val range = (2.0 + 0.5 * speed).coerceAtMost(max(2.0, 0.8 * cell))
        if (refineQuad(img, tmp, range, tmp, sc) && refineQuad(img, tmp, 1.2, tmp, sc)) {
            val rd = readTag(img, tmp, fam, sc, expect = tr.id, maxErr = s.knownMaxErr)
            if (rd != null) { hit(tr, rd, "edge"); nEdge++; return }
        }
        val ms = maxStep(tr.side)
        val slack = if (tr.vN < 2) ms * gap else (3.0 * speed + 0.25 * ms) * gap
        val half = min(0.8 * tr.side + 8.0 + slack, 6.0 * tr.side)
        val px = tr.c[0] + tr.vx * gap; val py = tr.c[1] + tr.vy * gap
        val best = findIn(img, px, py, half, tr.side, tr.id)
        if (best != null) { hit(tr, best, "roi"); nRoi++; return }
        nMiss++
        tr.miss++
        if (tr.miss > s.maxMiss || (tr.hits < s.confirmHits && tr.miss >= 2)) {
            tracks.remove(tr)
            if (tr.hits >= s.confirmHits) {
                ghosts.removeAll { it.id == tr.id }
                ghosts.add(TagGhost(tr.tid, tr.id, tr.c[0], tr.c[1], tr.side, tr.lastHit))
            }
        }
    }

    private fun findIn(img: Gray, px: Double, py: Double, half: Double, side: Double, id: Int): TagRead? {
        val x0 = max(0, (px - half).toInt()); val x1 = min(W, (px + half).toInt() + 1)
        val y0 = max(0, (py - half).toInt()); val y1 = min(H, (py + half).toInt() + 1)
        if (x1 - x0 < 8 || y1 - y0 < 8) return null
        val cell = side / fam.cells
        val stepR = if (cell >= 5.0) 2 else 1
        quads.clear()
        finder.find(img, x0, y0, x1, y1, stepR, (ceil(0.6 * cell / stepR).toInt()).coerceIn(3, 12),
            0.6 * side, 1.6 * side, quads)
        var best: TagRead? = null; var bd = Double.MAX_VALUE
        for (q in quads) {
            val rd = settle(img, q, stepR, id) ?: continue
            quadCentre(rd.corners, cc)
            val d = hypot(cc[0] - px, cc[1] - py)
            if (d < bd) { bd = d; best = rd }
        }
        return best
    }

    private fun settle(img: Gray, q: DoubleArray, step: Int, id: Int = -1): TagRead? {
        if (!refineQuad(img, q, 0.8 * step + 1.5, q, sc)) return null
        if (!refineQuad(img, q, 1.2, q, sc)) return null
        return if (id >= 0) readTag(img, q, fam, sc, expect = id, maxErr = s.knownMaxErr) else readTag(img, q, fam, sc)
    }

    private fun hit(tr: TagTrack, rd: TagRead, src: String) {
        val gap = frame - tr.lastHit
        quadCentre(rd.corners, cc)
        if (tr.hits > 0 && gap in 1..3) {
            val mx = (cc[0] - tr.c[0]) / gap; val my = (cc[1] - tr.c[1]) / gap
            if (tr.vN == 0) { tr.vx = mx; tr.vy = my } else { tr.vx = 0.5 * tr.vx + 0.5 * mx; tr.vy = 0.5 * tr.vy + 0.5 * my }
            tr.vN++
        } else if (gap > 3) {
            tr.vx = 0.0; tr.vy = 0.0; tr.vN = 0
        }
        System.arraycopy(rd.corners, 0, tr.q, 0, 8)
        tr.c[0] = cc[0]; tr.c[1] = cc[1]
        tr.side = quadSide(tr.q)
        tr.hamming = rd.hamming
        tr.hits++; tr.miss = 0; tr.lastHit = frame
        tr.src = src
        tr.rms = sc.rms
    }

    private fun restore(g: TagGhost, rd: TagRead, src: String) {
        val tr = TagTrack(g.tid, g.id)
        tr.born = frame
        tr.c[0] = g.cx; tr.c[1] = g.cy
        tr.lastHit = g.frame
        tr.hits = s.confirmHits - 1
        hit(tr, rd, src)
        tracks.add(tr)
        ghosts.remove(g)
    }

    private fun ghostsStep(img: Gray) {
        for (g in ArrayList(ghosts)) {
            if (tracks.any { it.id == g.id }) { ghosts.remove(g); continue }
            val age = frame - g.frame
            if (age > s.ghostFrames) {
                if (g.id !in fleet) { ghosts.remove(g); continue }
                if (frame % 4 != 0) continue
            }
            val half = min(0.8 * g.side + 8.0 + maxStep(g.side) * age, s.ghostMaxSides * g.side + 8.0)
            val rd = findIn(img, g.cx, g.cy, half, g.side, g.id) ?: continue
            restore(g, rd, "ghost"); nGhost++
        }
    }

    private fun missingFleet(): List<Int> = fleet.filter { id -> tracks.none { it.id == id && it.hits >= s.confirmHits && it.lastHit == frame } }

    private fun idle(): Boolean {
        val now = tracks.count { it.hits >= s.confirmHits && it.lastHit == frame }
        return when {
            fleet.isNotEmpty() -> missingFleet().isEmpty()
            s.expect > 0 -> now >= s.expect
            else -> quiet >= s.quietSweeps * max(1, s.stripes)
        }
    }

    private fun search(img: Gray) {
        val n = max(1, s.stripes)
        val nConf = tracks.count { it.hits >= s.confirmHits && it.lastHit == frame }
        if (nConf < nSeen) quiet = 0
        nSeen = nConf
        if (idle()) {
            if (fleet.isNotEmpty() || frame % s.idleSearchEvery != 0) return
        }
        nSearch++
        quiet++
        if (fleet.isNotEmpty() && nSearch % 2 == 0) {
            val lost = missingFleet().filter { id -> ghosts.any { it.id == id } }.toSet()
            if (lost.isNotEmpty()) { border(img, lost); return }
        }
        nRot++
        val k = nRot % n
        val sh = ceil(H.toDouble() / n).toInt()
        val ov = (1.5 * sideMax).toInt()
        val y0 = max(0, k * sh - ov / 2); val y1 = min(H, (k + 1) * sh + ov / 2)
        quads.clear()
        finder.find(img, 0, y0, W, y1, searchStep, searchTile, 0.8 * sideMin, 1.2 * sideMax, quads)
        adopt(img, quads, searchStep, "search")
    }

    private fun border(img: Gray, lost: Set<Int>) {
        val gs = ghosts.filter { it.id in lost }
        val lo = (gs.minOf { it.side } * 0.6).coerceAtLeast(0.8 * sideMin)
        val hi = (gs.maxOf { it.side } * 1.6).coerceAtMost(1.2 * sideMax)
        val d = min(2.5 * gs.maxOf { it.side } + 8.0, H / 2.0).toInt()
        val bands = arrayOf(intArrayOf(0, 0, W, d), intArrayOf(0, H - d, W, H), intArrayOf(0, d, d, H - d), intArrayOf(W - d, d, W, H - d))
        for (b in bands) {
            if (b[2] <= b[0] || b[3] <= b[1]) continue
            quads.clear()
            finder.find(img, b[0], b[1], b[2], b[3], searchStep, searchTile, lo, hi, quads)
            adopt(img, quads, searchStep, "border", only = lost)
        }
    }

    private fun adopt(img: Gray, qs: List<DoubleArray>, step: Int, src: String, only: Set<Int>? = null) {
        for (q in ArrayList(qs)) {
            quadCentre(q, cc)
            if (tracks.any { it.lastHit == frame && inside(it, cc[0], cc[1]) }) continue
            val rd = settle(img, q, step) ?: continue
            if (fleet.isNotEmpty() && rd.id !in fleet) continue
            if (only != null && rd.id !in only) continue
            val old = tracks.firstOrNull { it.id == rd.id }
            if (old != null) {
                if (old.lastHit == frame) continue
                hit(old, rd, src)
                nFound++
                continue
            }
            val g = ghosts.firstOrNull { it.id == rd.id }
            if (g != null) {
                restore(g, rd, src)
                if (src == "border") nBorder++ else nGhost++
                continue
            }
            quadCentre(rd.corners, cc)
            val gate = plausible
            if (gate != null && !gate(cc[0], cc[1], quadSide(rd.corners) / 2)) continue
            val tr = TagTrack(nextTid++, rd.id)
            tr.born = frame; tr.lastHit = frame
            hit(tr, rd, src)
            tracks.add(tr)
            quiet = 0
            nFound++
        }
    }

    private fun inside(t: TagTrack, x: Double, y: Double): Boolean = hypot(x - t.c[0], y - t.c[1]) < 0.8 * t.side

    fun tagConf(t: TagTrack) = 1.0 - 0.05 * t.hamming
}
