package com.corona.shapecam.tag

import com.corona.shapecam.vision.Gray
import com.corona.shapecam.vision.Locator
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.floor
import kotlin.math.hypot
import kotlin.math.sin
import kotlin.math.tan
import kotlin.random.Random

class TagPipelineTest {
    private val w = 1920; private val h = 1080
    private val camH = 2.7
    private val hfov = 73.0
    private val f = (w / 2.0) / tan(Math.toRadians(hfov / 2))
    private val loc = Locator.pinhole(w, h, hfov, camH)

    class Tag(val id: Int, var x: Double, var y: Double, var z: Double, var yaw: Double, var vx: Double = 0.0,
              var vy: Double = 0.0, val wz: Double = 0.0) {
        val hx = x; val hy = y
    }

    private fun project(x: Double, y: Double, z: Double): DoubleArray {
        val d = camH - z
        return doubleArrayOf(f * x / d + (w - 1) / 2.0, f * -y / d + (h - 1) / 2.0)
    }

    private fun render(tags: List<Tag>, fam: TagFamily, sideM: Double, rnd: Random, noise: Double = 3.0,
                       clutter: Boolean = false): ByteArray {
        val img = DoubleArray(w * h) { 110.0 }
        if (clutter) {
            val cr = Random(5)
            repeat(40) {
                val cx = cr.nextInt(60, w - 60); val cy = cr.nextInt(60, h - 60); val s = cr.nextInt(8, 50)
                val white = cr.nextBoolean()
                for (yy in cy - s - 6 until cy + s + 6) for (xx in cx - s - 6 until cx + s + 6)
                    if (white) img[yy * w + xx] = 220.0
                for (yy in cy - s / 2 until cy + s / 2) for (xx in cx - s until cx + s) img[yy * w + xx] = 30.0
            }
        }
        val cells = fam.cells
        val cellM = sideM / cells
        for (t in tags) {
            val code = fam.codes[t.id]
            val fx = cos(t.yaw); val fy = sin(t.yaw)
            val rx = fy; val ry = -fx
            val card = sideM / 2 + cellM * 1.2
            val body = card + 0.03
            var u0 = Double.MAX_VALUE; var u1 = -Double.MAX_VALUE; var v0 = Double.MAX_VALUE; var v1 = -Double.MAX_VALUE
            for (sa in intArrayOf(-1, 1)) for (sb in intArrayOf(-1, 1)) {
                val p = project(t.x + sa * body * rx + sb * body * fx, t.y + sa * body * ry + sb * body * fy, t.z)
                u0 = minOf(u0, p[0]); u1 = maxOf(u1, p[0]); v0 = minOf(v0, p[1]); v1 = maxOf(v1, p[1])
            }
            val d = camH - t.z
            for (py in maxOf(0, floor(v0).toInt())..minOf(h - 1, v1.toInt() + 1))
                for (px in maxOf(0, floor(u0).toInt())..minOf(w - 1, u1.toInt() + 1)) {
                    var sum = 0.0; var inside = 0
                    for (sy in 0 until 4) for (sx in 0 until 4) {
                        val u = px - 0.5 + (sx + 0.5) / 4; val v = py - 0.5 + (sy + 0.5) / 4
                        val wx = (u - (w - 1) / 2.0) / f * d; val wy = -(v - (h - 1) / 2.0) / f * d
                        val ax = wx - t.x; val ay = wy - t.y
                        val a = ax * rx + ay * ry; val b = ax * fx + ay * fy
                        if (abs(a) > body || abs(b) > body) { sum += img[py * w + px]; continue }
                        inside++
                        sum += if (abs(a) > card || abs(b) > card) 45.0
                        else if (abs(a) >= sideM / 2 || abs(b) >= sideM / 2) 220.0
                        else {
                            val col = floor((a + sideM / 2) / cellM).toInt().coerceIn(0, cells - 1)
                            val row = floor((sideM / 2 - b) / cellM).toInt().coerceIn(0, cells - 1)
                            if (row == 0 || col == 0 || row == cells - 1 || col == cells - 1) 30.0
                            else {
                                val k = (row - 1) * fam.d + (col - 1)
                                if ((code ushr (fam.d * fam.d - 1 - k)) and 1L == 1L) 30.0 else 220.0
                            }
                        }
                    }
                    if (inside > 0) img[py * w + px] = sum / 16
                }
        }
        val out = ByteArray(w * h)
        for (i in out.indices) {
            val v = img[i] + noise * rnd.nextDouble(-1.7, 1.7)
            out[i] = v.coerceIn(0.0, 255.0).toInt().toByte()
        }
        return out
    }

    private fun angErr(a: Double, b: Double) = abs(Math.IEEEremainder(a - b, 2 * PI))

    private class Result(var n: Int = 0, var found: Int = 0, var wrongId: Int = 0, val pos: ArrayList<Double> = ArrayList(),
                         val yaw: ArrayList<Double> = ArrayList(), var extra: Int = 0, var hidden: Int = 0)

    private fun run(tags: List<Tag>, fam: TagFamily, sideM: Double, frames: Int, fps: Double, warm: Int = 3,
                    clutter: Boolean = false, stripes: Int = 4): Pair<Result, DoubleArray> {
        val s = TagSettings(family = fam.name, tagMm = sideM * 1000, minDistM = 0.8, maxDistM = camH + 0.2, stripes = stripes).forFps(fps)
        val tt = TagTracker(w, h, f, s)
        val rnd = Random(11)
        val res = Result()
        val ms = ArrayList<Double>()
        for (k in 0 until frames) {
            val buf = render(tags, fam, sideM, rnd, clutter = clutter)
            val t0 = System.nanoTime()
            val out = tt.step(Gray(buf, 0, w, w, h))
            val ents = tagEntries(tt, loc, out, sideM)
            ms.add((System.nanoTime() - t0) / 1e6)
            if (k >= warm) {
                fun pxOf(t: Tag) = project(t.x, t.y, t.z)
                fun rOf(t: Tag) = f * (sideM / 2 + sideM / fam.cells * 1.2 + 0.03) * 1.42 / (camH - t.z)
                val hidden = tags.filter { a -> tags.any { b -> b !== a && hypot(pxOf(a)[0] - pxOf(b)[0], pxOf(a)[1] - pxOf(b)[1]) < rOf(a) + rOf(b) } }
                res.hidden += hidden.size
                for (t in tags) {
                    if (t in hidden) continue
                    res.n++
                    var hit = false
                    for (i in 0 until ents.length()) {
                        val e = ents.getJSONObject(i)
                        val xyz = e.getJSONArray("xyz")
                        val dp = hypot(xyz.getDouble(0) - t.x, xyz.getDouble(1) - t.y)
                        if (dp > 0.05) continue
                        hit = true
                        if (e.getInt("tag") != t.id) { res.wrongId++; continue }
                        res.found++
                        res.pos.add(Math.sqrt(dp * dp + (xyz.getDouble(2) - t.z).let { it * it }))
                        res.yaw.add(Math.toDegrees(angErr(e.getDouble("yaw"), t.yaw)))
                    }
                    if (!hit) Unit
                }
                for (i in 0 until ents.length()) {
                    val xyz = ents.getJSONObject(i).getJSONArray("xyz")
                    if (tags.none { hypot(xyz.getDouble(0) - it.x, xyz.getDouble(1) - it.y) < 0.05 }) res.extra++
                }
            }
            for (t in tags) {
                t.x += t.vx / fps; t.y += t.vy / fps; t.yaw += t.wz / fps
                val d = camH - t.z
                val xl = 0.85 * (w / 2.0) / f * d; val yl = 0.8 * (h / 2.0) / f * d
                if (abs(t.x) > xl) { t.vx = -t.vx; t.x = Math.copySign(xl, t.x) }
                if (abs(t.y) > yl) { t.vy = -t.vy; t.y = Math.copySign(yl, t.y) }
                if (abs(t.x - t.hx) > 0.15) { t.vx = -t.vx; t.x = t.hx + Math.copySign(0.15, t.x - t.hx) }
                if (abs(t.y - t.hy) > 0.08) { t.vy = -t.vy; t.y = t.hy + Math.copySign(0.08, t.y - t.hy) }
            }
        }
        println("  edge ${tt.nEdge} roi ${tt.nRoi} miss ${tt.nMiss} search finds ${tt.nFound} tracks ${tt.tracks.size}")
        return res to ms.drop(warm).toDoubleArray()
    }

    private fun pct(a: List<Double>, p: Double): Double { val s = a.sorted(); return if (s.isEmpty()) Double.NaN else s[minOf(s.size - 1, (p * s.size).toInt())] }

    private fun report(label: String, r: Result, ms: DoubleArray) {
        val sm = ms.sorted()
        println("%-34s found %5.1f%% (%d hidden not counted)  wrong ID %d  extra %d  pos med %.1f mm p95 %.1f  yaw med %.2f p95 %.2f deg  ms med %.2f p95 %.2f max %.2f".format(
            label, 100.0 * r.found / r.n, r.hidden, r.wrongId, r.extra, 1000 * pct(r.pos, 0.5), 1000 * pct(r.pos, 0.95),
            pct(r.yaw, 0.5), pct(r.yaw, 0.95), sm[sm.size / 2], sm[(sm.size * 95) / 100], sm.last()))
    }

    @Test fun rotationsDecode() {
        for (fam in TagFamily.ALL) for (id in listOf(0, 1, fam.codes.size / 2, fam.codes.size - 1)) {
            var c = fam.codes[id]
            for (r in 0 until 4) {
                val m = fam.decode(c)!!
                assertEquals("${fam.name} $id rot $r", id, m.id); assertEquals(r, m.rot); assertEquals(0, m.hamming)
                c = fam.rot90(c)
            }
        }
        val fam = TagFamily.TAG36H11
        val m = fam.decode(fam.codes[42] xor 0b101L)!!
        assertEquals(42, m.id); assertEquals(2, m.hamming)
    }

    private fun scene(n: Int, seed: Int, moving: Boolean, fam: TagFamily): List<Tag> {
        val r = Random(seed)
        val ids = (0 until fam.codes.size).shuffled(r).take(n)
        return List(n) { i ->
            val x = -0.6 + 1.2 * (i % 4) / 3 + r.nextDouble(-0.05, 0.05)
            val y = if (i < 4) 0.25 else -0.25
            Tag(ids[i], x, y + r.nextDouble(-0.05, 0.05), r.nextDouble(0.0, 1.5), r.nextDouble(-PI, PI),
                if (moving) r.nextDouble(-0.8, 0.8) else 0.0, if (moving) r.nextDouble(-0.4, 0.4) else 0.0,
                if (moving) r.nextDouble(-1.5, 1.5) else 0.0)
        }
    }

    @Test fun staticTags() {
        val fam = TagFamily.TAG36H11
        val (r, ms) = run(scene(8, 1, false, fam), fam, 0.06, 40, 30.0, warm = 8)
        report("36h11 60 mm, 8 static", r, ms)
        assertTrue("found ${r.found}/${r.n}", r.found >= 0.99 * r.n)
        assertEquals(0, r.wrongId); assertEquals(0, r.extra)
        assertTrue("pos p95 ${pct(r.pos, 0.95)}", pct(r.pos, 0.95) < 0.01)
        assertTrue("yaw p95 ${pct(r.yaw, 0.95)}", pct(r.yaw, 0.95) < 0.5)
    }

    @Test fun movingTags() {
        val fam = TagFamily.TAG36H11
        val (r, ms) = run(scene(8, 2, true, fam), fam, 0.06, 120, 60.0, warm = 10)
        report("36h11 60 mm, 8 moving, 60 fps", r, ms)
        assertTrue("found ${r.found}/${r.n}", r.found >= 0.97 * r.n)
        assertEquals(0, r.wrongId); assertEquals(0, r.extra)
        assertTrue("yaw p95 ${pct(r.yaw, 0.95)}", pct(r.yaw, 0.95) < 1.0)
    }

    @Test fun clutterGivesNothing() {
        val fam = TagFamily.TAG36H11
        val (r, ms) = run(scene(4, 3, false, fam), fam, 0.06, 40, 30.0, warm = 8, clutter = true)
        report("36h11, 4 static + clutter", r, ms)
        assertEquals(0, r.extra); assertEquals(0, r.wrongId)
        assertTrue("found ${r.found}/${r.n}", r.found >= 0.99 * r.n)
    }

    @Test fun otherFamilies() {
        for (fam in listOf(TagFamily.TAG25H9, TagFamily.TAG16H5)) {
            val (r, ms) = run(scene(6, 4, true, fam), fam, 0.06, 90, 60.0, warm = 10)
            report("${fam.name} 60 mm, 6 moving", r, ms)
            assertTrue("${fam.name} found ${r.found}/${r.n}", r.found >= 0.97 * r.n)
            assertEquals(0, r.wrongId)
        }
    }
}
