package com.corona.shapecam.tag

import com.corona.shapecam.vision.Gray
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.tan
import kotlin.random.Random

class TagTrackingTest {
    private val w = 1920; private val h = 1080
    private val camH = 2.7
    private val f = (w / 2.0) / tan(Math.toRadians(73.0 / 2))
    private val fam = TagFamily.TAG36H11
    private val sideM = 0.06
    private val pipe = TagPipelineTest()
    private val render = TagPipelineTest::class.java.getDeclaredMethod("render", List::class.java, TagFamily::class.java,
        Double::class.java, Random::class.java, Double::class.java, Boolean::class.java).also { it.isAccessible = true }

    private fun frame(tags: List<TagPipelineTest.Tag>, rnd: Random) =
        Gray(render.invoke(pipe, tags, fam, sideM, rnd, 3.0, false) as ByteArray, 0, w, w, h)

    private fun inView(t: TagPipelineTest.Tag): Boolean {
        val d = camH - t.z
        val half = (sideM / 2 + sideM / fam.cells * 1.2) * 1.42
        val u0 = f * (t.x - half) / d + (w - 1) / 2.0; val u1 = f * (t.x + half) / d + (w - 1) / 2.0
        val v0 = f * -(t.y + half) / d + (h - 1) / 2.0; val v1 = f * -(t.y - half) / d + (h - 1) / 2.0
        return u0 > 2 && u1 < w - 3 && v0 > 2 && v1 < h - 3
    }

    private fun tracker(fleet: Set<Int> = emptySet()) =
        TagTracker(w, h, f, TagSettings(tagMm = sideM * 1000, minDistM = 0.8, maxDistM = camH + 0.2, fleet = fleet).forFps(30.0))

    @Test fun fastTagFoundBySearchIsFollowed() {
        val t = TagPipelineTest.Tag(17, -0.7, 0.1, 1.0, 0.6)
        val tt = tracker()
        val rnd = Random(3)
        var first = -1; var n = 0; var seen = 0
        for (k in 0 until 45) {
            val out = tt.step(frame(listOf(t), rnd))
            val hit = out.any { it.id == 17 }
            if (hit && first < 0) first = k
            if (first >= 0 && inView(t)) { n++; if (hit) seen++ }
            t.x += 1.2 / 30
        }
        println("fast tag: first published frame $first, then $seen of $n frames; edge ${tt.nEdge} roi ${tt.nRoi} search finds ${tt.nFound}")
        assertTrue("found at frame $first", first in 0..5)
        assertTrue("followed $seen / $n", seen >= n - 1)
        assertTrue("followed by its edges, not re-found by the search (${tt.nFound} finds)", tt.nFound <= 2)
    }

    @Test fun fleetTagBackAtEdgeIsPublishedAtOnce() {
        val t = TagPipelineTest.Tag(42, 0.3, -0.05, 1.0, 2.0)
        val tt = tracker(fleet = setOf(42))
        val rnd = Random(5)
        var vx = 0.8
        var wasIn = true; var backAt = -1
        val delays = ArrayList<Int>()
        var leftView = false
        for (k in 0 until 120) {
            val out = tt.step(frame(listOf(t), rnd))
            val hit = out.any { it.id == 42 }
            val inv = inView(t)
            if (!inv) leftView = true
            if (inv && !wasIn) backAt = k
            if (hit && backAt >= 0) { delays.add(k - backAt); backAt = -1 }
            wasIn = inv
            t.x += vx / 30
            if (t.x > 1.35) vx = -0.8
        }
        println("fleet tag back in view: published after ${delays} frames; ghosts found ${tt.nGhost}, border ${tt.nBorder}")
        assertTrue("it left the frame", leftView)
        assertTrue("came back and was published", delays.isNotEmpty())
        assertTrue("published within 3 frames of being back: $delays", delays.all { it <= 3 })
        assertTrue(tt.nGhost + tt.nBorder >= 1)
    }
}
