package com.corona.shapecam.tag

import com.corona.shapecam.vision.Gray
import org.junit.Test
import kotlin.math.tan
import kotlin.random.Random

class TagTimingTest {
    @Test fun timing() {
        val t = TagPipelineTest()
        val m = TagPipelineTest::class.java.getDeclaredMethod("render", List::class.java, TagFamily::class.java, Double::class.java, Random::class.java, Double::class.java, Boolean::class.java)
        m.isAccessible = true
        val fam = TagFamily.TAG36H11
        val w = 1920; val h = 1080; val f = (w / 2.0) / tan(Math.toRadians(73.0 / 2))
        val scene = TagPipelineTest::class.java.getDeclaredMethod("scene", Int::class.java, Int::class.java, Boolean::class.java, TagFamily::class.java)
        scene.isAccessible = true
        @Suppress("UNCHECKED_CAST") val tags = scene.invoke(t, 8, 1, false, fam) as List<TagPipelineTest.Tag>
        val buf = m.invoke(t, tags, fam, 0.06, Random(1), 3.0, true) as ByteArray
        val img = Gray(buf, 0, w, w, h)
        val qf = QuadFinder(); val qs = ArrayList<DoubleArray>()
        for (rep in 0 until 3) {
            val t0 = System.nanoTime(); var n = 0
            repeat(50) { qs.clear(); qf.find(img, 0, 0, w, 300, 2, 4, 21.0, 117.0, qs); n += qs.size }
            println("finder stripe 1920x300 step 2: %.3f ms/call, %d quads".format((System.nanoTime() - t0) / 1e6 / 50, n / 50))
        }
        val tt = TagTracker(w, h, f, TagSettings(tagMm = 60.0, minDistM = 0.8, maxDistM = 2.9, fleet = tags.map { it.id }.toSet()))
        repeat(20) { tt.step(img) }
        val t0 = System.nanoTime()
        repeat(200) { tt.step(img) }
        println("tracker, 8 tags followed, fleet idle: %.3f ms/frame (follow %.3f)".format((System.nanoTime() - t0) / 1e6 / 200, tt.msTrack))
    }
}
