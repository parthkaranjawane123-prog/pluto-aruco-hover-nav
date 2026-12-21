package com.corona.shapecam

import com.corona.shapecam.vision.Locator
import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Test
import kotlin.random.Random

class PoseParityTest {
    private val w = 1920; private val h = 1440
    private val up = Upright(90, w, h)
    private val rM = 0.038

    private fun check(v20: Locator, now: Locator, label: String) {
        val rnd = Random(7)
        val g20 = v20.heightGate(rM); val gNow = now.heightGate(rM)
        repeat(2000) {
            val cx = rnd.nextDouble(0.0, w - 1.0); val cy = rnd.nextDouble(0.0, h - 1.0)
            val r = rnd.nextDouble(6.0, 40.0)
            val dot = doubleArrayOf(cx + 1.3 * r * Math.cos(it * 0.1), cy + 1.3 * r * Math.sin(it * 0.1))
            val a = v20.locate(cx, cy, r, rM, dot); val b = now.locate(cx, cy, r, rM, dot)
            assertEquals("$label x", a.xyz[1], b.xyz[0], 1e-9)
            assertEquals("$label y", -a.xyz[0], b.xyz[1], 1e-9)
            assertEquals("$label z", a.xyz[2], b.xyz[2], 1e-9)
            val dYaw = Math.IEEEremainder(b.yaw!! - (a.yaw!! - Math.PI / 2), 2 * Math.PI)
            assertEquals("$label yaw", 0.0, dYaw, 1e-9)
            assertEquals("$label gate", g20(cx, cy, r), gNow(cx, cy, r))
        }
    }

    @Test fun pinholeMatchesV20() {
        check(Locator.pinhole(w, h, 70.0, 3.0), Locator.pinhole(w, h, 70.0, 3.0, up.downRwc()), "pinhole")
    }

    @Test fun phoneLensMatchesV20() {
        val j = JSONObject("""{"K": [[1409.1, 0, 964.0], [0, 1409.1, 724.0], [0, 0, 1]], "D": [0, 0, 0, 0, 0], "model": "standard"}""")
        check(Locator.fromJson(j, 2.5, w, h), Locator.fromJson(j, 2.5, w, h, down = up.downRwc()), "factory lens")
    }

    @Test fun replayStillUsesV20Axes() {
        val a = Locator.pinhole(w, h, 70.0, 3.0).locate(1500.0, 300.0, 15.0, rM)
        val b = Locator.pinhole(w, h, 70.0, 3.0, Locator.DOWN).locate(1500.0, 300.0, 15.0, rM)
        for (i in 0..2) assertEquals(a.xyz[i], b.xyz[i], 0.0)
        assert(a.xyz[0] > 0 && a.xyz[1] > 0) { "pixel right of and above the centre is +x, +y on the sensor axes" }
    }
}
