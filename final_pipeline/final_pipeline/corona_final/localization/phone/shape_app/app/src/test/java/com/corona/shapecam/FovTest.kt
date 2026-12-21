package com.corona.shapecam

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class FovTest {
    @Test fun wholeSensorAt4by3() {
        val f = fovDeg(2780.0, 2780.0, 4096.0, 3072.0, 1920, 1440)
        assertEquals(72.7, f[0], 0.1); assertEquals(57.8, f[1], 0.1)
    }

    @Test fun sixteenByNineCutsTopAndBottom() {
        val f = fovDeg(2780.0, 2780.0, 4096.0, 3072.0, 1920, 1080)
        assertEquals(72.7, f[0], 0.1); assertEquals(45.0, f[1], 0.1)
    }

    @Test fun ultrawideCoversMore() {
        val m = fovDeg(3006.25, 3006.25, 4096.0, 3072.0, 1920, 1440)
        val u = fovDeg(1464.29, 1464.29, 3264.0, 2448.0, 1920, 1440)
        val main = CamChoice("0", true, 1920, 1440, m[0], m[1])
        val uw = CamChoice("2", false, 1920, 1440, u[0], u[1])
        assertEquals(68.5, main.hfovDeg, 0.1); assertEquals(96.2, uw.hfovDeg, 0.1); assertEquals(79.8, uw.vfovDeg, 0.1)
        assertTrue(uw.area > 2 * main.area)
    }
}
