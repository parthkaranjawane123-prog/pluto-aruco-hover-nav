package com.corona.shapecam

import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Test

class UprightTest {
    private val w = 8; private val h = 6

    @Test fun sizes() {
        assertEquals(6, Upright(90, w, h).uw); assertEquals(8, Upright(90, w, h).uh)
        assertEquals(8, Upright(180, w, h).uw); assertEquals(6, Upright(180, w, h).uh)
        assertEquals(6, Upright(-90, w, h).uw)
    }

    @Test fun ninetyTurnsClockwise() {
        val u = Upright(90, w, h)
        assertArrayEquals(doubleArrayOf(5.0, 0.0), u.map(0.0, 0.0), 0.0)
        assertArrayEquals(doubleArrayOf(5.0, 7.0), u.map(7.0, 0.0), 0.0)
        assertArrayEquals(doubleArrayOf(0.0, 0.0), u.map(0.0, 5.0), 0.0)
    }

    @Test fun indexMatchesMapAndIsAPermutation() {
        for (r in listOf(0, 90, 180, 270)) {
            val u = Upright(r, w, h)
            val seen = BooleanArray(w * h)
            for (y in 0 until h) for (x in 0 until w) {
                val p = u.map(x.toDouble(), y.toDouble())
                val i = u.index(x, y)
                assertEquals("rot $r", p[1].toInt() * u.uw + p[0].toInt(), i)
                seen[i] = true
            }
            assert(seen.all { it }) { "rot $r is not a permutation" }
        }
    }

    @Test fun worldAxesFollowTheUprightPicture() {
        for (r in listOf(0, 90, 180, 270)) {
            val u = Upright(r, w, h)
            val R = u.downRwc()
            fun sensorStepFor(dux: Double, duy: Double): DoubleArray {
                for ((dx, dy) in listOf(1.0 to 0.0, -1.0 to 0.0, 0.0 to 1.0, 0.0 to -1.0)) {
                    val a = u.map(3.0, 2.0); val b = u.map(3.0 + dx, 2.0 + dy)
                    if (b[0] - a[0] == dux && b[1] - a[1] == duy) return doubleArrayOf(dx, dy, 0.0)
                }
                error("no step")
            }
            fun toWorld(v: DoubleArray) = DoubleArray(3) { i -> R[i] * v[0] + R[3 + i] * v[1] + R[6 + i] * v[2] }
            assertArrayEquals("rot $r right", doubleArrayOf(1.0, 0.0, 0.0), toWorld(sensorStepFor(1.0, 0.0)), 1e-12)
            assertArrayEquals("rot $r up", doubleArrayOf(0.0, 1.0, 0.0), toWorld(sensorStepFor(0.0, -1.0)), 1e-12)
            assertArrayEquals("rot $r optical axis is down", doubleArrayOf(0.0, 0.0, -1.0), toWorld(doubleArrayOf(0.0, 0.0, 1.0)), 1e-12)
        }
    }

    @Test fun rotationZeroIsTheOldDefault() {
        assertArrayEquals(doubleArrayOf(1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, -1.0), Upright(0, w, h).downRwc(), 0.0)
    }
}
