package com.corona.shapecam

import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin

class LevelTest {
    private val up = Upright(90, 1920, 1440)

    private fun mul(a: DoubleArray, b: DoubleArray) = DoubleArray(9) { k -> (0..2).sumOf { a[3 * (k / 3) + it] * b[3 * it + k % 3] } }
    private fun tr(a: DoubleArray) = DoubleArray(9) { k -> a[3 * (k % 3) + k / 3] }
    private fun apply(a: DoubleArray, v: DoubleArray) = DoubleArray(3) { i -> (0..2).sumOf { a[3 * i + it] * v[it] } }
    private fun rx(t: Double) = doubleArrayOf(1.0, 0.0, 0.0, 0.0, cos(t), -sin(t), 0.0, sin(t), cos(t))
    private fun ry(t: Double) = doubleArrayOf(cos(t), 0.0, sin(t), 0.0, 1.0, 0.0, -sin(t), 0.0, cos(t))
    private fun rz(t: Double) = doubleArrayOf(cos(t), -sin(t), 0.0, sin(t), cos(t), 0.0, 0.0, 0.0, 1.0)
    private fun rad(d: Double) = Math.toRadians(d)

    private fun phone(q: DoubleArray): Pair<DoubleArray, DoubleArray> {
        val wd = tr(q)
        val accel = apply(wd, doubleArrayOf(0.0, 0.0, 9.81))
        return accel to mul(up.downRwc(), wd)
    }

    private fun reproject(rTrue: DoubleArray, rEst: DoubleArray, h: Double, pts: List<DoubleArray>) = pts.map { p ->
        val c = apply(rTrue, doubleArrayOf(p[0], p[1], -h))
        val w = apply(tr(rEst), c)
        val s = -h / w[2]
        doubleArrayOf(s * w[0], s * w[1])
    }

    private val floor = listOf(doubleArrayOf(0.0, 0.0), doubleArrayOf(1.5, 0.0), doubleArrayOf(0.0, 1.0),
        doubleArrayOf(-1.4, -1.0), doubleArrayOf(1.2, 1.1))

    @Test fun levelPhoneIsStraightDown() {
        assertArrayEquals(up.downRwc(), levelRwc(up, doubleArrayOf(0.0, 0.0, 9.81))!!, 1e-12)
        assertEquals(0.0, tiltDeg(doubleArrayOf(0.0, 0.0, 9.81)), 1e-9)
    }

    @Test fun resultIsARotation() {
        val (a, _) = phone(mul(rx(rad(4.0)), ry(rad(-3.0))))
        val r = levelRwc(up, a)!!
        assertArrayEquals(doubleArrayOf(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0), mul(r, tr(r)), 1e-12)
        val det = r[0] * (r[4] * r[8] - r[5] * r[7]) - r[1] * (r[3] * r[8] - r[5] * r[6]) + r[2] * (r[3] * r[7] - r[4] * r[6])
        assertEquals(1.0, det, 1e-12)
    }

    @Test fun tiltIsCorrected() {
        val h = 2.0
        for ((a, b, yaw) in listOf(Triple(2.0, 0.0, 0.0), Triple(0.0, -3.0, 0.0), Triple(1.5, 2.5, 20.0), Triple(-5.0, 4.0, -70.0))) {
            val (accel, rTrue) = phone(mul(rz(rad(yaw)), mul(rx(rad(a)), ry(rad(b)))))
            assertEquals(hypot(a, b), tiltDeg(accel), 0.05)
            val est = reproject(rTrue, levelRwc(up, accel)!!, h, floor)
            val naive = reproject(rTrue, up.downRwc(), h, floor)
            var worstEst = 0.0; var worstNaive = 0.0
            for (i in floor.indices) for (j in i + 1 until floor.size) {
                val d = hypot(floor[i][0] - floor[j][0], floor[i][1] - floor[j][1])
                worstEst = maxOf(worstEst, Math.abs(hypot(est[i][0] - est[j][0], est[i][1] - est[j][1]) - d))
                worstNaive = maxOf(worstNaive, Math.abs(hypot(naive[i][0] - naive[j][0], naive[i][1] - naive[j][1]) - d))
            }
            assertTrue("tilt $a,$b: gravity error $worstEst m", worstEst < 1e-9)
            assertTrue("tilt $a,$b: straight-down error only $worstNaive m", worstNaive > 0.005)
            val o = reproject(rTrue, levelRwc(up, accel)!!, h, listOf(doubleArrayOf(0.0, 0.0)))[0]
            assertEquals(0.0, hypot(o[0], o[1]), 1e-9)
        }
    }

    @Test fun unusableReadings() {
        assertNull(levelRwc(up, doubleArrayOf(0.0, 0.0, 0.0)))
        assertNull(levelRwc(up, doubleArrayOf(9.81, 0.0, 0.0)))
    }
}
