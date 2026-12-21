package com.corona.shapecam

class Upright(rotation: Int, val w: Int, val h: Int) {
    val rot = ((rotation % 360) + 360) % 360 / 90 * 90
    val uw = if (rot % 180 == 0) w else h
    val uh = if (rot % 180 == 0) h else w

    fun map(x: Double, y: Double): DoubleArray = when (rot) {
        90 -> doubleArrayOf(h - 1 - y, x)
        180 -> doubleArrayOf(w - 1 - x, h - 1 - y)
        270 -> doubleArrayOf(y, w - 1 - x)
        else -> doubleArrayOf(x, y)
    }

    fun index(x: Int, y: Int): Int = when (rot) {
        90 -> x * uw + (h - 1 - y)
        180 -> (h - 1 - y) * uw + (w - 1 - x)
        270 -> (w - 1 - x) * uw + y
        else -> y * uw + x
    }

    fun downRwc(): DoubleArray {
        val (ex, ey) = when (rot) {
            90 -> doubleArrayOf(0.0, -1.0) to doubleArrayOf(1.0, 0.0)
            180 -> doubleArrayOf(-1.0, 0.0) to doubleArrayOf(0.0, -1.0)
            270 -> doubleArrayOf(0.0, 1.0) to doubleArrayOf(-1.0, 0.0)
            else -> doubleArrayOf(1.0, 0.0) to doubleArrayOf(0.0, 1.0)
        }
        return doubleArrayOf(
            ex[0], -ey[0], 0.0,
            ex[1], -ey[1], 0.0,
            0.0, 0.0, -1.0,
        )
    }
}

fun levelRwc(up: Upright, accel: DoubleArray): DoubleArray? {
    val n = Math.sqrt(accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2])
    if (n < 1e-6) return null
    val z = DoubleArray(3) { accel[it] / n }
    val dx = z[0]
    val x = doubleArrayOf(1 - dx * z[0], -dx * z[1], -dx * z[2])
    val xn = Math.sqrt(x[0] * x[0] + x[1] * x[1] + x[2] * x[2])
    if (xn < 0.5) return null
    for (i in 0..2) x[i] /= xn
    val y = doubleArrayOf(z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0])
    val m = up.downRwc()
    val wd = doubleArrayOf(x[0], y[0], z[0], x[1], y[1], z[1], x[2], y[2], z[2])
    return DoubleArray(9) { k -> val i = k / 3; val j = k % 3; (0..2).sumOf { m[3 * i + it] * wd[3 * it + j] } }
}

fun tiltDeg(accel: DoubleArray): Double {
    val n = Math.sqrt(accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2])
    return if (n < 1e-6) Double.NaN else Math.toDegrees(Math.acos((accel[2] / n).coerceIn(-1.0, 1.0)))
}
