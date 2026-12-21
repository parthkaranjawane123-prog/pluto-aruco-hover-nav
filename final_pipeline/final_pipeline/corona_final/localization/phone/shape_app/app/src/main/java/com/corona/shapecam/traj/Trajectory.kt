package com.corona.shapecam.traj

import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.ceil
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.sin
import kotlin.math.sqrt

enum class Formation { LINE, CIRCLE }

data class TrajParams(
    val formation: Formation = Formation.LINE,
    val cx: Double = 0.0,
    val cy: Double = 0.0,
    val height: Double = 1.0,
    val headingDeg: Double = 0.0,
    val spacing: Double = 0.7,
    val phaseStepDeg: Double? = null,
    val radius: Double = 0.5,
    val startAngleDeg: Double = 0.0,
    val crests: Int = 1,
    val amplitude: Double = 0.15,
    val freqHz: Double = 0.2,
    val cycles: Double = 2.0,
    val rampCycles: Double = 0.5,
    val holdS: Double = 1.0,
    val yawDeg: Double = 0.0,
)

object Limits {
    const val MAX_VERT_SPEED = 0.3
    const val MAX_HORIZ_SPEED = 0.5
    const val MAX_HORIZ_ACC = 0.8
    const val ASSEMBLE_SPEED = 0.3
    const val ASSEMBLE_ACC = 0.4
    const val ASSEMBLE_MIN_S = 4.0
    const val FORMATION_SPACING = 0.7
    const val SEP_HARD = 0.5
    const val MIN_Z = 0.4
}

fun radiusForChord(d: Double, n: Int) = if (n > 1) d / (2 * sin(PI / n)) else 0.0

fun defaultsFor(n: Int, keep: TrajParams = TrajParams()): TrajParams = keep.copy(
    height = 1.0, spacing = 0.7,
    radius = if (n > 1) maxOf(7, ceil(radiusForChord(Limits.FORMATION_SPACING, n) * 20 - 1e-9).toInt()) / 20.0 else 0.5,
    phaseStepDeg = 360.0 / maxOf(n, 1), crests = 1,
    amplitude = 0.15, freqHz = 0.2, cycles = 2.0, rampCycles = 0.5, holdS = 1.0,
)

fun neighbourSpacing(p: TrajParams, n: Int) = when {
    n < 2 -> Double.POSITIVE_INFINITY
    p.formation == Formation.LINE -> p.spacing
    else -> 2 * p.radius * sin(PI / n)
}

class PlanError(msg: String) : Exception(msg)

class Setpoint(val p: DoubleArray, val v: DoubleArray, val a: DoubleArray)

const val MJ_PEAK_V = 1.875
val MJ_PEAK_A = 10.0 / sqrt(3.0)

fun minJerk(u: Double): DoubleArray {
    if (u <= 0.0) return doubleArrayOf(0.0, 0.0, 0.0)
    if (u >= 1.0) return doubleArrayOf(1.0, 0.0, 0.0)
    val u2 = u * u
    return doubleArrayOf(u2 * u * (10.0 - 15.0 * u + 6.0 * u2), 30.0 * u2 * (1.0 - u) * (1.0 - u),
        60.0 * u * (1.0 - 3.0 * u + 2.0 * u2))
}

fun minJerkDuration(dist: Double, vMax: Double, aMax: Double, tMin: Double = 0.0): Double =
    if (dist <= 0) tMin else maxOf(tMin, MJ_PEAK_V * dist / vMax, sqrt(MJ_PEAK_A * dist / aMax))

fun waveSpeedPeak(rampCycles: Double): Double {
    val w = 2 * PI
    var cv = w
    if (rampCycles > 0) {
        val steps = 1500
        for (q in 0 until 24) {
            val ph = 2 * PI * q / 24
            for (k in 0..steps) {
                val x = (rampCycles + 1.0) * k / steps
                val e = minJerk(x / rampCycles)
                val de = e[1] / rampCycles
                cv = max(cv, abs(de * sin(w * x - ph) + e[0] * w * cos(w * x - ph)))
            }
        }
    }
    return cv
}

fun hungarian(cost: Array<DoubleArray>): IntArray {
    val n = cost.size
    if (n == 0) return IntArray(0)
    val m = cost[0].size
    require(n <= m) { "hungarian: more rows than columns" }
    val u = DoubleArray(n + 1); val v = DoubleArray(m + 1)
    val p = IntArray(m + 1); val way = IntArray(m + 1)
    for (i in 1..n) {
        p[0] = i
        var j0 = 0
        val minv = DoubleArray(m + 1) { Double.POSITIVE_INFINITY }
        val used = BooleanArray(m + 1)
        while (true) {
            used[j0] = true
            val i0 = p[j0]
            var delta = Double.POSITIVE_INFINITY
            var j1 = 0
            val row = cost[i0 - 1]
            for (j in 1..m) {
                if (!used[j]) {
                    val cur = row[j - 1] - u[i0] - v[j]
                    if (cur < minv[j]) { minv[j] = cur; way[j] = j0 }
                    if (minv[j] < delta) { delta = minv[j]; j1 = j }
                }
            }
            for (j in 0..m) {
                if (used[j]) { u[p[j]] += delta; v[j] -= delta } else minv[j] -= delta
            }
            j0 = j1
            if (p[j0] == 0) break
        }
        while (true) {
            val j1 = way[j0]
            p[j0] = p[j1]
            j0 = j1
            if (j0 == 0) break
        }
    }
    val out = IntArray(n) { -1 }
    for (j in 1..m) if (p[j] != 0) out[p[j] - 1] = j - 1
    return out
}

class Plan(
    val params: TrajParams,
    val tags: List<Int>,
    val starts: List<DoubleArray>,
    val slots: List<DoubleArray>,
    val assign: IntArray,
    val phase: DoubleArray,
    val period: Double,
    val tAssemble: Double,
    val tHoldEnd: Double,
    val tWaveEnd: Double,
    val notes: List<String>,
) {
    val n get() = tags.size
    val yaw = Math.toRadians(params.yawDeg)
    private val omega = if (period > 0) 2 * PI / period else 0.0
    private val rampS = params.rampCycles * period
    private val waveS = tWaveEnd - tHoldEnd

    fun segment(tau: Double) = when {
        tau < tAssemble -> "assemble"
        tau < tHoldEnd -> "hold"
        tau < tWaveEnd -> "wave"
        else -> "after"
    }

    private fun waveU(k: Int, t: Double): DoubleArray {
        if (period <= 0 || t <= 0.0 || t >= waveS) return doubleArrayOf(0.0, 0.0, 0.0)
        val a = params.amplitude; val w = omega; val r = rampS
        var e = 1.0; var de = 0.0; var dde = 0.0
        if (r > 0 && t < r) {
            val mj = minJerk(t / r); e = mj[0]; de = mj[1] / r; dde = mj[2] / (r * r)
        } else if (r > 0 && t > waveS - r) {
            val mj = minJerk((waveS - t) / r); e = mj[0]; de = -mj[1] / r; dde = mj[2] / (r * r)
        }
        val x = w * t - phase[k]
        val s = sin(x); val c = cos(x)
        return doubleArrayOf(a * e * s, a * (de * s + e * w * c), a * (dde * s + 2 * de * w * c - e * w * w * s))
    }

    fun sample(i: Int, tau: Double): Setpoint {
        val t = max(tau, 0.0)
        val k = assign[i]
        val g = slots[k]
        if (t < tAssemble) {
            val s0 = starts[i]
            val mj = minJerk(t / tAssemble)
            val tt = tAssemble
            return Setpoint(DoubleArray(3) { s0[it] + mj[0] * (g[it] - s0[it]) },
                DoubleArray(3) { mj[1] / tt * (g[it] - s0[it]) }, DoubleArray(3) { mj[2] / (tt * tt) * (g[it] - s0[it]) })
        }
        if (t >= tHoldEnd && t < tWaveEnd) {
            val u = waveU(k, t - tHoldEnd)
            return Setpoint(doubleArrayOf(g[0], g[1], g[2] + u[0]), doubleArrayOf(0.0, 0.0, u[1]), doubleArrayOf(0.0, 0.0, u[2]))
        }
        return Setpoint(g.copyOf(), DoubleArray(3), DoubleArray(3))
    }

    fun summary(): String {
        val f = if (params.formation == Formation.LINE) "Line" else "Circle"
        val w = if (period > 0) "wave %.2f m at %.3f Hz (%.2f s), %.1f cycles".format(params.amplitude, 1 / period, period, params.cycles)
            else "no wave"
        return "$f, $n drones: assemble %.1f s, hold %.1f s, %s, ends at %.1f s".format(tAssemble, tHoldEnd - tAssemble, w, tWaveEnd)
    }
}

fun lineSlots(cx: Double, cy: Double, headingDeg: Double, spacing: Double, n: Int, h: Double): List<DoubleArray> {
    val c = cos(Math.toRadians(headingDeg)); val s = sin(Math.toRadians(headingDeg))
    return List(n) { k -> doubleArrayOf(cx + (k - (n - 1) / 2.0) * spacing * c, cy + (k - (n - 1) / 2.0) * spacing * s, h) }
}

fun circleSlots(cx: Double, cy: Double, r: Double, n: Int, h: Double, startDeg: Double): List<DoubleArray> =
    List(n) { k ->
        val th = Math.toRadians(startDeg) + 2 * PI * k / n
        doubleArrayOf(cx + r * cos(th), cy + r * sin(th), h)
    }

fun buildPlan(tags: List<Int>, starts: List<DoubleArray>, p: TrajParams, maxZ: Double = Double.POSITIVE_INFINITY): Plan {
    val n = tags.size
    if (n < 1) throw PlanError("No drones: switch Fleet on and pick the IDs")
    if (starts.size != n) throw PlanError("internal: ${starts.size} start poses for $n drones")
    if (p.height <= 0) throw PlanError("Height must be above 0")
    if (p.height < Limits.MIN_Z) throw PlanError("Height %.2f m is under %.2f m".format(p.height, Limits.MIN_Z))
    val d = neighbourSpacing(p, n)
    val slots = when (p.formation) {
        Formation.LINE -> {
            if (d < Limits.FORMATION_SPACING - 1e-9)
                throw PlanError("Spacing %.2f m is under %.2f m".format(p.spacing, Limits.FORMATION_SPACING))
            lineSlots(p.cx, p.cy, p.headingDeg, p.spacing, n, p.height)
        }
        Formation.CIRCLE -> {
            if (p.radius <= 0) throw PlanError("Radius must be above 0")
            if (d < Limits.FORMATION_SPACING - 1e-9)
                throw PlanError("Neighbours %.2f m apart on radius %.2f m (under %.2f m): radius >= %.2f m for %d drones".format(
                    d, p.radius, Limits.FORMATION_SPACING, radiusForChord(Limits.FORMATION_SPACING, n), n))
            circleSlots(p.cx, p.cy, p.radius, n, p.height, p.startAngleDeg)
        }
    }
    val notes = ArrayList<String>()
    var period = 0.0
    val phase = DoubleArray(n)
    val waving = p.amplitude > 0 && p.cycles > 0
    if (waving) {
        if (p.freqHz <= 0) throw PlanError("Frequency must be above 0")
        if (p.rampCycles < 0) throw PlanError("Ramp must be 0 or more cycles")
        period = 1.0 / p.freqHz
        val cv = waveSpeedPeak(p.rampCycles)
        val vPeak = cv * p.amplitude / period
        if (vPeak > Limits.MAX_VERT_SPEED + 1e-9)
            throw PlanError("Wave too fast: %.2f m/s up/down (limit %.2f). At %.2f m the frequency must be <= %.3f Hz".format(
                vPeak, Limits.MAX_VERT_SPEED, p.amplitude, Limits.MAX_VERT_SPEED / (cv * p.amplitude)))
        if (p.height - p.amplitude < Limits.MIN_Z)
            throw PlanError("Wave goes down to %.2f m (lowest allowed %.2f m)".format(p.height - p.amplitude, Limits.MIN_Z))
        if (p.height + p.amplitude > maxZ)
            throw PlanError("Wave goes up to %.2f m: too close to the camera (highest %.2f m)".format(p.height + p.amplitude, maxZ))
        notes.add("peak vertical speed %.2f m/s".format(vPeak))
        for (k in 0 until n) phase[k] = when (p.formation) {
            Formation.LINE -> k * (if (p.phaseStepDeg != null) Math.toRadians(p.phaseStepDeg) else 2 * PI / n)
            Formation.CIRCLE -> p.crests * 2 * PI * k / n
        }
    } else if (p.height > maxZ) {
        throw PlanError("Height %.2f m is too close to the camera (highest %.2f m)".format(p.height, maxZ))
    }
    val cost = Array(n) { i -> DoubleArray(n) { k -> (0..2).sumOf { (starts[i][it] - slots[k][it]).let { d -> d * d } } } }
    val assign = hungarian(cost)
    var lh = 0.0; var lz = 0.0
    for (i in 0 until n) {
        val g = slots[assign[i]]
        lh = max(lh, hypot(g[0] - starts[i][0], g[1] - starts[i][1]))
        lz = max(lz, abs(g[2] - starts[i][2]))
    }
    var ta = minJerkDuration(lh, minOf(Limits.ASSEMBLE_SPEED, Limits.MAX_HORIZ_SPEED),
        minOf(Limits.ASSEMBLE_ACC, Limits.MAX_HORIZ_ACC), Limits.ASSEMBLE_MIN_S)
    val tz = MJ_PEAK_V * lz / Limits.MAX_VERT_SPEED
    if (tz > ta) { notes.add("assembly lengthened for a %.2f m height change".format(lz)); ta = ceil(tz * 10) / 10 }
    val tHold = ta + max(p.holdS, 0.0)
    val tWave = tHold + if (waving) (2 * p.rampCycles + p.cycles) * period else 0.0
    val plan = Plan(p, tags, starts.map { it.copyOf() }, slots, assign, phase, period, ta, tHold, tWave, notes)
    if (n > 1) {
        var t = 0.0
        while (t <= ta + 1e-9) {
            val ps = List(n) { plan.sample(it, t).p }
            for (a in 0 until n) for (b in a + 1 until n) {
                val dd = hypot(ps[a][0] - ps[b][0], ps[a][1] - ps[b][1])
                if (dd < Limits.SEP_HARD - 1e-9)
                    throw PlanError(("ID %d and ID %d would be %.2f m apart at %.1f s of the assembly (at least %.2f): " +
                        "move them apart, or change the centre / heading").format(tags[a], tags[b], dd, t, Limits.SEP_HARD))
            }
            t += 0.02
        }
    }
    return plan
}
