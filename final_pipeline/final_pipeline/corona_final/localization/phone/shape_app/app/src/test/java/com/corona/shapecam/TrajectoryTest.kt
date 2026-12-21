package com.corona.shapecam

import com.corona.shapecam.traj.Formation
import com.corona.shapecam.traj.Limits
import com.corona.shapecam.traj.PlanError
import com.corona.shapecam.traj.TrajParams
import com.corona.shapecam.traj.buildPlan
import com.corona.shapecam.traj.defaultsFor
import com.corona.shapecam.traj.neighbourSpacing
import com.corona.shapecam.traj.hungarian
import org.json.JSONArray
import org.json.JSONObject
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Assert.fail
import org.junit.Test
import kotlin.math.abs
import kotlin.math.hypot

class TrajectoryTest {
    private fun fixture(name: String): JSONObject {
        val s = javaClass.classLoader!!.getResourceAsStream("traj/$name.json") ?: error("missing fixture $name")
        return JSONObject(s.use { it.readBytes().decodeToString() })
    }

    private fun arr(a: JSONArray) = DoubleArray(a.length()) { a.getDouble(it) }

    private fun parity(name: String) {
        val f = fixture(name)
        val starts = (0 until f.getJSONArray("starts").length()).map { arr(f.getJSONArray("starts").getJSONArray(it)) }
        val c = arr(f.getJSONArray("center"))
        val p = TrajParams(
            formation = if (f.getString("task") == "line") Formation.LINE else Formation.CIRCLE,
            cx = c[0], cy = c[1], height = f.getDouble("height"),
            headingDeg = f.getDouble("heading_deg"), spacing = f.getDouble("spacing"),
            phaseStepDeg = if (f.isNull("phase_step_deg")) null else f.getDouble("phase_step_deg"),
            radius = f.getDouble("radius"), startAngleDeg = f.getDouble("phase_deg"), crests = f.getInt("crests"),
            amplitude = f.getDouble("amplitude"), freqHz = 1.0 / f.getDouble("period"), cycles = f.getDouble("cycles"),
            rampCycles = f.getDouble("ramp_cycles"), holdS = f.getDouble("hold_s"),
        )
        val plan = buildPlan(starts.indices.toList(), starts, p)
        val assign = f.getJSONArray("assign")
        for (i in starts.indices) assertEquals("$name assign $i", assign.getInt(i), plan.assign[i])
        val seg = f.getJSONObject("segments")
        assertEquals("$name assemble", seg.getJSONArray("assemble").getDouble(1), plan.tAssemble, 1e-9)
        assertEquals("$name hold", seg.getJSONArray("hold").getDouble(1), plan.tHoldEnd, 1e-9)
        assertEquals("$name wave", seg.getJSONArray("wave").getDouble(1), plan.tWaveEnd, 1e-9)
        val samples = f.getJSONArray("samples")
        var worst = 0.0
        for (s in 0 until samples.length()) {
            val row = samples.getJSONArray(s)
            val tau = row.getDouble(0)
            for (i in starts.indices) {
                val ref = row.getJSONArray(1 + i)
                val sp = plan.sample(i, tau)
                for ((k, got) in listOf(sp.p, sp.v, sp.a).withIndex()) {
                    val want = arr(ref.getJSONArray(k))
                    for (d in 0..2) worst = maxOf(worst, abs(want[d] - got[d]))
                    assertArrayEquals("$name tau $tau drone $i part $k", want, got, 1e-9)
                }
            }
        }
        println("$name: ${samples.length()} samples x ${starts.size} drones, largest difference $worst")
    }

    @Test fun lineMatchesFormationPy() = parity("line4")
    @Test fun circleMatchesFormationPy() = parity("circle3")
    @Test fun linePhaseStepAndLongRampMatchFormationPy() = parity("line3_step")

    @Test fun hungarianFindsTheCheapest() {
        val c = arrayOf(doubleArrayOf(4.0, 1.0, 3.0), doubleArrayOf(2.0, 0.0, 5.0), doubleArrayOf(3.0, 2.0, 2.0))
        assertArrayEquals(intArrayOf(1, 0, 2), hungarian(c))
    }

    private fun refused(p: TrajParams, starts: List<DoubleArray>, contains: String, maxZ: Double = 3.0) {
        try { buildPlan(starts.indices.toList(), starts, p, maxZ); fail("should refuse: $contains") }
        catch (e: PlanError) { assertTrue("'${e.message}' should mention '$contains'", e.message!!.contains(contains)) }
    }

    @Test fun refusesUnsafeRequests() {
        val s3 = listOf(doubleArrayOf(0.0, 0.0, 1.0), doubleArrayOf(0.7, 0.0, 1.0), doubleArrayOf(-0.7, 0.0, 1.0))
        refused(TrajParams(spacing = 0.65), s3, "Spacing")
        refused(TrajParams(formation = Formation.CIRCLE, radius = 0.2), s3, "radius >=")
        refused(TrajParams(amplitude = 0.2, freqHz = 0.5), s3, "Wave too fast")
        refused(TrajParams(height = 0.5, amplitude = 0.15, freqHz = 0.1), s3, "goes down")
        refused(TrajParams(height = 0.3, amplitude = 0.0), s3, "under 0.40")
        refused(TrajParams(height = 2.4, amplitude = 0.15, freqHz = 0.1), s3, "too close to the camera", maxZ = 2.5)
        refused(TrajParams(), emptyList(), "No drones")
    }

    @Test fun assemblyStartsAtThePoseAndEndsAtRestInTheSlot() {
        val starts = listOf(doubleArrayOf(0.5, 0.4, 0.6), doubleArrayOf(-0.5, -0.4, 1.4))
        val plan = buildPlan(listOf(3, 7), starts, TrajParams(formation = Formation.LINE, spacing = 0.7, freqHz = 0.1))
        for (i in 0..1) {
            assertArrayEquals(starts[i], plan.sample(i, 0.0).p, 1e-12)
            val end = plan.sample(i, plan.tAssemble)
            assertArrayEquals(plan.slots[plan.assign[i]], end.p, 1e-12)
            assertArrayEquals(DoubleArray(3), end.v, 1e-12)
        }
        var vz = 0.0; var t = 0.0
        while (t < plan.tAssemble) { for (i in 0..1) vz = maxOf(vz, abs(plan.sample(i, t).v[2])); t += 0.01 }
        assertTrue("peak climb $vz", vz <= Limits.MAX_VERT_SPEED + 1e-6)
        assertArrayEquals(plan.slots[plan.assign[0]], plan.sample(0, plan.tWaveEnd + 30).p, 1e-12)
        val a = plan.slots[0]; val b = plan.slots[1]
        assertEquals(0.7, hypot(a[0] - b[0], a[1] - b[1]), 1e-12)
    }

    @Test fun refusesAnAssemblyThatBringsTwoDronesTooClose() {
        val close = listOf(doubleArrayOf(0.0, 0.0, 1.0), doubleArrayOf(0.3, 0.0, 1.0))
        refused(TrajParams(spacing = 0.7, freqHz = 0.1), close, "would be 0.30 m apart")
        val ok = listOf(doubleArrayOf(-0.5, 0.0, 1.0), doubleArrayOf(0.5, 0.0, 1.0))
        buildPlan(listOf(0, 1), ok, TrajParams(spacing = 0.7, freqHz = 0.1))
    }

    @Test fun defaultsForEveryFleetSizeArePlannable() {
        for (n in 1..10) {
            val p = defaultsFor(n)
            assertEquals(360.0 / n, p.phaseStepDeg!!, 1e-12)
            assertEquals(0.7, p.spacing, 0.0)
            for (f in Formation.values()) {
                val q = p.copy(formation = f)
                assertTrue("n $n $f spacing", neighbourSpacing(q, n) >= Limits.FORMATION_SPACING - 1e-9)
                val starts = List(n) { doubleArrayOf(1.5 * (it % 4) - 2.25, 1.5 * (it / 4) - 1.5, 1.0) }
                buildPlan((0 until n).toList(), starts, q)
            }
            if (n > 1) assertTrue("n $n radius ${p.radius}", neighbourSpacing(p.copy(formation = Formation.CIRCLE, radius = p.radius - 0.05), n) < Limits.FORMATION_SPACING || p.radius == 0.35)
        }
        assertEquals(0.45, defaultsFor(3).radius, 1e-9)
        assertEquals(0.5, defaultsFor(4).radius, 1e-9)
    }
}
