package com.corona.shapecam

import android.os.SystemClock
import com.corona.shapecam.traj.Formation
import com.corona.shapecam.traj.Plan
import org.json.JSONArray
import org.json.JSONObject
import java.security.SecureRandom
import java.util.concurrent.Executors
import java.util.concurrent.ScheduledExecutorService
import java.util.concurrent.TimeUnit

class SentTarget(val tag: Int, val slot: Int, val p: DoubleArray, val v: DoubleArray, val yaw: Double)

class RunStatus(val segment: String, val tau: Double, val tEnd: Double, val sent: Long, val rateHz: Int,
                val summary: String, val targets: List<SentTarget>, val error: String?)

class SetpointSender(private val host: String, private val port: Int, val rateHz: Int, val plan: Plan) {
    private val t0Ns = SystemClock.elapsedRealtimeNanos()
    private val run = ByteArray(4).also { SecureRandom().nextBytes(it) }.joinToString("") { "%02x".format(it) }
    private val exec: ScheduledExecutorService = Executors.newSingleThreadScheduledExecutor { r ->
        Thread(r, "setpoints").apply { priority = Thread.MAX_PRIORITY }
    }
    private val route = UdpRoute(host, port)
    val routeLabel: String get() = route.label
    private var seq = 0
    @Volatile private var heldAt: Double? = null
    @Volatile var status: RunStatus = RunStatus("assemble", 0.0, plan.tWaveEnd, 0, rateHz, plan.summary(), emptyList(), null)
        private set

    fun start() {
        exec.scheduleAtFixedRate({ tick() }, 0, 1_000_000L / rateHz, TimeUnit.MICROSECONDS)
    }

    fun hold() {
        if (heldAt == null) heldAt = (SystemClock.elapsedRealtimeNanos() - t0Ns) / 1e9
    }

    val held get() = heldAt != null

    private fun tick() {
        var err: String? = null
        val nowNs = SystemClock.elapsedRealtimeNanos()
        val tau = (nowNs - t0Ns) / 1e9
        val h = heldAt
        val at = h ?: tau
        val segment = if (h != null) "held" else plan.segment(tau)
        val sent = ArrayList<SentTarget>(plan.n)
        val targets = JSONArray()
        for (i in 0 until plan.n) {
            val sp = plan.sample(i, at)
            val v = if (h != null) DoubleArray(3) else sp.v
            val a = if (h != null) DoubleArray(3) else sp.a
            val t = JSONObject()
            t.put("tag", plan.tags[i]); t.put("slot", plan.assign[i])
            t.put("xyz", JSONArray(sp.p.map { r4(it) })); t.put("vel", JSONArray(v.map { r4(it) }))
            t.put("acc", JSONArray(a.map { r4(it) })); t.put("yaw", r4(plan.yaw))
            targets.put(t)
            sent.add(SentTarget(plan.tags[i], plan.assign[i], sp.p, v, plan.yaw))
        }
        seq += 1
        val pkt = JSONObject()
        pkt.put("v", 1); pkt.put("type", "setpoints"); pkt.put("seq", seq); pkt.put("run", run)
        pkt.put("m_sent", nowNs / 1e9); pkt.put("t_sent", System.currentTimeMillis() / 1000.0)
        pkt.put("rate_hz", rateHz)
        pkt.put("formation", if (plan.params.formation == Formation.LINE) "line" else "circle")
        pkt.put("segment", segment); pkt.put("tau", r4(tau)); pkt.put("t_end", r4(plan.tWaveEnd))
        pkt.put("targets", targets)
        pkt.put("src", "shape_cam_traj")
        var n = status.sent
        if (route.send(pkt.toString().toByteArray())) n += 1
        else err = "setpoints: ${route.lastError ?: "not sent"}"
        status = RunStatus(segment, tau, plan.tWaveEnd, n, rateHz, plan.summary(), sent, err)
    }

    fun close() {
        exec.shutdownNow()
        try { exec.awaitTermination(200, TimeUnit.MILLISECONDS) } catch (_: InterruptedException) {}
        route.close()
    }

    private fun r4(v: Double) = Math.rint(v * 1e4) / 1e4
}
