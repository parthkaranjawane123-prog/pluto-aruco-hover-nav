package com.corona.shapecam

import android.os.SystemClock
import org.json.JSONArray
import org.json.JSONObject
import java.security.SecureRandom

class Publisher(host: String, port: Int) {
    val route = UdpRoute(host, port)
    private val sid = ByteArray(4).also { SecureRandom().nextBytes(it) }.joinToString("") { "%02x".format(it) }
    private var seq = 0
    var sent = 0L
        private set
    val lastError: String? get() = route.lastError

    fun send(frameNo: Int, captureNs: Long, camPos: DoubleArray, markers: JSONArray) {
        seq += 1
        val nowNs = SystemClock.elapsedRealtimeNanos()
        val wall = System.currentTimeMillis() / 1000.0
        val pkt = JSONObject()
        pkt.put("v", 1); pkt.put("seq", seq); pkt.put("frame", frameNo)
        pkt.put("t_capture", wall - (nowNs - captureNs) / 1e9)
        pkt.put("t_sent", wall)
        pkt.put("sid", sid)
        pkt.put("m_capture", captureNs / 1e9)
        pkt.put("m_sent", nowNs / 1e9)
        pkt.put("cam_pos", JSONArray(camPos.toList()))
        pkt.put("markers", markers)
        pkt.put("src", "shape_tracker_android")
        val b = pkt.toString().toByteArray()
        if (route.send(b)) sent += 1
    }

    fun close() = route.close()
}
