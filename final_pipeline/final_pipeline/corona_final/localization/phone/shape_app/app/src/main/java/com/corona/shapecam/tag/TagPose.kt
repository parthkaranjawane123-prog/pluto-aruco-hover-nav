package com.corona.shapecam.tag

import com.corona.shapecam.vision.Locator
import org.json.JSONArray
import org.json.JSONObject
import kotlin.math.atan2
import kotlin.math.hypot
import kotlin.math.sqrt

class TagPose(val xyz: DoubleArray, val ray: DoubleArray, val yaw: Double)

fun locateTag(loc: Locator, q: DoubleArray, sideM: Double): TagPose? {
    val c = DoubleArray(2)
    quadCentre(q, c)
    val r = loc.worldRays(doubleArrayOf(q[0], q[1], q[2], q[3], q[4], q[5], q[6], q[7], c[0], c[1]))
    val qx = DoubleArray(5); val qy = DoubleArray(5)
    for (i in 0 until 5) {
        if (r[i][2] > -1e-6) return null
        qx[i] = r[i][0] / -r[i][2]; qy[i] = r[i][1] / -r[i][2]
    }
    var num = 0.0; var den = 0.0
    fun pair(a: Int, b: Int, len: Double) { val l = hypot(qx[a] - qx[b], qy[a] - qy[b]); num += len * l; den += l * l }
    for (k in 0 until 4) pair(k, (k + 1) and 3, sideM)
    pair(0, 2, sideM * sqrt(2.0)); pair(1, 3, sideM * sqrt(2.0))
    if (den <= 0) return null
    val lam = num / den
    val cp = loc.camPos
    val xyz = doubleArrayOf(cp[0] + lam * qx[4], cp[1] + lam * qy[4], cp[2] - lam)
    val fx = (qx[0] + qx[1] - qx[2] - qx[3]); val fy = (qy[0] + qy[1] - qy[2] - qy[3])
    val rx = (qx[1] + qx[2] - qx[0] - qx[3]); val ry = (qy[1] + qy[2] - qy[0] - qy[3])
    val fl = hypot(fx, fy); val rl = hypot(rx, ry)
    if (fl <= 0 || rl <= 0) return null
    val yaw = atan2(fy / fl + rx / rl, fx / fl - ry / rl)
    return TagPose(xyz, r[4], yaw)
}

fun tagEntries(tt: TagTracker, loc: Locator, tracks: List<TagTrack>, sideM: Double,
               fronts: MutableList<DoubleArray?>? = null): JSONArray {
    val out = JSONArray()
    for (t in tracks) {
        val p = locateTag(loc, t.q, sideM) ?: continue
        fronts?.add(tagFront(t))
        val m = JSONObject()
        m.put("id", t.tid)
        m.put("px", JSONArray(listOf(rnd(t.c[0], 2), rnd(t.c[1], 2))))
        m.put("kind", "apriltag")
        m.put("xyz", JSONArray(p.xyz.map { rnd(it, 4) }))
        m.put("ray", JSONArray(p.ray.map { rnd(it, 6) }))
        m.put("tag", t.id)
        m.put("tag_conf", rnd(tt.tagConf(t), 3))
        m.put("r_px", rnd(t.side / 2, 2))
        m.put("yaw", rnd(p.yaw, 4))
        m.put("yaw_conf", rnd(tt.tagConf(t), 2))
        out.put(m)
    }
    return out
}

fun tagFront(t: TagTrack) = doubleArrayOf(0.5 * (t.q[0] + t.q[2]), 0.5 * (t.q[1] + t.q[3]))

private fun rnd(v: Double, n: Int): Double { val p = Math.pow(10.0, n.toDouble()); return Math.rint(v * p) / p }
