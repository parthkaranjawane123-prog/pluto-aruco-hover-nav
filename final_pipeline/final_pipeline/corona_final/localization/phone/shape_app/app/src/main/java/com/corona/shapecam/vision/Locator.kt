package com.corona.shapecam.vision

import org.json.JSONArray
import org.json.JSONObject
import org.opencv.calib3d.Calib3d
import org.opencv.core.CvType
import org.opencv.core.Mat
import org.opencv.core.TermCriteria
import kotlin.math.abs
import kotlin.math.acos
import kotlin.math.atan2
import kotlin.math.max
import kotlin.math.sqrt
import kotlin.math.tan

class Locator private constructor(
    val K: DoubleArray, val D: DoubleArray, val model: String, val Rwc: DoubleArray, val camPos: DoubleArray,
) {
    val f = K[0]
    private val kMat: Mat? = if (D.any { it != 0.0 }) Mat(3, 3, CvType.CV_64F).also { it.put(0, 0, *K) } else null
    private val dMat: Mat? = if (kMat != null) Mat(1, D.size, CvType.CV_64F).also { it.put(0, 0, *D) } else null

    fun rays(uv: DoubleArray): Array<DoubleArray> {
        val n = uv.size / 2
        val norm = DoubleArray(2 * n)
        if (kMat == null) {
            for (i in 0 until n) { norm[2 * i] = (uv[2 * i] - K[2]) / K[0]; norm[2 * i + 1] = (uv[2 * i + 1] - K[5]) / K[4] }
        } else {
            val src = Mat(n, 1, CvType.CV_64FC2); src.put(0, 0, *uv)
            val dst = Mat()
            if (model == "fisheye") Calib3d.fisheye_undistortPoints(src, dst, kMat, dMat)
            else Calib3d.undistortPointsIter(src, dst, kMat, dMat, Mat(), Mat(),
                TermCriteria(TermCriteria.COUNT + TermCriteria.EPS, 30, 1e-10))
            val d64 = Mat(); dst.convertTo(d64, CvType.CV_64FC2)
            d64.get(0, 0, norm)
            src.release(); dst.release(); d64.release()
        }
        return Array(n) {
            val x = norm[2 * it]; val y = norm[2 * it + 1]
            val l = sqrt(x * x + y * y + 1.0)
            doubleArrayOf(x / l, y / l, 1.0 / l)
        }
    }

    fun worldRays(uv: DoubleArray): Array<DoubleArray> = rays(uv).map { toWorld(it) }.toTypedArray()

    private fun toWorld(v: DoubleArray) = DoubleArray(3) { i -> Rwc[i] * v[0] + Rwc[3 + i] * v[1] + Rwc[6 + i] * v[2] }

    class Located(val xyz: DoubleArray, val ray: DoubleArray, val yaw: Double?)

    fun locate(cx: Double, cy: Double, rPx: Double, rM: Double, dot: DoubleArray? = null): Located {
        val rs = rays(doubleArrayOf(cx, cy, cx + rPx, cy, cx - rPx, cy, cx, cy + rPx, cx, cy - rPx))
        val rc = rs[0]
        var half = 0.0
        for (k in 1..4) half += acos((rc[0] * rs[k][0] + rc[1] * rs[k][1] + rc[2] * rs[k][2]).coerceIn(-1.0, 1.0))
        half *= 0.25
        val rw = toWorld(rc)
        half /= sqrt(max(abs(rw[2]), 0.3))
        val dist = rM / tan(half)
        val xyz = DoubleArray(3) { camPos[it] + rw[it] * dist }
        var yaw: Double? = null
        if (dot != null) {
            val dw = toWorld(rays(dot)[0])
            if (abs(dw[2]) > 1e-6 && abs(rw[2]) > 1e-6) {
                val s = (xyz[2] - camPos[2]) / dw[2]
                yaw = atan2(camPos[1] + s * dw[1] - xyz[1], camPos[0] + s * dw[0] - xyz[0])
            }
        }
        return Located(xyz, rw, yaw)
    }

    fun heightGate(rM: Double, belowFloor: Double = 0.4, belowCamera: Double = 0.3): (Double, Double, Double) -> Boolean {
        val zTop = camPos[2] - belowCamera
        return { cx, cy, r -> val z = locate(cx, cy, r, rM).xyz[2]; z >= -belowFloor && z <= zTop }
    }

    companion object {
        val DOWN = doubleArrayOf(1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, -1.0)

        fun pinhole(w: Int, h: Int, hfovDeg: Double, camHeight: Double, down: DoubleArray = DOWN): Locator {
            val f = (w / 2.0) / tan(Math.toRadians(hfovDeg / 2))
            val k = doubleArrayOf(f, 0.0, (w - 1) / 2.0, 0.0, f, (h - 1) / 2.0, 0.0, 0.0, 1.0)
            return Locator(k, DoubleArray(5), "pinhole", down.copyOf(), doubleArrayOf(0.0, 0.0, camHeight))
        }

        fun fromJson(j: JSONObject, camHeight: Double, w: Int = 1920, h: Int = 1080, hfovDeg: Double = 70.0,
                     down: DoubleArray = DOWN): Locator {
            fun flat(a: JSONArray): DoubleArray {
                val out = ArrayList<Double>()
                for (i in 0 until a.length()) {
                    val e = a.get(i)
                    if (e is JSONArray) out.addAll(flat(e).toList()) else out.add(a.getDouble(i))
                }
                return out.toDoubleArray()
            }
            val pin = pinhole(w, h, hfovDeg, camHeight)
            val lens = j.has("K") && j.has("D")
            val k = if (lens) flat(j.getJSONArray("K")) else pin.K
            val d = if (lens) flat(j.getJSONArray("D")) else pin.D
            val model = if (lens) j.optString("model", "fisheye") else "pinhole"
            val rwc = if (j.has("R_wc")) flat(j.getJSONArray("R_wc")) else down.copyOf()
            val cam = if (j.has("cam_pos")) flat(j.getJSONArray("cam_pos")) else doubleArrayOf(0.0, 0.0, camHeight)
            return Locator(k, d, model, rwc, cam)
        }
    }
}

fun markerEntries(tr: ShapeTracker, loc: Locator, tracks: List<Track>, rM: Double): JSONArray {
    val out = JSONArray()
    for (t in tracks) {
        val d = t.det ?: continue
        val rPx = tr.rPub(t)
        val l = loc.locate(d.cx, d.cy, rPx, rM, d.dot)
        val m = JSONObject()
        m.put("id", t.tid)
        m.put("px", JSONArray(listOf(r(d.cx, 2), r(d.cy, 2))))
        m.put("kind", "sharp")
        m.put("xyz", JSONArray(l.xyz.map { r(it, 4) }))
        m.put("ray", JSONArray(l.ray.map { r(it, 6) }))
        m.put("tag", t.tag)
        m.put("tag_conf", r(tr.tagConf(t), 3))
        m.put("r_px", r(rPx, 2))
        if (l.yaw != null) { m.put("yaw", r(l.yaw, 4)); m.put("yaw_conf", r(d.dotConf, 2)) }
        out.put(m)
    }
    return out
}

private fun r(v: Double, n: Int): Double { val p = Math.pow(10.0, n.toDouble()); return Math.rint(v * p) / p }
