package com.corona.shapecam

import com.corona.shapecam.vision.Frame
import com.corona.shapecam.vision.Gray
import com.corona.shapecam.vision.Locator
import com.corona.shapecam.vision.Prof
import com.corona.shapecam.vision.Settings
import com.corona.shapecam.vision.ShapeTracker
import com.corona.shapecam.vision.markerEntries
import org.json.JSONObject
import org.opencv.core.CvType
import org.opencv.core.Mat
import java.io.DataInputStream
import java.io.File
import java.io.FileInputStream
import java.util.zip.GZIPInputStream

object Replay {
    fun run(dir: File, out: File, log: (String) -> Unit) {
        out.mkdirs()
        File(out, "done").delete(); File(out, "error").delete()
        try {
            val meta = JSONObject(File(dir, "meta.json").readText())
            val w = meta.getInt("w"); val h = meta.getInt("h"); val n = meta.getInt("n")
            val markerMm = meta.getDouble("marker_mm")
            val runs = meta.getJSONArray("runs")
            for (ri in 0 until runs.length()) {
                val run = runs.getJSONObject(ri)
                val name = run.getString("name")
                val fl = run.getJSONArray("fleet")
                val fleet = (0 until fl.length()).map { fl.getInt(it) }.toSet()
                val loc = if (meta.optBoolean("calib")) Locator.fromJson(JSONObject(File(dir, "calib.json").readText()), meta.getDouble("cam_height"))
                    else Locator.pinhole(w, h, meta.getDouble("hfov"), meta.getDouble("cam_height"))
                val s = Settings(markerMm = markerMm, minDistM = meta.getDouble("min_dist"), maxDistM = meta.getDouble("max_dist"),
                    fps = meta.getDouble("fps"), fleet = fleet)
                val tr = ShapeTracker(w, h, loc.f, s)
                val rM = markerMm / 2000.0
                if (meta.optBoolean("gate")) tr.plausible = loc.heightGate(rM)
                Prof.on = true; Prof.reset()
                val buf = ByteArray(w * h)
                val mat = Mat(h, w, CvType.CV_8UC1)
                val gray = Gray(buf, 0, w, w, h)
                File(out, "kt_$name.jsonl").bufferedWriter().use { w ->
                    DataInputStream(GZIPInputStream(FileInputStream(File(dir, "frames.gz")), 1 shl 20)).use { inp ->
                        for (k in 0 until n) {
                            inp.readFully(buf)
                            mat.put(0, 0, buf)
                            val t0 = System.nanoTime()
                            val tracks = tr.step(Frame(mat, gray))
                            val ents = Prof.t(Prof.LOCATE) { markerEntries(tr, loc, tracks, rM) }
                            val ms = (System.nanoTime() - t0) / 1e6
                            val o = JSONObject()
                            o.put("frame", k + 1); o.put("ms", Math.rint(ms * 1000) / 1000)
                            o.put("px_track", tr.pxTrack); o.put("px_search", tr.pxSearch); o.put("markers", ents)
                            w.write(o.toString()); w.write("\n")
                            if (k % 200 == 0) log("replay ${dir.name}/$name frame $k / $n")
                        }
                    }
                }
                mat.release()
                File(out, "prof_$name.json").writeText(Prof.report(n))
                Prof.on = false
                log("replay ${dir.name}/$name done")
            }
            File(out, "done").writeText("ok\n")
        } catch (e: Throwable) {
            log("replay failed: ${e.message}")
            try { File(out, "error").writeText(e.stackTraceToString()) } catch (_: Exception) {}
        }
    }
}
