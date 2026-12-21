package com.corona.shapecam

import java.io.ByteArrayInputStream
import java.io.InputStream
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.util.zip.ZipInputStream

object CalibImport {
    data class Calib(
        val K: DoubleArray? = null,
        val D: DoubleArray? = null,
        val model: String? = null,
        val size: IntArray? = null,
        val Rwc: DoubleArray? = null,
        val camPos: DoubleArray? = null,
        val device: String? = null,
        val fps: Int? = null,
        val camera: String? = null,
    ) {
        val hasLens get() = K != null && D != null
        val hasFloor get() = Rwc != null && camPos != null
    }

    class BadFile(msg: String) : Exception(msg)

    class Npy(val shape: IntArray, val nums: DoubleArray?, val str: String?)

    fun read(name: String, input: InputStream): Calib {
        val bytes = input.readBytes()
        val lower = name.lowercase()
        return when {
            lower.endsWith(".json") || bytes.firstOrNull() == '{'.code.toByte() -> fromJsonText(String(bytes))
            bytes.size >= 4 && bytes[0] == 'P'.code.toByte() && bytes[1] == 'K'.code.toByte() -> fromNpz(bytes)
            else -> throw BadFile("not an .npz or .json file")
        }
    }

    fun fromNpz(bytes: ByteArray): Calib {
        val arrays = HashMap<String, Npy>()
        ZipInputStream(ByteArrayInputStream(bytes)).use { z ->
            while (true) {
                val e = z.nextEntry ?: break
                val key = e.name.removeSuffix(".npy")
                val data = z.readBytes()
                try { arrays[key] = parseNpy(data) } catch (_: BadFile) {  }
            }
        }
        if (arrays.isEmpty()) throw BadFile("no arrays in the .npz")
        fun nums(k: String, n: Int? = null): DoubleArray? {
            val a = arrays[k]?.nums ?: return null
            if (n != null && a.size != n) throw BadFile("$k has ${a.size} values, expected $n")
            return a
        }
        val settings = arrays["settings"]?.str
        val device = settings?.let { Regex("\"device\"\\s*:\\s*\"([^\"]*)\"").find(it)?.groupValues?.get(1) }
        val fps = settings?.let { Regex("\"fps\"\\s*:\\s*(\\d+)").find(it)?.groupValues?.get(1)?.toInt() }
        val size = (nums("size") ?: nums("image_size"))?.let { s -> IntArray(2) { s[it].toInt() } }
        val c = Calib(K = nums("K", 9), D = nums("D"), model = arrays["model"]?.str, size = size,
            Rwc = nums("R_wc", 9), camPos = nums("cam_pos", 3), device = device, fps = fps)
        check(c)
        return c
    }

    fun parseNpy(b: ByteArray): Npy {
        if (b.size < 10 || b[0] != 0x93.toByte() || String(b, 1, 5) != "NUMPY") throw BadFile("not an .npy")
        val major = b[6].toInt()
        val bb = ByteBuffer.wrap(b).order(ByteOrder.LITTLE_ENDIAN)
        val hlen: Int; val hstart: Int
        if (major == 1) { hlen = bb.getShort(8).toInt() and 0xFFFF; hstart = 10 } else { hlen = bb.getInt(8); hstart = 12 }
        val header = String(b, hstart, hlen, Charsets.ISO_8859_1)
        val descr = Regex("'descr'\\s*:\\s*'([^']*)'").find(header)?.groupValues?.get(1) ?: throw BadFile("no descr")
        val fortran = Regex("'fortran_order'\\s*:\\s*(True|False)").find(header)?.groupValues?.get(1) == "True"
        val shapeTxt = Regex("'shape'\\s*:\\s*\\(([^)]*)\\)").find(header)?.groupValues?.get(1) ?: throw BadFile("no shape")
        val shape = shapeTxt.split(",").map { it.trim() }.filter { it.isNotEmpty() }.map { it.toInt() }.toIntArray()
        val n = shape.fold(1) { a, v -> a * v }
        val data = ByteBuffer.wrap(b, hstart + hlen, b.size - hstart - hlen).order(ByteOrder.LITTLE_ENDIAN)
        if (descr.startsWith("<U")) {
            val chars = descr.substring(2).toInt()
            if (n != 1) throw BadFile("string arrays are not supported")
            val sb = StringBuilder()
            for (i in 0 until chars) { val cp = data.getInt(); if (cp == 0) break; sb.appendCodePoint(cp) }
            return Npy(shape, null, sb.toString())
        }
        val v = DoubleArray(n)
        when (descr) {
            "<f8" -> for (i in 0 until n) v[i] = data.getDouble()
            "<f4" -> for (i in 0 until n) v[i] = data.getFloat().toDouble()
            "<i8" -> for (i in 0 until n) v[i] = data.getLong().toDouble()
            "<i4" -> for (i in 0 until n) v[i] = data.getInt().toDouble()
            "<i2" -> for (i in 0 until n) v[i] = data.getShort().toDouble()
            "|u1", "|i1", "|b1" -> for (i in 0 until n) v[i] = data.get().toDouble()
            else -> throw BadFile("unsupported dtype $descr")
        }
        if (fortran && shape.size == 2) {
            val (r, c) = shape[0] to shape[1]
            return Npy(shape, DoubleArray(n) { i -> v[(i % c) * r + i / c] }, null)
        }
        return Npy(shape, v, null)
    }

    fun fromJsonText(t: String): Calib {
        fun arr(key: String): DoubleArray? {
            val m = Regex("\"$key\"\\s*:\\s*\\[").find(t) ?: return null
            var i = m.range.last; var depth = 0; val start = i
            while (i < t.length) {
                if (t[i] == '[') depth++ else if (t[i] == ']') { depth--; if (depth == 0) break }
                i++
            }
            if (depth != 0) throw BadFile("$key: unclosed [")
            return Regex("-?\\d+(?:\\.\\d+)?(?:[eE][-+]?\\d+)?").findAll(t.substring(start, i + 1))
                .map { it.value.toDouble() }.toList().toDoubleArray()
        }
        fun str(key: String) = Regex("\"$key\"\\s*:\\s*\"([^\"]*)\"").find(t)?.groupValues?.get(1)
        val size = arr("size")?.let { s -> IntArray(2) { s[it].toInt() } }
        val c = Calib(K = arr("K"), D = arr("D"), model = str("model"), size = size, Rwc = arr("R_wc"), camPos = arr("cam_pos"),
            device = str("device"), fps = Regex("\"fps\"\\s*:\\s*(\\d+)").find(t)?.groupValues?.get(1)?.toInt(),
            camera = str("camera"))
        check(c)
        return c
    }

    private val MODELS = setOf("standard", "rational", "fisheye", "pinhole")
    private val D_SIZES = setOf(4, 5, 8, 12, 14)

    private fun check(c: Calib) {
        if (!c.hasLens && !c.hasFloor) throw BadFile("no camera matrix (K, D) and no floor pose (R_wc, cam_pos) in it")
        val k = c.K
        if (k != null) {
            if (k.size != 9) throw BadFile("K must be 3x3")
            if (k[0] <= 0 || k[4] <= 0 || k[8] != 1.0) throw BadFile("K does not look like a camera matrix")
        }
        val d = c.D
        if (d != null && d.size !in D_SIZES) throw BadFile("D has ${d.size} terms (expected 4, 5, 8, 12 or 14)")
        if (c.model != null && c.model !in MODELS) throw BadFile("unknown lens model '${c.model}'")
        if (c.model == "fisheye" && d != null && d.size != 4) throw BadFile("a fisheye model needs 4 D terms")
        if ((c.Rwc == null) != (c.camPos == null)) throw BadFile("floor pose needs both R_wc and cam_pos")
    }

    fun merge(old: Calib?, new: Calib): Calib = Calib(
        K = if (new.hasLens) new.K else old?.K,
        D = if (new.hasLens) new.D else old?.D,
        model = if (new.hasLens) new.model else old?.model,
        size = if (new.hasLens) new.size else old?.size,
        device = if (new.hasLens) new.device else old?.device,
        fps = if (new.hasLens) new.fps else old?.fps,
        camera = if (new.hasLens) new.camera else old?.camera,
        Rwc = if (new.hasFloor) new.Rwc else old?.Rwc,
        camPos = if (new.hasFloor) new.camPos else old?.camPos,
    )

    fun toJson(c: Calib): String {
        fun a(v: DoubleArray) = v.joinToString(", ", "[", "]") { it.toString() }
        fun m3(v: DoubleArray) = "[${a(v.copyOfRange(0, 3))}, ${a(v.copyOfRange(3, 6))}, ${a(v.copyOfRange(6, 9))}]"
        val parts = ArrayList<String>()
        c.K?.let { parts.add("\"K\": ${m3(it)}") }
        c.D?.let { parts.add("\"D\": ${a(it)}") }
        parts.add("\"model\": \"${c.model ?: (if ((c.D?.size ?: 5) == 4) "fisheye" else "standard")}\"")
        c.size?.let { parts.add("\"size\": [${it[0]}, ${it[1]}]") }
        c.device?.let { parts.add("\"device\": \"$it\"") }
        c.fps?.let { parts.add("\"fps\": $it") }
        c.camera?.let { parts.add("\"camera\": \"$it\"") }
        c.Rwc?.let { parts.add("\"R_wc\": ${m3(it)}") }
        c.camPos?.let { parts.add("\"cam_pos\": ${a(it)}") }
        return parts.joinToString(",\n ", "{", "}\n")
    }
}
