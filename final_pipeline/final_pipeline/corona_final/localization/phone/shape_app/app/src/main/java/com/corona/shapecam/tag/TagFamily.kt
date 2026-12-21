package com.corona.shapecam.tag

class TagFamily(val name: String, val d: Int, val codes: LongArray, val minHamming: Int, val maxCorrect: Int) {
    val cells = d + 2
    private val nBits = d * d
    private val rotCodes = LongArray(codes.size * 4)
    private val exact = HashMap<Long, Int>(codes.size * 8)

    init {
        for (i in codes.indices) {
            var c = codes[i]
            for (r in 0 until 4) { rotCodes[4 * i + r] = c; exact[c] = 4 * i + r; c = rot90(c) }
        }
    }

    fun rot90(w: Long): Long {
        var o = 0L
        for (y in 0 until d) for (x in 0 until d) {
            val k = (d - 1 - x) * d + y
            val bit = (w ushr (nBits - 1 - k)) and 1L
            o = (o shl 1) or bit
        }
        return o
    }

    class Match(val id: Int, val rot: Int, val hamming: Int)

    fun decode(w: Long): Match? {
        exact[w]?.let { return Match(it / 4, it % 4, 0) }
        if (maxCorrect == 0) return null
        var best = -1; var bh = maxCorrect + 1
        for (k in rotCodes.indices) {
            val h = java.lang.Long.bitCount(rotCodes[k] xor w)
            if (h < bh) { bh = h; best = k; if (h == 1) break }
        }
        return if (best < 0) null else Match(best / 4, best % 4, bh)
    }

    fun decodeAs(w: Long, id: Int, maxErr: Int): Match? {
        if (id < 0 || id >= codes.size) return null
        var bh = maxErr + 1; var br = -1
        for (r in 0 until 4) {
            val h = java.lang.Long.bitCount(rotCodes[4 * id + r] xor w)
            if (h < bh) { bh = h; br = r }
        }
        return if (br < 0) null else Match(id, br, bh)
    }

    companion object {
        val TAG36H11 = TagFamily("tag36h11", 6, TAG36H11_CODES, 11, 2)
        val TAG25H9 = TagFamily("tag25h9", 5, TAG25H9_CODES, 9, 1)
        val TAG16H5 = TagFamily("tag16h5", 4, TAG16H5_CODES, 5, 0)
        val ALL = listOf(TAG36H11, TAG25H9, TAG16H5)
        fun byName(n: String): TagFamily = ALL.firstOrNull { it.name == n } ?: TAG36H11
    }
}
