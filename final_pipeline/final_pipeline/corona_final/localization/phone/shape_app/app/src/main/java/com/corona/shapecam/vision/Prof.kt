package com.corona.shapecam.vision

object Prof {
    @JvmField var on = false
    val names = arrayOf("threshold", "findContours", "contourWrap", "gray_of", "resize", "holes", "dotCand", "darkBlobs",
        "inkInside", "sideFit", "classify", "locate", "frontVote")
    val ns = LongArray(names.size)
    val calls = LongArray(names.size)
    const val THRESH = 0; const val FIND = 1; const val WRAP = 2; const val GRAYOF = 3; const val RESIZE = 4
    const val HOLES = 5; const val DOTC = 6; const val BLOBS = 7; const val INK = 8; const val SIDE = 9
    const val CLASSIFY = 10; const val LOCATE = 11; const val VOTE = 12

    inline fun <T> t(i: Int, f: () -> T): T {
        if (!on) return f()
        val t0 = System.nanoTime()
        val r = f()
        ns[i] += System.nanoTime() - t0; calls[i]++
        return r
    }

    fun reset() { ns.fill(0); calls.fill(0) }

    fun report(frames: Int): String = names.indices.joinToString(", ", "{", "}") {
        "\"${names[it]}\": [${"%.3f".format(ns[it] / 1e6 / frames)}, ${"%.1f".format(calls[it].toDouble() / frames)}]"
    }
}
