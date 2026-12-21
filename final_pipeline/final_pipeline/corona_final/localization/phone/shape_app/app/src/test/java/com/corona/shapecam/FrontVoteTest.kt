package com.corona.shapecam

import com.corona.shapecam.vision.Gray
import com.corona.shapecam.vision.frontVote
import com.corona.shapecam.vision.voteMargin
import org.json.JSONArray
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Test
import java.util.Base64

class FrontVoteTest {
    @Test fun matchesPython() {
        val txt = javaClass.classLoader!!.getResource("vote/cases.json")!!.readText()
        val cases = JSONArray(txt)
        for (i in 0 until cases.length()) {
            val c = cases.getJSONObject(i)
            val w = c.getInt("w"); val h = c.getInt("h")
            val img = Gray(Base64.getDecoder().decode(c.getString("img")), 0, w, w, h)
            val fold = if (c.isNull("fold")) null else c.getJSONArray("fold").let { Pair(it.getInt(0), it.getDouble(1)) }
            val v = frontVote(img, c.getDouble("cx"), c.getDouble("cy"), c.getDouble("r"), c.getDouble("white"),
                c.getDouble("black"), fold, DoubleArray(0))
            if (c.isNull("vote")) { assertNull("case $i", v); continue }
            assertNotNull("case $i", v)
            val py = c.getJSONArray("vote")
            assertEquals("case $i count", py.length(), v!!.size)
            for (k in 0 until py.length()) {
                assertEquals("case $i score $k", py.getJSONArray(k).getDouble(0), v[k][0], 1e-3)
                assertEquals("case $i bearing $k", 0.0, Math.IEEEremainder(py.getJSONArray(k).getDouble(1) - v[k][1], 2 * Math.PI), 1e-4)
            }
            assertEquals("case $i margin", c.getDouble("margin"), voteMargin(v), 1e-3)
            assertEquals("case $i front", 0.0, Math.IEEEremainder(v[0][1] - c.getDouble("yaw"), 2 * Math.PI), 0.05)
        }
    }
}
