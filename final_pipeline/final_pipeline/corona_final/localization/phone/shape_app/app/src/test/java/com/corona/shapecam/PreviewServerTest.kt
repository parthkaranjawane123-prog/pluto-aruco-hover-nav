package com.corona.shapecam

import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.DataInputStream
import java.io.InputStream
import java.net.Socket

class PreviewServerTest {
    private fun line(inp: InputStream): String {
        val sb = StringBuilder()
        while (true) {
            val c = inp.read()
            if (c < 0 || c == '\n'.code) break
            if (c != '\r'.code) sb.append(c.toChar())
        }
        return sb.toString()
    }

    private fun headers(inp: InputStream): Map<String, String> {
        val h = HashMap<String, String>()
        while (true) {
            val l = line(inp)
            if (l.isEmpty()) return h
            val i = l.indexOf(':')
            if (i > 0) h[l.substring(0, i).lowercase()] = l.substring(i + 1).trim()
        }
    }

    private fun get(port: Int, path: String): Pair<String, ByteArray> = Socket("127.0.0.1", port).use { s ->
        s.getOutputStream().write("GET $path HTTP/1.1\r\nHost: x\r\n\r\n".toByteArray())
        val inp = DataInputStream(s.getInputStream())
        val status = line(inp)
        val h = headers(inp)
        val body = ByteArray(h["content-length"]!!.toInt()).also { inp.readFully(it) }
        status to body
    }

    private fun part(inp: DataInputStream): ByteArray {
        var b = line(inp)
        if (b.isEmpty()) b = line(inp)
        assertEquals("--${PreviewServer.BOUNDARY}", b)
        val h = headers(inp)
        assertEquals("image/jpeg", h["content-type"])
        return ByteArray(h["content-length"]!!.toInt()).also { inp.readFully(it) }
    }

    @Test fun pageStreamAndFrame() {
        val hub = JpegHub()
        var idle: ByteArray? = null
        val srv = PreviewServer(hub) { idle }
        val port = srv.start(0)
        try {
            val (st, page) = get(port, "/")
            assertTrue(st, st.contains("200"))
            assertTrue(String(page).contains("<img src=\"/stream\""))
            assertTrue(get(port, "/nothing").first.contains("404"))
            assertTrue(get(port, "/frame.jpg").first.contains("503"))

            val a = byteArrayOf(1, 2, 3); val b = ByteArray(200_000) { it.toByte() }; val c = byteArrayOf(9)
            hub.publish(a)
            Socket("127.0.0.1", port).use { s ->
                s.getOutputStream().write("GET /stream HTTP/1.1\r\n\r\n".toByteArray())
                val inp = DataInputStream(s.getInputStream())
                assertTrue(line(inp).contains("200"))
                assertTrue(headers(inp)["content-type"]!!.startsWith("multipart/x-mixed-replace"))
                assertArrayEquals(a, part(inp))
                assertEquals(1, srv.viewers.get())
                hub.publish(b)
                assertArrayEquals(b, part(inp))
                idle = c
                assertArrayEquals(c, part(inp))
                idle = null
                hub.publish(a)
                assertArrayEquals(a, part(inp))
            }
            val (st2, one) = get(port, "/frame.jpg")
            assertTrue(st2.contains("200")); assertArrayEquals(a, one)
            hub.publish(c)
            val t0 = System.currentTimeMillis()
            while (srv.viewers.get() != 0 && System.currentTimeMillis() - t0 < 3000) { hub.publish(c); Thread.sleep(20) }
            assertEquals(0, srv.viewers.get())
        } finally {
            srv.stop()
        }
        assertEquals(-1, srv.port)
    }

    @Test fun hubWaitsAndTimesOut() {
        val hub = JpegHub()
        val t0 = System.nanoTime()
        assertEquals(null, hub.next(-1, 100))
        assertTrue((System.nanoTime() - t0) / 1e6 >= 90)
        hub.publish(byteArrayOf(5))
        val (seq, j) = hub.next(-1, 100)!!
        assertArrayEquals(byteArrayOf(5), j)
        assertEquals(null, hub.next(seq, 50))
        Thread { Thread.sleep(50); hub.publish(byteArrayOf(6)) }.start()
        assertArrayEquals(byteArrayOf(6), hub.next(seq, 2000)!!.second)
    }
}
