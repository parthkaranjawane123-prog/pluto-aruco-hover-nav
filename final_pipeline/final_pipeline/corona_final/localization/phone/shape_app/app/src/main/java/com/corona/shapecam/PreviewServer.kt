package com.corona.shapecam

import java.io.BufferedOutputStream
import java.io.BufferedReader
import java.io.IOException
import java.io.InputStreamReader
import java.io.OutputStream
import java.net.InetSocketAddress
import java.net.ServerSocket
import java.net.Socket
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicInteger
import java.util.concurrent.locks.ReentrantLock
import kotlin.concurrent.withLock

class JpegHub {
    private val lock = ReentrantLock()
    private val fresh = lock.newCondition()
    private var jpeg: ByteArray? = null
    private var seq = 0L

    fun publish(b: ByteArray) = lock.withLock { jpeg = b; seq++; fresh.signalAll() }

    fun next(after: Long, ms: Long): Pair<Long, ByteArray>? = lock.withLock {
        var left = TimeUnit.MILLISECONDS.toNanos(ms)
        while (jpeg == null || seq == after) {
            if (left <= 0) return null
            left = fresh.awaitNanos(left)
        }
        seq to jpeg!!
    }

    fun latest(): ByteArray? = lock.withLock { jpeg }
}

class PreviewServer(private val hub: JpegHub, private val idle: () -> ByteArray?) {
    @Volatile private var server: ServerSocket? = null
    val viewers = AtomicInteger(0)
    val port: Int get() = server?.localPort ?: -1

    fun start(port: Int): Int {
        for (p in if (port == 0) listOf(0) else (port until port + 10)) {
            val s = ServerSocket()
            try { s.reuseAddress = true; s.bind(InetSocketAddress(p)); server = s; break }
            catch (e: IOException) { s.close() }
        }
        val s = server ?: throw IOException("no free port from $port")
        Thread({ accept(s) }, "preview-http").apply { isDaemon = true }.start()
        return s.localPort
    }

    fun stop() { val s = server; server = null; try { s?.close() } catch (_: IOException) {} }

    private fun accept(s: ServerSocket) {
        while (!s.isClosed) {
            val c = try { s.accept() } catch (e: IOException) { break }
            Thread({ serve(c) }, "preview-viewer").apply { isDaemon = true }.start()
        }
    }

    private fun serve(c: Socket) = c.use {
        try {
            c.soTimeout = 5000
            c.tcpNoDelay = true
            val inp = BufferedReader(InputStreamReader(c.getInputStream(), Charsets.US_ASCII))
            val request = inp.readLine() ?: return
            while (true) { val h = inp.readLine() ?: break; if (h.isEmpty()) break }
            val path = request.split(' ').getOrNull(1)?.substringBefore('?') ?: "/"
            val out = BufferedOutputStream(c.getOutputStream(), 1 shl 16)
            when (path) {
                "/", "/index.html" -> reply(out, "200 OK", "text/html; charset=utf-8", PAGE.toByteArray())
                "/stream" -> stream(c, out)
                "/frame.jpg" -> {
                    val j = idle() ?: hub.latest()
                    if (j == null) reply(out, "503 Service Unavailable", "text/plain", "no picture yet\n".toByteArray())
                    else reply(out, "200 OK", "image/jpeg", j)
                }
                else -> reply(out, "404 Not Found", "text/plain", "not found\n".toByteArray())
            }
        } catch (_: IOException) {
        }
    }

    private fun reply(out: OutputStream, status: String, type: String, body: ByteArray) {
        out.write(("HTTP/1.0 $status\r\nContent-Type: $type\r\nContent-Length: ${body.size}\r\n" +
            "Cache-Control: no-cache, no-store\r\nConnection: close\r\n\r\n").toByteArray())
        out.write(body)
        out.flush()
    }

    private fun stream(c: Socket, out: OutputStream) {
        c.soTimeout = 0
        out.write(("HTTP/1.0 200 OK\r\nContent-Type: multipart/x-mixed-replace; boundary=$BOUNDARY\r\n" +
            "Cache-Control: no-cache, no-store\r\nPragma: no-cache\r\nConnection: close\r\n\r\n").toByteArray())
        out.flush()
        viewers.incrementAndGet()
        try {
            var seq = -1L
            while (server != null) {
                val n = hub.next(seq, 1000)
                val j = if (n != null) { seq = n.first; n.second } else idle() ?: continue
                out.write("--$BOUNDARY\r\nContent-Type: image/jpeg\r\nContent-Length: ${j.size}\r\n\r\n".toByteArray())
                out.write(j)
                out.write(CRLF)
                out.flush()
            }
        } finally {
            viewers.decrementAndGet()
        }
    }

    companion object {
        const val BOUNDARY = "shapecamframe"
        private val CRLF = "\r\n".toByteArray()
        private const val PAGE = """<!doctype html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>Shape Cam preview</title>
<style>html,body{margin:0;height:100%;background:#000}img{display:block;width:100%;height:100%;object-fit:contain}</style>
</head><body><img src="/stream" alt="Shape Cam preview"></body></html>
"""
    }
}
