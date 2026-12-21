package com.corona.shapecam

import android.graphics.Bitmap
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import java.io.ByteArrayOutputStream
import java.net.Inet4Address
import java.net.NetworkInterface
import java.util.concurrent.ArrayBlockingQueue

object PreviewStream {
    const val PORT = 8080
    private const val QUALITY = 80
    private val hub = JpegHub()
    @Volatile private var server: PreviewServer? = null
    private var encoder: Thread? = null
    private val frames = ArrayBlockingQueue<PreviewFrame>(1)
    @Volatile var outWidth = 1080

    val running: Boolean get() = server != null
    val port: Int get() = server?.port ?: -1
    val viewers: Int get() = server?.viewers?.get() ?: 0
    val wanted: Boolean get() = viewers > 0

    @Synchronized fun start(): Int {
        server?.let { return it.port }
        val s = PreviewServer(hub) { idlePicture() }
        val p = s.start(PORT)
        server = s
        encoder = Thread(::encode, "preview-jpeg").apply { isDaemon = true; start() }
        return p
    }

    @Synchronized fun stop() {
        server?.stop(); server = null
        encoder?.interrupt(); encoder = null
        frames.clear()
    }

    fun offer(f: PreviewFrame) {
        frames.poll()
        frames.offer(f)
    }

    private fun encode() {
        val paints = PreviewPaints()
        val bos = ByteArrayOutputStream(1 shl 17)
        var src: Bitmap? = null
        var out: Bitmap? = null
        try {
            while (!Thread.currentThread().isInterrupted) {
                val f = frames.take()
                src = previewBitmap(f, src)
                val w = outWidth.coerceIn(320, 2560)
                val h = (w.toLong() * f.h / f.w).toInt()
                val o = out?.takeIf { it.width == w && it.height == h } ?: Bitmap.createBitmap(w, h, Bitmap.Config.ARGB_8888)
                out = o
                drawPreview(Canvas(o), w, h, src, f, paints)
                bos.reset()
                o.compress(Bitmap.CompressFormat.JPEG, QUALITY, bos)
                hub.publish(bos.toByteArray())
            }
        } catch (_: InterruptedException) {
        }
    }

    private var idleJpeg: ByteArray? = null
    private var idleWidth = 0

    @Synchronized private fun idlePicture(): ByteArray? {
        if (TrackerService.status?.running == true) return null
        val w = outWidth.coerceIn(320, 2560)
        idleJpeg?.takeIf { idleWidth == w }?.let { return it }
        val h = w * 9 / 16
        val b = Bitmap.createBitmap(w, h, Bitmap.Config.ARGB_8888)
        val c = Canvas(b)
        c.drawColor(Color.BLACK)
        val p = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = 0xFF8A8A8A.toInt(); textSize = 40f; textAlign = Paint.Align.CENTER }
        c.drawText("Shape Cam: not tracking", w / 2f, h / 2f, p)
        val bos = ByteArrayOutputStream()
        b.compress(Bitmap.CompressFormat.JPEG, QUALITY, bos)
        b.recycle()
        idleWidth = w
        return bos.toByteArray().also { idleJpeg = it }
    }

    fun addresses(): List<Pair<String, String>> = try {
        NetworkInterface.getNetworkInterfaces().toList()
            .filter { it.isUp && !it.isLoopback }
            .flatMap { ni -> ni.inetAddresses.toList().filterIsInstance<Inet4Address>().map { ni.name to (it.hostAddress ?: "") } }
            .sortedBy { if (it.first.startsWith("wlan")) 0 else 1 }
    } catch (_: Exception) {
        emptyList()
    }
}
