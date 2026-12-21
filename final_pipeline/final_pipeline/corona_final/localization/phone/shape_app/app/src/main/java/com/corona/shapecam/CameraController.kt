package com.corona.shapecam

import android.annotation.SuppressLint
import android.content.Context
import android.graphics.ImageFormat
import android.hardware.camera2.CameraCaptureSession
import android.hardware.camera2.CameraCharacteristics
import android.hardware.camera2.CameraDevice
import android.hardware.camera2.CameraManager
import android.hardware.camera2.CameraMetadata
import android.hardware.camera2.CaptureRequest
import android.hardware.camera2.params.OutputConfiguration
import android.hardware.camera2.params.SessionConfiguration
import android.media.Image
import android.media.ImageReader
import android.os.Handler
import android.os.HandlerThread
import android.os.Process
import android.util.Range
import java.util.concurrent.Executor
import kotlin.math.roundToLong

fun backCameraId(manager: CameraManager): String = manager.cameraIdList.firstOrNull {
    manager.getCameraCharacteristics(it).get(CameraCharacteristics.LENS_FACING) == CameraCharacteristics.LENS_FACING_BACK
} ?: manager.cameraIdList.first()

fun fovDeg(fx: Double, fy: Double, arrW: Double, arrH: Double, w: Int, h: Int): DoubleArray {
    val cropW: Double; val cropH: Double
    if (arrW / arrH > w.toDouble() / h) { cropH = arrH; cropW = arrH * w / h } else { cropW = arrW; cropH = arrW * h / w }
    return doubleArrayOf(Math.toDegrees(2 * Math.atan(cropW / 2 / fx)), Math.toDegrees(2 * Math.atan(cropH / 2 / fy)))
}

class CamChoice(val id: String, val main: Boolean, val w: Int, val h: Int, val hfovDeg: Double, val vfovDeg: Double) {
    val area get() = 4 * Math.tan(Math.toRadians(hfovDeg / 2)) * Math.tan(Math.toRadians(vfovDeg / 2))
    val label get() = (if (main) "main lens" else "wide lens (camera $id)") + ", %.0f x %.0f deg".format(hfovDeg, vfovDeg)
}

fun streamSize(manager: CameraManager, id: String, fps: Int): IntArray? = try {
    val map = manager.getCameraCharacteristics(id).get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP)
    val sizes = map?.getOutputSizes(ImageFormat.YUV_420_888)?.toSet() ?: emptySet()
    listOf(1920 to 1080).map { android.util.Size(it.first, it.second) }.firstOrNull {
        it in sizes && map!!.getOutputMinFrameDuration(ImageFormat.YUV_420_888, it) <= 1e9 / fps + 1e5
    }?.let { intArrayOf(it.width, it.height) }
} catch (e: Exception) { null }

fun cameraFov(manager: CameraManager, id: String, w: Int, h: Int): DoubleArray? = try {
    val ch = manager.getCameraCharacteristics(id)
    val arr = ch.get(CameraCharacteristics.SENSOR_INFO_PRE_CORRECTION_ACTIVE_ARRAY_SIZE) ?: ch.get(CameraCharacteristics.SENSOR_INFO_ACTIVE_ARRAY_SIZE)
    val ic = ch.get(CameraCharacteristics.LENS_INTRINSIC_CALIBRATION)
    if (arr == null) null
    else if (ic != null && ic.size >= 2 && ic[0] > 0f && ic[1] > 0f)
        fovDeg(ic[0].toDouble(), ic[1].toDouble(), arr.width().toDouble(), arr.height().toDouble(), w, h)
    else {
        val f = ch.get(CameraCharacteristics.LENS_INFO_AVAILABLE_FOCAL_LENGTHS)?.firstOrNull()
        val phys = ch.get(CameraCharacteristics.SENSOR_INFO_PHYSICAL_SIZE)
        val px = ch.get(CameraCharacteristics.SENSOR_INFO_PIXEL_ARRAY_SIZE)
        if (f == null || phys == null || px == null) null
        else { val fx = f / phys.width * px.width; val fy = f / phys.height * px.height
            fovDeg(fx.toDouble(), fy.toDouble(), arr.width().toDouble(), arr.height().toDouble(), w, h) }
    }
} catch (e: Exception) { null }

fun pickCamera(manager: CameraManager, fps: Int, widest: Boolean): CamChoice? {
    val main = try { backCameraId(manager) } catch (e: Exception) { return null }
    fun choice(id: String): CamChoice? {
        val sz = streamSize(manager, id, fps) ?: return null
        val fov = cameraFov(manager, id, sz[0], sz[1]) ?: doubleArrayOf(70.0, 70.0 * sz[1] / sz[0])
        return CamChoice(id, id == main, sz[0], sz[1], fov[0], fov[1])
    }
    val mainChoice = choice(main) ?: run { val f = cameraFov(manager, main, 1920, 1080) ?: doubleArrayOf(70.0, 39.4)
        CamChoice(main, true, 1920, 1080, f[0], f[1]) }
    if (!widest) return mainChoice
    val backs = try {
        manager.cameraIdList.filter { manager.getCameraCharacteristics(it).get(CameraCharacteristics.LENS_FACING) == CameraCharacteristics.LENS_FACING_BACK }
    } catch (e: Exception) { listOf(main) }
    return backs.mapNotNull { choice(it) }.maxByOrNull { it.area }?.takeIf { it.area > mainChoice.area * 1.01 } ?: mainChoice
}

data class CamConfig(
    val fps: Int = 30,
    val cameraId: String = "0",
    val label: String = "",
    val width: Int = 1920,
    val height: Int = 1440,
    val exposureMs: Double = 6.0,
    val iso: Int = 800,
    val focusM: Double = 3.0,
    val autoExposure: Boolean = false,
)

fun camConfig(c: CamChoice, p: Prefs) = CamConfig(fps = p.fps, cameraId = c.id, label = c.label, width = c.w, height = c.h,
    exposureMs = p.exposureMs, iso = p.iso, focusM = p.camHeightM)

class CameraController(
    context: Context,
    private val onImage: (Image) -> Unit,
    private val onError: (String) -> Unit,
) {
    val manager = context.getSystemService(Context.CAMERA_SERVICE) as CameraManager
    private val camThread = HandlerThread("camera").apply { start() }
    private val camHandler = Handler(camThread.looper)
    private val trackThread = HandlerThread("tracker", Process.THREAD_PRIORITY_URGENT_DISPLAY).apply { start() }
    private val trackHandler = Handler(trackThread.looper)
    private val executor = Executor { camHandler.post(it) }
    private var device: CameraDevice? = null
    private var session: CameraCaptureSession? = null
    private var reader: ImageReader? = null

    @Volatile var info: String = ""
        private set

    fun sensorRotation(id: String): Int = try {
        manager.getCameraCharacteristics(id).get(CameraCharacteristics.SENSOR_ORIENTATION) ?: 0
    } catch (e: Exception) { 0 }

    @SuppressLint("MissingPermission")
    fun open(cfg: CamConfig) {
        camHandler.post {
            closeInternal()
            try {
                val id = cfg.cameraId
                val ch = manager.getCameraCharacteristics(id)
                manager.openCamera(id, executor, object : CameraDevice.StateCallback() {
                    override fun onOpened(d: CameraDevice) { device = d; startSession(d, ch, cfg) }
                    override fun onDisconnected(d: CameraDevice) { d.close(); device = null; onError("camera disconnected") }
                    override fun onError(d: CameraDevice, error: Int) { d.close(); device = null; onError("camera error $error") }
                })
            } catch (e: Exception) {
                onError("open camera: ${e.message}")
            }
        }
    }

    fun close() { camHandler.post { closeInternal() } }

    fun shutdown() {
        camHandler.post { closeInternal(); camThread.quitSafely(); trackThread.quitSafely() }
    }

    private fun closeInternal() {
        try { session?.close() } catch (_: Exception) {}
        try { device?.close() } catch (_: Exception) {}
        try { reader?.close() } catch (_: Exception) {}
        session = null; device = null; reader = null
    }

    private fun startSession(d: CameraDevice, ch: CameraCharacteristics, cfg: CamConfig) {
        val r = ImageReader.newInstance(cfg.width, cfg.height, ImageFormat.YUV_420_888, 3)
        reader = r
        r.setOnImageAvailableListener({ rd ->
            val img = try { rd.acquireLatestImage() } catch (e: Exception) { null } ?: return@setOnImageAvailableListener
            try { onImage(img) } catch (e: Exception) { onError("tracker: ${e.message}") } finally { img.close() }
        }, trackHandler)
        val sc = SessionConfiguration(SessionConfiguration.SESSION_REGULAR, listOf(OutputConfiguration(r.surface)), executor,
            object : CameraCaptureSession.StateCallback() {
                override fun onConfigured(s: CameraCaptureSession) {
                    session = s
                    try { s.setRepeatingRequest(buildRequest(d, ch, r, cfg), null, camHandler) }
                    catch (e: Exception) { onError("start capture: ${e.message}") }
                }
                override fun onConfigureFailed(s: CameraCaptureSession) { onError("session configure failed for ${cfg.width}x${cfg.height}") }
            })
        d.createCaptureSession(sc)
    }

    private fun buildRequest(d: CameraDevice, ch: CameraCharacteristics, r: ImageReader, cfg: CamConfig): CaptureRequest {
        val b = d.createCaptureRequest(CameraDevice.TEMPLATE_RECORD)
        b.addTarget(r.surface)
        val caps = ch.get(CameraCharacteristics.REQUEST_AVAILABLE_CAPABILITIES)?.toSet() ?: emptySet()
        val manual = CameraMetadata.REQUEST_AVAILABLE_CAPABILITIES_MANUAL_SENSOR in caps
        val notes = ArrayList<String>()
        val map = ch.get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP)
        val minDur = map?.getOutputMinFrameDuration(ImageFormat.YUV_420_888, android.util.Size(cfg.width, cfg.height)) ?: 0L
        val ranges = ch.get(CameraCharacteristics.CONTROL_AE_AVAILABLE_TARGET_FPS_RANGES)?.toList() ?: emptyList()
        if (minDur > 0 && minDur > 1e9 / cfg.fps + 1e5)
            notes.add("%d fps not available at %dx%d (max %.0f)".format(cfg.fps, cfg.width, cfg.height, 1e9 / minDur))
        if (ranges.isNotEmpty() && ranges.none { it.lower == cfg.fps && it.upper == cfg.fps })
            notes.add("no fixed %d fps range".format(cfg.fps))
        b.set(CaptureRequest.CONTROL_MODE, CameraMetadata.CONTROL_MODE_AUTO)
        if (manual && !cfg.autoExposure) {
            var exp = (cfg.exposureMs * 1e6).roundToLong()
            ch.get(CameraCharacteristics.SENSOR_INFO_EXPOSURE_TIME_RANGE)?.let { exp = exp.coerceIn(it.lower, it.upper) }
            var iso = cfg.iso
            ch.get(CameraCharacteristics.SENSOR_INFO_SENSITIVITY_RANGE)?.let { iso = iso.coerceIn(it.lower, it.upper) }
            b.set(CaptureRequest.CONTROL_AE_MODE, CameraMetadata.CONTROL_AE_MODE_OFF)
            b.set(CaptureRequest.SENSOR_EXPOSURE_TIME, exp)
            b.set(CaptureRequest.SENSOR_SENSITIVITY, iso)
            b.set(CaptureRequest.SENSOR_FRAME_DURATION, (1e9 / cfg.fps).roundToLong())
            b.set(CaptureRequest.CONTROL_AE_TARGET_FPS_RANGE, Range(cfg.fps, cfg.fps))
            notes.add("manual %.1f ms ISO %d".format(exp / 1e6, iso))
        } else {
            b.set(CaptureRequest.CONTROL_AE_MODE, CameraMetadata.CONTROL_AE_MODE_ON)
            b.set(CaptureRequest.CONTROL_AE_TARGET_FPS_RANGE, Range(cfg.fps, cfg.fps))
            notes.add("auto exposure (no manual sensor)")
        }
        val minFocus = ch.get(CameraCharacteristics.LENS_INFO_MINIMUM_FOCUS_DISTANCE) ?: 0f
        b.set(CaptureRequest.CONTROL_AF_MODE, CameraMetadata.CONTROL_AF_MODE_OFF)
        if (minFocus > 0f) b.set(CaptureRequest.LENS_FOCUS_DISTANCE, (1.0 / cfg.focusM).toFloat().coerceIn(0f, minFocus))
        b.set(CaptureRequest.CONTROL_AWB_MODE, CameraMetadata.CONTROL_AWB_MODE_AUTO)
        val ois = ch.get(CameraCharacteristics.LENS_INFO_AVAILABLE_OPTICAL_STABILIZATION)?.toSet() ?: emptySet()
        if (CameraMetadata.LENS_OPTICAL_STABILIZATION_MODE_OFF in ois)
            b.set(CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE, CameraMetadata.LENS_OPTICAL_STABILIZATION_MODE_OFF)
        b.set(CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE, CameraMetadata.CONTROL_VIDEO_STABILIZATION_MODE_OFF)
        val edges = ch.get(CameraCharacteristics.EDGE_AVAILABLE_EDGE_MODES)?.toSet() ?: emptySet()
        if (CameraMetadata.EDGE_MODE_OFF in edges) b.set(CaptureRequest.EDGE_MODE, CameraMetadata.EDGE_MODE_OFF)
        val nr = ch.get(CameraCharacteristics.NOISE_REDUCTION_AVAILABLE_NOISE_REDUCTION_MODES)?.toSet() ?: emptySet()
        if (CameraMetadata.NOISE_REDUCTION_MODE_FAST in nr) b.set(CaptureRequest.NOISE_REDUCTION_MODE, CameraMetadata.NOISE_REDUCTION_MODE_FAST)
        val dist = ch.get(CameraCharacteristics.DISTORTION_CORRECTION_AVAILABLE_MODES)?.toSet() ?: emptySet()
        if (CameraMetadata.DISTORTION_CORRECTION_MODE_OFF in dist)
            b.set(CaptureRequest.DISTORTION_CORRECTION_MODE, CameraMetadata.DISTORTION_CORRECTION_MODE_OFF)
        info = (if (cfg.label.isNotEmpty()) cfg.label + ", " else "") + "${cfg.width}x${cfg.height} @${cfg.fps}, " + notes.joinToString(", ")
        return b.build()
    }
}

fun factoryCalib(manager: CameraManager, cameraId: String, w: Int, h: Int): CalibImport.Calib? {
    val ch = try { manager.getCameraCharacteristics(cameraId) } catch (e: Exception) { return null }
    val ic = ch.get(CameraCharacteristics.LENS_INTRINSIC_CALIBRATION) ?: return null
    if (ic.size < 4 || ic[0] <= 0f || ic[1] <= 0f) return null
    val arr = ch.get(CameraCharacteristics.SENSOR_INFO_PRE_CORRECTION_ACTIVE_ARRAY_SIZE)
        ?: ch.get(CameraCharacteristics.SENSOR_INFO_ACTIVE_ARRAY_SIZE) ?: return null
    val aw = arr.width().toDouble(); val ah = arr.height().toDouble()
    val cropW: Double; val cropH: Double
    if (aw / ah > w.toDouble() / h) { cropH = ah; cropW = ah * w / h } else { cropW = aw; cropH = aw * h / w }
    val ox = (aw - cropW) / 2; val oy = (ah - cropH) / 2
    val s = w / cropW
    val k = doubleArrayOf(ic[0] * s, ic[4] * s, (ic[2] - ox) * s, 0.0, ic[1] * s, (ic[3] - oy) * s, 0.0, 0.0, 1.0)
    val d = ch.get(CameraCharacteristics.LENS_DISTORTION)
    val dist = if (d != null && d.size >= 5) doubleArrayOf(d[0].toDouble(), d[1].toDouble(), d[3].toDouble(), d[4].toDouble(), d[2].toDouble())
        else DoubleArray(5)
    return CalibImport.Calib(K = k, D = dist, model = "standard", size = intArrayOf(w, h), device = "factory (nominal)")
}
