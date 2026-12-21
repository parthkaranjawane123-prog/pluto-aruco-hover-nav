package com.corona.shapecam

import android.content.Context

data class Prefs(
    val host: String = "192.168.1.100",
    val port: Int = 8766,
    val fleetOn: Boolean = false,
    val fleetIds: Set<Int> = setOf(0, 1, 2, 3),
    val markerMm: Double = 76.0,
    val camHeightM: Double = 3.0,
    val hfovDeg: Double = 70.0,
    val exposureMs: Double = 6.0,
    val iso: Int = 800,
    val minDistM: Double = 0.5,
    val maxDistM: Double = 4.5,
    val colourCheck: Boolean = true,
    val levelGravity: Boolean = false,
    val widestLens: Boolean = false,
    val fps: Int = 30,
    val pipeline: String = "shape",
    val yawVote: Boolean = true,
    val tagFamily: String = "tag36h11",
    val tagMm: Double = 60.0,
) {
    val apriltag: Boolean get() = pipeline == "apriltag"

    val fleet: Set<Int> get() = if (fleetOn) fleetIds else emptySet()

    fun save(c: Context) {
        c.getSharedPreferences(NAME, Context.MODE_PRIVATE).edit()
            .putString("host", host).putInt("port", port)
            .putBoolean("fleet_on", fleetOn).putString("fleet_ids", fleetIds.sorted().joinToString(","))
            .putFloat("marker_mm", markerMm.toFloat()).putFloat("cam_height", camHeightM.toFloat())
            .putFloat("hfov", hfovDeg.toFloat()).putFloat("exposure_ms", exposureMs.toFloat()).putInt("iso", iso)
            .putFloat("min_dist", minDistM.toFloat()).putFloat("max_dist", maxDistM.toFloat())
            .putBoolean("colour", colourCheck).putInt("fps", fps).putBoolean("level2", levelGravity).putBoolean("widest", widestLens)
            .putString("pipeline", pipeline).putBoolean("yaw_vote", yawVote).putString("tag_family", tagFamily)
            .putFloat("tag_mm", tagMm.toFloat())
            .apply()
    }

    companion object {
        private const val NAME = "shapecam"
        fun load(c: Context): Prefs {
            val p = c.getSharedPreferences(NAME, Context.MODE_PRIVATE)
            val d = Prefs()
            return Prefs(
                host = p.getString("host", d.host) ?: d.host,
                port = p.getInt("port", d.port),
                fleetOn = p.getBoolean("fleet_on", d.fleetOn),
                fleetIds = (p.getString("fleet_ids", null)?.split(",")?.mapNotNull { it.trim().toIntOrNull() }?.toSet()) ?: d.fleetIds,
                markerMm = p.getFloat("marker_mm", d.markerMm.toFloat()).toDouble(),
                camHeightM = p.getFloat("cam_height", d.camHeightM.toFloat()).toDouble(),
                hfovDeg = p.getFloat("hfov", d.hfovDeg.toFloat()).toDouble(),
                exposureMs = p.getFloat("exposure_ms", d.exposureMs.toFloat()).toDouble(),
                iso = p.getInt("iso", d.iso),
                minDistM = p.getFloat("min_dist", d.minDistM.toFloat()).toDouble(),
                maxDistM = p.getFloat("max_dist", d.maxDistM.toFloat()).toDouble(),
                colourCheck = p.getBoolean("colour", d.colourCheck),
                levelGravity = false,
                widestLens = false,
                fps = p.getInt("fps", d.fps).let { if (it == 60) 60 else 30 },
                pipeline = if (p.getString("pipeline", d.pipeline) == "apriltag") "apriltag" else "shape",
                yawVote = p.getBoolean("yaw_vote", d.yawVote),
                tagFamily = p.getString("tag_family", d.tagFamily) ?: d.tagFamily,
                tagMm = p.getFloat("tag_mm", d.tagMm.toFloat()).toDouble(),
            )
        }
    }
}

data class TrajPrefs(
    val host: String = "",
    val port: Int = 8771,
    val rateHz: Int = 30,
    val drones: Int = 4,
    val params: com.corona.shapecam.traj.TrajParams = com.corona.shapecam.traj.TrajParams(),
) {
    fun save(c: Context) {
        val p = params
        c.getSharedPreferences(NAME, Context.MODE_PRIVATE).edit()
            .putInt("sp_port", port).putInt("sp_rate", rateHz).putInt("t_drones", drones)
            .putString("t_formation", p.formation.name)
            .putString("t_cx", (p.cx).toString()).putString("t_cy", (p.cy).toString()).putString("t_height", (p.height).toString())
            .putString("t_heading", (p.headingDeg).toString()).putString("t_spacing", (p.spacing).toString())
            .putString("t_phase_step", p.phaseStepDeg?.toString() ?: "")
            .putString("t_radius", (p.radius).toString()).putString("t_start_angle", (p.startAngleDeg).toString()).putInt("t_crests", p.crests)
            .putString("t_amp", (p.amplitude).toString()).putString("t_freq", (p.freqHz).toString()).putString("t_cycles", (p.cycles).toString())
            .putString("t_ramp", (p.rampCycles).toString()).putString("t_hold", (p.holdS).toString()).putString("t_yaw", (p.yawDeg).toString())
            .apply()
    }

    companion object {
        private const val NAME = "shapecam"
        fun load(c: Context, poseHost: String): TrajPrefs {
            val s = c.getSharedPreferences(NAME, Context.MODE_PRIVATE)
            val d = com.corona.shapecam.traj.TrajParams()
            fun f(k: String, v: Double) = s.getString(k, null)?.toDoubleOrNull() ?: v
            val step = s.getString("t_phase_step", null)?.toDoubleOrNull()
            return TrajPrefs(
                host = poseHost,
                port = s.getInt("sp_port", 8771),
                rateHz = if (s.getInt("sp_rate", 30) == 60) 60 else 30,
                drones = s.getInt("t_drones", 4).coerceIn(1, 10),
                params = com.corona.shapecam.traj.TrajParams(
                    formation = runCatching { com.corona.shapecam.traj.Formation.valueOf(s.getString("t_formation", "LINE")!!) }
                        .getOrDefault(com.corona.shapecam.traj.Formation.LINE),
                    cx = f("t_cx", d.cx), cy = f("t_cy", d.cy), height = f("t_height", d.height),
                    headingDeg = f("t_heading", d.headingDeg), spacing = f("t_spacing", d.spacing),
                    phaseStepDeg = step,
                    radius = f("t_radius", d.radius), startAngleDeg = f("t_start_angle", d.startAngleDeg),
                    crests = s.getInt("t_crests", d.crests),
                    amplitude = f("t_amp", d.amplitude), freqHz = f("t_freq", d.freqHz), cycles = f("t_cycles", d.cycles),
                    rampCycles = f("t_ramp", d.rampCycles), holdS = f("t_hold", d.holdS), yawDeg = f("t_yaw", d.yawDeg),
                ),
            )
        }
    }
}
