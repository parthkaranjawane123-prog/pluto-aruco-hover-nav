package com.corona.shapecam

import com.corona.shapecam.vision.Settings
import com.corona.shapecam.vision.forFps
import org.junit.Assert.assertEquals
import org.junit.Test

class FpsSettingsTest {
    @Test fun thirtyIsTheReference() {
        assertEquals(Settings(), Settings().forFps(30.0))
    }

    @Test fun sixtyKeepsTimesNotCounts() {
        val a = Settings(fleet = setOf(1, 2))
        val b = a.forFps(60.0)
        assertEquals(60.0, b.fps, 0.0)
        assertEquals(2 * a.vetoFrames, b.vetoFrames)
        assertEquals(2 * a.vetoVerify, b.vetoVerify)
        assertEquals(2 * a.ghostFrames, b.ghostFrames)
        assertEquals(2 * a.lockTimeout, b.lockTimeout)
        assertEquals(a.lockVotes, b.lockVotes); assertEquals(a.lockFast, b.lockFast)
        assertEquals(a.confirmHits, b.confirmHits); assertEquals(a.dotConfirm, b.dotConfirm)
        assertEquals(a.fleet, b.fleet)
    }

    @Test fun prefsDefaultIs30() {
        assertEquals(30, Prefs().fps)
    }
}
