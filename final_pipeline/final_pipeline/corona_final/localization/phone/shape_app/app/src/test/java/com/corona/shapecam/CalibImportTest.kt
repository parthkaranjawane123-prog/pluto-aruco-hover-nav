package com.corona.shapecam

import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Assert.fail
import org.junit.Test

class CalibImportTest {
    private val K = doubleArrayOf(1450.5, 0.0, 960.25, 0.0, 1449.75, 540.5, 0.0, 0.0, 1.0)
    private val D5 = doubleArrayOf(0.16, -0.58, 0.0002, -0.0004, 0.6)

    private fun load(name: String): CalibImport.Calib {
        val s = javaClass.classLoader!!.getResourceAsStream("calib/$name") ?: error("missing fixture $name")
        return s.use { CalibImport.read(name, it) }
    }

    private fun bad(name: String, why: String) {
        try { load(name); fail("$name should be rejected ($why)") } catch (_: CalibImport.BadFile) {}
    }

    @Test fun phoneCalibFromCalibPhone() {
        for (f in listOf("phone_calib.npz", "phone_calib_compressed.npz")) {
            val c = load(f)
            assertArrayEquals(K, c.K, 1e-12)
            assertArrayEquals(D5, c.D, 1e-12)
            assertEquals("standard", c.model)
            assertArrayEquals(intArrayOf(1920, 1080), c.size)
            assertEquals("motorola moto g57 power", c.device)
            assertEquals(60, c.fps)
            assertTrue(c.hasLens); assertFalse(c.hasFloor)
        }
    }

    @Test fun otherLensModels() {
        val r = load("rational.npz")
        assertEquals("rational", r.model); assertEquals(8, r.D!!.size); assertEquals(0.08, r.D!![7], 1e-12)
        val f = load("fisheye.npz")
        assertEquals("fisheye", f.model); assertEquals(4, f.D!!.size)
        val d = load("d455_style.npz")
        assertArrayEquals(intArrayOf(1280, 800), d.size)
        assertArrayEquals(D5, d.D, 1e-12)
        assertNull(d.device)
    }

    @Test fun floorPoseOnly() {
        val c = load("floor_pose.npz")
        assertTrue(c.hasFloor); assertFalse(c.hasLens)
        assertArrayEquals(doubleArrayOf(0.12, -0.05, 2.91), c.camPos, 1e-12)
        assertEquals(-0.9998, c.Rwc!![4], 1e-12)
    }

    @Test fun fortranOrderIsTransposed() {
        assertArrayEquals(K, load("fortran.npz").K, 1e-12)
    }

    @Test fun calibJsonAndRoundTrip() {
        val c = load("calib.json")
        assertArrayEquals(K, c.K, 1e-12); assertArrayEquals(D5, c.D, 1e-12)
        assertTrue(c.hasFloor); assertEquals("motorola moto g57 power", c.device); assertEquals(60, c.fps)
        val back = CalibImport.fromJsonText(CalibImport.toJson(c))
        assertArrayEquals(K, back.K, 1e-12); assertArrayEquals(c.Rwc, back.Rwc, 1e-12)
        assertArrayEquals(c.camPos, back.camPos, 1e-12); assertEquals("standard", back.model)
        assertArrayEquals(intArrayOf(1920, 1080), back.size)
    }

    @Test fun lensThenFloorMerge() {
        val m = CalibImport.merge(CalibImport.merge(null, load("phone_calib.npz")), load("floor_pose.npz"))
        assertTrue(m.hasLens && m.hasFloor)
        assertArrayEquals(K, m.K, 1e-12)
        val m2 = CalibImport.merge(m, load("rational.npz"))
        assertEquals("rational", m2.model); assertTrue(m2.hasFloor)
    }

    @Test fun rejectsWhatIsNotACalibration() {
        bad("bad_k.npz", "fx = 0")
        bad("views_only.npz", "no K / D (capture views file)")
        try { CalibImport.read("x.txt", "hello".byteInputStream()); fail() } catch (_: CalibImport.BadFile) {}
    }
}
