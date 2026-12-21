package com.corona.shapecam

import android.content.ContentValues
import android.content.Context
import android.content.Intent
import android.net.Uri
import android.provider.MediaStore

object BoardPdf {
    const val NAME = "shapecam_calib_board_A4.pdf"

    fun save(c: Context): Uri {
        val r = c.contentResolver
        val coll = MediaStore.Downloads.EXTERNAL_CONTENT_URI
        r.query(coll, arrayOf(MediaStore.MediaColumns._ID), "${MediaStore.MediaColumns.DISPLAY_NAME} = ?", arrayOf(NAME), null)?.use {
            if (it.moveToFirst()) return Uri.withAppendedPath(coll, it.getLong(0).toString())
        }
        val v = ContentValues().apply {
            put(MediaStore.MediaColumns.DISPLAY_NAME, NAME)
            put(MediaStore.MediaColumns.MIME_TYPE, "application/pdf")
            put(MediaStore.MediaColumns.IS_PENDING, 1)
        }
        val uri = r.insert(coll, v) ?: throw IllegalStateException("could not create the file in Downloads")
        r.openOutputStream(uri)!!.use { out -> c.assets.open("calib_board_A4.pdf").use { it.copyTo(out) } }
        r.update(uri, ContentValues().apply { put(MediaStore.MediaColumns.IS_PENDING, 0) }, null, null)
        return uri
    }

    fun saveAndOpen(c: Context): String {
        val uri = save(c)
        val view = Intent(Intent.ACTION_VIEW).setDataAndType(uri, "application/pdf")
            .addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION or Intent.FLAG_ACTIVITY_NEW_TASK)
        return try {
            c.startActivity(view); "Board PDF in Downloads ($NAME). Print at 100 %."
        } catch (e: Exception) {
            "Board PDF saved to Downloads ($NAME); no PDF viewer to open it."
        }
    }
}
