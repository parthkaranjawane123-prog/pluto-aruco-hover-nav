package com.corona.shapecam

import android.os.SystemClock
import java.net.DatagramPacket
import java.net.DatagramSocket
import java.net.Inet4Address
import java.net.InetAddress
import java.net.InetSocketAddress
import java.net.NetworkInterface

class UdpRoute(private val host: String, private val port: Int) {
    private var sock: DatagramSocket? = null
    private var dest: InetAddress? = null
    private var key = ""
    private var tCheck = -1_000_000L
    @Volatile var label = "no route yet"
        private set
    @Volatile var lastError: String? = null
        private set

    fun send(b: ByteArray): Boolean {
        val now = SystemClock.elapsedRealtime()
        if (now - tCheck >= 1000) { tCheck = now; update() }
        val s = sock ?: return false
        val d = dest ?: return false
        return try {
            s.send(DatagramPacket(b, b.size, d, port))
            lastError = null
            true
        } catch (e: Exception) {
            lastError = e.message
            tCheck = -1_000_000L
            false
        }
    }

    private fun update() {
        val usb = usbLink()
        val typed = typedAddress()
        val (newKey, newLabel) = when {
            usb != null && typed != null && usb.contains(typed) ->
                "usb-ip ${usb.name} ${typed.hostAddress}" to "USB (${usb.name}) to ${typed.hostAddress}:$port"
            usb != null ->
                "usb-bc ${usb.name} ${usb.broadcast.hostAddress}" to "USB (${usb.name}) broadcast ${usb.broadcast.hostAddress}:$port"
            typed != null -> "wifi ${typed.hostAddress}" to "Wi-Fi to ${typed.hostAddress}:$port"
            else -> "" to "nothing: no USB tethering and no Computer IP"
        }
        if (newKey == key && sock != null) return
        sock?.close(); sock = null; dest = null
        key = newKey; label = newLabel
        if (newKey.isEmpty()) { lastError = "no USB tethering and no Computer IP"; return }
        try {
            if (usb != null) {
                val s = DatagramSocket(null as InetSocketAddress?)
                s.broadcast = true
                s.bind(InetSocketAddress(usb.local, 0))
                sock = s
                dest = if (newKey.startsWith("usb-ip")) typed else usb.broadcast
            } else {
                sock = DatagramSocket()
                dest = typed
            }
        } catch (e: Exception) {
            lastError = "route: ${e.message}"
            sock?.close(); sock = null; dest = null
            key = ""
        }
    }

    private fun typedAddress(): InetAddress? {
        if (host.isBlank()) return null
        return try { InetAddress.getByName(host) as? Inet4Address } catch (_: Exception) { null }
    }

    fun close() { sock?.close(); sock = null }

    class UsbLink(val name: String, val local: Inet4Address, val broadcast: Inet4Address, val prefix: Int) {
        fun contains(a: InetAddress): Boolean {
            if (a !is Inet4Address) return false
            val mask = if (prefix == 0) 0 else -1 shl (32 - prefix)
            return (toInt(a) and mask) == (toInt(local) and mask)
        }
        private fun toInt(a: Inet4Address) = a.address.fold(0) { acc, b -> (acc shl 8) or (b.toInt() and 0xff) }
    }

    companion object {
        private val USB_NAMES = Regex("^(rndis|ncm|usb)\\d+$")

        fun usbLink(): UsbLink? = try {
            NetworkInterface.getNetworkInterfaces()?.toList().orEmpty()
                .filter { USB_NAMES.matches(it.name) && it.isUp }
                .firstNotNullOfOrNull { ni ->
                    ni.interfaceAddresses.firstOrNull { it.address is Inet4Address && it.broadcast is Inet4Address }
                        ?.let { UsbLink(ni.name, it.address as Inet4Address, it.broadcast as Inet4Address, it.networkPrefixLength.toInt()) }
                }
        } catch (_: Exception) { null }
    }
}
