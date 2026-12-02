package com.example.bu03uwbtester

import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.util.UUID

/**
 * Mirror of firmware/main/ble_oob/uwb_oob_protocol.h (project-defined OOB protocol, not a FiRa or
 * Jetpack OOB format). Keep this file in step with the firmware header.
 *
 *  - Multi-byte integers (session_id, ranging_interval_ms, seq, distance_cm) are little-endian.
 *  - Byte arrays (UWB addresses, vendor_id, static_sts_iv) are copied in Android byte order.
 *    UWB addresses are big-endian UwbAddress bytes since Phase 4 (Device Info "C4 0A" = 0xC40A).
 */
object OobProtocol {
    const val DEVICE_NAME = "BU03-UWB-FIRA"

    private fun uuid(short: Int): UUID =
        UUID.fromString(String.format("CD17%04X-FEDE-4BB9-B23B-88E7EA9F38B2", short))

    val SERVICE_UUID: UUID = uuid(0x0001)
    val DEVICE_INFO_UUID: UUID = uuid(0x0002)    // READ, 8 bytes
    val SESSION_CONFIG_UUID: UUID = uuid(0x0003) // WRITE / WRITE_NR, 20 bytes
    val STATUS_UUID: UUID = uuid(0x0004)         // READ + NOTIFY, 12 bytes
    val PHONE_POSE_UUID: UUID = uuid(0x0005)     // WRITE_NR, 12 bytes (SmartCart Step 2)
    val CCCD_UUID: UUID = UUID.fromString("00002902-0000-1000-8000-00805f9b34fb")

    const val CMD_STOP: Int = 0x00
    const val CMD_START_RANGING: Int = 0x01
    const val CMD_START_SNIFF: Int = 0x02

    const val SESSION_CONFIG_LEN = 20
    const val PHONE_POSE_LEN = 12
    const val ANGLE_INVALID: Int = 0x7FFF
    const val HEADING_INVALID: Int = 0xFFFF
    const val DISTANCE_INVALID: Int = 0xFFFF
    const val POSE_FLAG_HEADING_OK: Int = 0x01
    const val MIN_INTERVAL_MS = 60

    class DeviceInfo(
        val firaMajor: Int,
        val firaMinor: Int,
        val deviceRole: Int,
        val supportedConfigIds: Int,
        val channel: Int,
        val uwbAddress: ByteArray, // 2 bytes, big-endian UwbAddress order
        val preambleIndex: Int,
    ) {
        override fun toString(): String =
            "FiRa ${firaMajor}.${firaMinor}, role=$deviceRole, configIds=0x%02X, ch=$channel, preamble=$preambleIndex, addr=%s (0x%s)"
                .format(supportedConfigIds, uwbAddress.hex(), uwbAddress.hex(""))
    }

    fun parseDeviceInfo(b: ByteArray): DeviceInfo? {
        if (b.size < 8) return null
        return DeviceInfo(
            firaMajor = b[0].u(),
            firaMinor = b[1].u(),
            deviceRole = b[2].u(),
            supportedConfigIds = b[3].u(),
            channel = b[4].u(),
            uwbAddress = byteArrayOf(b[5], b[6]),
            preambleIndex = b[7].u(),
        )
    }

    /** Packs uwb_oob_session_config_t (20 bytes). */
    fun packSessionConfig(
        sessionId: Int,
        configId: Int,
        channel: Int,
        preambleIndex: Int,
        controllerAddr: ByteArray, // 2 bytes, UwbAddress order (big-endian)
        vendorId: ByteArray,       // 2 bytes, same bytes as sessionKeyInfo[0..1]
        staticStsIv: ByteArray,    // 6 bytes, same bytes as sessionKeyInfo[2..7]
        intervalMs: Int,
        command: Int,
    ): ByteArray {
        require(controllerAddr.size == 2) { "controller address must be 2 bytes" }
        require(vendorId.size == 2) { "vendorId must be 2 bytes" }
        require(staticStsIv.size == 6) { "staticStsIv must be 6 bytes" }
        val bb = ByteBuffer.allocate(SESSION_CONFIG_LEN).order(ByteOrder.LITTLE_ENDIAN)
        bb.putInt(sessionId)                  // 0..3  LE
        bb.put(configId.toByte())             // 4
        bb.put(channel.toByte())              // 5
        bb.put(preambleIndex.toByte())        // 6
        bb.put(controllerAddr)                // 7..8  as-is
        bb.put(vendorId)                      // 9..10 as-is
        bb.put(staticStsIv)                   // 11..16 as-is
        bb.putShort(intervalMs.toShort())     // 17..18 LE
        bb.put(command.toByte())              // 19
        return bb.array()
    }

    /** Packs uwb_oob_phone_pose_t (12 bytes, little-endian). Angles/heading in 0.1 degree. */
    fun packPhonePose(
        seq: Int,
        distanceCm: Int,
        azimuthDdeg: Int,
        elevationDdeg: Int,
        headingDdeg: Int,
        headingAccuracy: Int,
        flags: Int,
    ): ByteArray {
        val bb = ByteBuffer.allocate(PHONE_POSE_LEN).order(ByteOrder.LITTLE_ENDIAN)
        bb.putShort(seq.toShort())                 // 0..1
        bb.putShort(distanceCm.toShort())          // 2..3
        bb.putShort(azimuthDdeg.toShort())         // 4..5
        bb.putShort(elevationDdeg.toShort())       // 6..7
        bb.putShort(headingDdeg.toShort())         // 8..9
        bb.put(headingAccuracy.toByte())           // 10
        bb.put(flags.toByte())                     // 11
        return bb.array()
    }

    fun stateName(s: Int) = when (s) {
        0 -> "IDLE"
        1 -> "CONFIGURED"
        2 -> "RANGING"
        3 -> "ERROR"
        4 -> "SNIFFING"
        else -> "STATE_$s"
    }

    fun errorName(e: Int) = when (e) {
        0 -> "NONE"
        1 -> "BAD_LENGTH"
        2 -> "BAD_CONFIG_ID"
        3 -> "BAD_CHANNEL"
        4 -> "BAD_PREAMBLE"
        5 -> "BAD_SESSION_ID"
        6 -> "BAD_INTERVAL"
        7 -> "BAD_COMMAND"
        8 -> "BAD_MAC"
        9 -> "BUSY"
        10 -> "RADIO_NOT_READY"
        11 -> "PLL_UNLOCKED"
        else -> "ERR_$e"
    }

    /** ATT status from a refused Session Config write: firmware answers 0x80 + error code. */
    fun attStatusName(status: Int): String = when {
        status == 0 -> "OK"
        status == 0x0D -> "INVALID_ATTRIBUTE_LENGTH (0x0D)"
        status in 0x80..0x9F -> "0x%02X = firmware %s".format(status, errorName(status - 0x80))
        else -> "GATT status 0x%02X".format(status)
    }

    /** Decodes uwb_oob_status_t (12 bytes). */
    fun describeStatus(b: ByteArray): String {
        if (b.size < 12) return "short Status (${b.size} B): ${b.hex()}"
        val bb = ByteBuffer.wrap(b).order(ByteOrder.LITTLE_ENDIAN)
        val state = bb.get().u()
        val err = bb.get().u()
        val session = bb.int
        val seq = bb.short.toInt() and 0xFFFF
        val dist = bb.short.toInt() and 0xFFFF
        val distStr = if (dist == 0xFFFF) "none" else "$dist cm"
        return "state=${stateName(state)} err=${errorName(err)} session=0x%08X seq=$seq dist=$distStr"
            .format(session)
    }
}

fun Byte.u(): Int = toInt() and 0xFF

fun ByteArray.hex(sep: String = " "): String = joinToString(sep) { "%02X".format(it.u()) }
