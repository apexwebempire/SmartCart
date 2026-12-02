package com.example.bu03uwbtester

import android.Manifest
import android.app.Activity
import android.content.pm.PackageManager
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.os.Bundle
import android.util.Log
import android.widget.Button
import android.widget.ScrollView
import android.widget.TextView
import androidx.core.uwb.RangingParameters
import androidx.core.uwb.RangingResult
import androidx.core.uwb.UwbComplexChannel
import androidx.core.uwb.UwbControllerSessionScope
import androidx.core.uwb.UwbDevice
import androidx.core.uwb.UwbManager
import kotlinx.coroutines.CancellationException
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.cancel
import kotlinx.coroutines.cancelAndJoin
import kotlinx.coroutines.delay
import kotlinx.coroutines.launch
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import kotlin.math.atan2
import kotlin.math.hypot
import kotlin.math.roundToInt

class MainActivity : Activity() {

    private companion object {
        const val TAG = "Bu03UwbTester"
        const val REQ_PERMS = 42

        // ---- Session parameters (CONFIG_ID_1 = Jetpack CONFIG_UNICAST_DS_TWR, static STS) ----
        const val SESSION_ID: Int = 0x12345678
        const val CONFIG_ID = 1
        const val WANT_CHANNEL = 9
        const val WANT_PREAMBLE = 10
        const val INTERVAL_MS = 200

        // vendorId = 0x0708, written little-endian as the request asks -> bytes 08 07
        // (this is also the README_PHASE3 test vector). The SAME bytes go into Jetpack's
        // sessionKeyInfo[0..1], so phone and ESP32 always derive STS from identical bytes.
        val VENDOR_ID = byteArrayOf(0x08, 0x07)
        val STATIC_STS_IV = byteArrayOf(0x01, 0x02, 0x03, 0x04, 0x05, 0x06)

        // Fallback responder address if Device Info cannot be read (board's eFuse-derived 0xC40A).
        val DEFAULT_RESPONDER_ADDR = byteArrayOf(0xC4.toByte(), 0x0A)

        // How many controller scopes to try to get the phone to pick preamble 10 (firmware requires it).
        const val MAX_SCOPE_ATTEMPTS = 8

        val PERMISSIONS = arrayOf(
            Manifest.permission.UWB_RANGING,
            Manifest.permission.BLUETOOTH_SCAN,
            Manifest.permission.BLUETOOTH_CONNECT,
        )
    }

    private val uiScope = CoroutineScope(SupervisorJob() + Dispatchers.Main)
    private var sessionJob: Job? = null
    private var rangingJob: Job? = null

    private lateinit var logView: TextView
    private lateinit var logScroll: ScrollView
    private lateinit var uwbManager: UwbManager
    private lateinit var ble: BleOobClient

    /** Last config sent, so Stop can tell the ESP32 to stop with the same (valid) fields. */
    private var lastConfig: ByteArray? = null

    private val timeFmt = SimpleDateFormat("HH:mm:ss.SSS", Locale.US)

    // ---- Phone heading (SmartCart Step 2) ----------------------------------------------------
    // Rotation-vector sensor -> compass bearing of the phone's BACK, the direction along which
    // the UWB antennas measure azimuth. Sent to the cart with every ranging result.
    private lateinit var sensorManager: SensorManager
    @Volatile private var headingDeg: Float = Float.NaN
    @Volatile private var headingUpright: Boolean = false
    @Volatile private var headingAccuracy: Int = 0
    private var poseSeq = 0
    private var poseWarned = false

    private val headingListener = object : SensorEventListener {
        private val rot = FloatArray(9)
        override fun onSensorChanged(event: SensorEvent) {
            SensorManager.getRotationMatrixFromVector(rot, event.values)
            // World frame: X = east, Y = magnetic north, Z = up. Device -Z (out of the back)
            // in world coordinates is minus the third column of the rotation matrix.
            val east = -rot[2]
            val north = -rot[5]
            val horizontal = hypot(east, north)
            headingUpright = horizontal > 0.5f     // back within about 60 deg of horizontal
            headingDeg = ((Math.toDegrees(atan2(east, north).toDouble()) + 360.0) % 360.0).toFloat()
        }

        override fun onAccuracyChanged(sensor: Sensor, accuracy: Int) {
            headingAccuracy = accuracy.coerceIn(0, 3)
        }
    }

    private fun startHeading() {
        val s = sensorManager.getDefaultSensor(Sensor.TYPE_ROTATION_VECTOR)
        if (s == null) {
            log("Rotation-vector sensor not available: heading will be sent as 'none'")
            return
        }
        sensorManager.registerListener(headingListener, s, SensorManager.SENSOR_DELAY_GAME)
    }

    private fun stopHeading() {
        sensorManager.unregisterListener(headingListener)
        headingDeg = Float.NaN
    }

    /** Sends distance, azimuth, elevation and phone heading to the cart (Phone Pose, CD170005). */
    private fun sendPhonePose(distanceM: Float?, azimuthDeg: Float?, elevationDeg: Float?) {
        val h = headingDeg
        val pkt = OobProtocol.packPhonePose(
            seq = poseSeq++ and 0xFFFF,
            distanceCm = distanceM?.let { (it * 100f).roundToInt().coerceIn(0, 0xFFFE) } ?: OobProtocol.DISTANCE_INVALID,
            azimuthDdeg = azimuthDeg?.let { (it * 10f).roundToInt().coerceIn(-1800, 1800) } ?: OobProtocol.ANGLE_INVALID,
            elevationDdeg = elevationDeg?.let { (it * 10f).roundToInt().coerceIn(-1800, 1800) } ?: OobProtocol.ANGLE_INVALID,
            headingDdeg = if (h.isNaN()) OobProtocol.HEADING_INVALID else (h * 10f).roundToInt() % 3600,
            headingAccuracy = headingAccuracy,
            flags = if (headingUpright) OobProtocol.POSE_FLAG_HEADING_OK else 0,
        )
        uiScope.launch {
            val sent = runCatching { ble.writeNoResponse(OobProtocol.PHONE_POSE_UUID, pkt) }.getOrDefault(false)
            if (!sent && !poseWarned && ble.isConnected) {
                poseWarned = true
                log("Phone Pose not sent (cart firmware without CD170005, or BLE busy); ranging continues")
            }
        }
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_main)
        logView = findViewById(R.id.logView)
        logScroll = findViewById(R.id.logScroll)

        uwbManager = UwbManager.createInstance(this)
        sensorManager = getSystemService(SensorManager::class.java)
        ble = BleOobClient(this, ::log) { value ->
            log("ESP32 Status: ${value.hex()}  ->  ${OobProtocol.describeStatus(value)}")
        }

        findViewById<Button>(R.id.btnPermissions).setOnClickListener { requestAllPermissions() }
        findViewById<Button>(R.id.btnSniff).setOnClickListener { startFlow(OobProtocol.CMD_START_SNIFF) }
        findViewById<Button>(R.id.btnRange).setOnClickListener { startFlow(OobProtocol.CMD_START_RANGING) }
        findViewById<Button>(R.id.btnStop).setOnClickListener { stopAll() }

        log("Ready. Session 0x%08X, CONFIG_UNICAST_DS_TWR, vendorId=%s, IV=%s"
            .format(SESSION_ID, VENDOR_ID.hex(), STATIC_STS_IV.hex()))
        logPermissionState()
    }

    override fun onDestroy() {
        stopHeading()
        sessionJob?.cancel()
        ble.disconnect()
        uiScope.cancel()
        super.onDestroy()
    }

    // ------------------------------------------------------------------------------------------
    // Permissions
    // ------------------------------------------------------------------------------------------

    private fun missingPermissions(): List<String> =
        PERMISSIONS.filter { checkSelfPermission(it) != PackageManager.PERMISSION_GRANTED }

    private fun requestAllPermissions() {
        val missing = missingPermissions()
        if (missing.isEmpty()) {
            log("All permissions already granted")
        } else {
            requestPermissions(missing.toTypedArray(), REQ_PERMS)
        }
    }

    @Deprecated("Deprecated in Java")
    override fun onRequestPermissionsResult(requestCode: Int, permissions: Array<out String>, grantResults: IntArray) {
        super.onRequestPermissionsResult(requestCode, permissions, grantResults)
        if (requestCode == REQ_PERMS) logPermissionState()
    }

    private fun logPermissionState() {
        for (p in PERMISSIONS) {
            val ok = checkSelfPermission(p) == PackageManager.PERMISSION_GRANTED
            log("  ${p.substringAfterLast('.')}: ${if (ok) "granted" else "MISSING"}")
        }
    }

    // ------------------------------------------------------------------------------------------
    // Start: BLE OOB -> controller scope -> Session Config -> 100 ms -> prepareSession()
    // ------------------------------------------------------------------------------------------

    private fun startFlow(command: Int) {
        val missing = missingPermissions()
        if (missing.isNotEmpty()) {
            log("Missing permissions: ${missing.joinToString { it.substringAfterLast('.') }}. Tap 'Grant permissions'.")
            return
        }
        val label = if (command == OobProtocol.CMD_START_SNIFF) "SNIFF (0x02)" else "LIVE RANGING (0x01)"
        sessionJob?.cancel()
        sessionJob = uiScope.launch {
            try {
                stopRangingAndBle(sendStop = false)
                log("===== Start $label =====")
                runSession(command)
            } catch (e: CancellationException) {
                throw e
            } catch (e: Exception) {
                log("ERROR: ${e.javaClass.simpleName}: ${e.message}")
                Log.e(TAG, "session failed", e)
            }
        }
    }

    private suspend fun runSession(command: Int) {
        // 1. UWB availability
        // Jetpack UWB alpha08 has no UwbManager.isAvailable(); check the platform feature instead.
        if (!packageManager.hasSystemFeature("android.hardware.uwb")) {
            log("UWB is not available (turn on UWB / Nearby device scanning in Settings, airplane mode off)")
            return
        }

        // 2. BLE: scan, connect
        if (!ble.bluetoothEnabled()) {
            log("Bluetooth is off. Turn it on and retry.")
            return
        }
        val device = ble.scan()
        ble.connect(device)

        // 3. Read Device Info (CD170002)
        val infoBytes = ble.read(OobProtocol.DEVICE_INFO_UUID)
        val info = OobProtocol.parseDeviceInfo(infoBytes)
        log("Device Info: ${infoBytes.hex()}")
        val responderAddr = if (info != null) {
            log("  $info")
            info.uwbAddress
        } else {
            log("  Device Info too short; using default responder address ${DEFAULT_RESPONDER_ADDR.hex()}")
            DEFAULT_RESPONDER_ADDR
        }

        // 4. Status notifications (CD170004), plus one read of the current value
        ble.enableNotify(OobProtocol.STATUS_UUID)
        log("Notifications enabled on Status (CD170004)")
        runCatching { ble.read(OobProtocol.STATUS_UUID) }.onSuccess {
            log("Status now: ${it.hex()}  ->  ${OobProtocol.describeStatus(it)}")
        }

        // 5. Controller session scope. The phone picks its own complex channel per scope; the
        //    firmware only accepts ch 9 / preamble 10, so try a few scopes until it matches.
        val scope = acquireControllerScope()
        val phoneAddr = scope.localAddress.address
        val cc = scope.uwbComplexChannel
        log("Phone UWB address: ${phoneAddr.hex()} (0x${phoneAddr.hex("")}), complex channel ch=${cc.channel} preamble=${cc.preambleIndex}")
        if (phoneAddr.size != 2) {
            log("Phone address is ${phoneAddr.size} bytes; firmware expects a 2-byte short address. Aborting.")
            return
        }
        val channelOk = cc.channel == WANT_CHANNEL && cc.preambleIndex == WANT_PREAMBLE
        val complexChannel = if (channelOk) cc else UwbComplexChannel(WANT_CHANNEL, WANT_PREAMBLE)
        if (!channelOk) {
            log("WARNING: phone did not offer ch$WANT_CHANNEL/preamble $WANT_PREAMBLE after $MAX_SCOPE_ATTEMPTS scopes. " +
                "Forcing UwbComplexChannel($WANT_CHANNEL, $WANT_PREAMBLE) in RangingParameters; the phone may ignore it.")
        }

        // 6. Session Config (CD170003), 20 bytes
        val cfg = OobProtocol.packSessionConfig(
            sessionId = SESSION_ID,
            configId = CONFIG_ID,
            channel = complexChannel.channel,
            preambleIndex = complexChannel.preambleIndex,
            controllerAddr = phoneAddr,
            vendorId = VENDOR_ID,
            staticStsIv = STATIC_STS_IV,
            intervalMs = INTERVAL_MS,
            command = command,
        )
        log("Session Config -> CD170003: ${cfg.hex("")}")
        val st = ble.write(OobProtocol.SESSION_CONFIG_UUID, cfg)
        log("  write result: ${OobProtocol.attStatusName(st)}")
        if (st != 0) {
            log("ESP32 refused the config; not starting UWB.")
            return
        }
        lastConfig = cfg

        // 7. Give the ESP32 time to arm its receiver
        delay(100)

        // 8. prepareSession(CONFIG_UNICAST_DS_TWR) and collect results
        val params = RangingParameters(
            RangingParameters.CONFIG_UNICAST_DS_TWR,       // uwbConfigType
            SESSION_ID,                                    // sessionId
            0,                                             // subSessionId
            VENDOR_ID + STATIC_STS_IV,                     // sessionKeyInfo: vendorId(2) || staticStsIv(6)
            null,                                          // subSessionKeyInfo
            complexChannel,                                // complexChannel
            listOf(UwbDevice.createForAddress(responderAddr)), // peerDevices
            RangingParameters.RANGING_UPDATE_RATE_AUTOMATIC,   // updateRateType (no ms-level control)
        )
        log("prepareSession(CONFIG_UNICAST_DS_TWR, peer=${responderAddr.hex()}, key=${(VENDOR_ID + STATIC_STS_IV).hex()})")
        poseSeq = 0
        poseWarned = false
        startHeading()
        collectRanging(scope, params)
    }

    private suspend fun acquireControllerScope(): UwbControllerSessionScope {
        var scope = uwbManager.controllerSessionScope()
        var attempt = 1
        while (attempt < MAX_SCOPE_ATTEMPTS &&
            (scope.uwbComplexChannel.channel != WANT_CHANNEL || scope.uwbComplexChannel.preambleIndex != WANT_PREAMBLE)
        ) {
            log("  scope $attempt: ch=${scope.uwbComplexChannel.channel} preamble=${scope.uwbComplexChannel.preambleIndex}, retrying")
            scope = uwbManager.controllerSessionScope()
            attempt++
        }
        return scope
    }

    private fun collectRanging(scope: UwbControllerSessionScope, params: RangingParameters) {
        rangingJob?.cancel()
        rangingJob = uiScope.launch {
            try {
                scope.prepareSession(params).collect { result -> onRangingResult(result) }
                log("UWB: ranging flow completed")
            } catch (e: CancellationException) {
                log("UWB: ranging stopped")
                throw e
            } catch (e: Exception) {
                log("UWB ERROR: ${e.javaClass.simpleName}: ${e.message}")
                Log.e(TAG, "ranging failed", e)
            }
        }
    }

    private fun onRangingResult(result: RangingResult) {
        val peer = result.device.address.address.hex("")
        when (result) {
            is RangingResult.RangingResultPosition -> {
                val p = result.position
                val d = p.distance?.value?.let { "%.2f m".format(it) } ?: "-"
                val az = p.azimuth?.value?.let { "%.1f°".format(it) } ?: "-"
                val el = p.elevation?.value?.let { "%.1f°".format(it) } ?: "-"
                val h = headingDeg
                val hd = if (h.isNaN()) "-" else "%.0f°%s".format(h, if (headingUpright) "" else " (flat)")
                log("UWB [$peer] distance=$d azimuth=$az elevation=$el heading=$hd")
                sendPhonePose(p.distance?.value, p.azimuth?.value, p.elevation?.value)
            }
            is RangingResult.RangingResultPeerDisconnected ->
                log("UWB [$peer] peer disconnected")
            else ->
                log("UWB [$peer] ${result.javaClass.simpleName}")
        }
    }

    // ------------------------------------------------------------------------------------------
    // Stop
    // ------------------------------------------------------------------------------------------

    private fun stopAll() {
        sessionJob?.cancel()
        sessionJob = uiScope.launch {
            stopRangingAndBle(sendStop = true)
            log("===== Stopped =====")
        }
    }

    private suspend fun stopRangingAndBle(sendStop: Boolean) {
        stopHeading()
        rangingJob?.let {
            it.cancelAndJoin() // cancelling the prepareSession() flow ends the UWB session
            rangingJob = null
        }
        val cfg = lastConfig
        if (sendStop && cfg != null && ble.isConnected) {
            val stop = cfg.copyOf().also { it[19] = OobProtocol.CMD_STOP.toByte() }
            runCatching { ble.write(OobProtocol.SESSION_CONFIG_UUID, stop) }
                .onSuccess { log("STOP -> CD170003: ${OobProtocol.attStatusName(it)}") }
                .onFailure { log("STOP write failed: ${it.message}") }
        }
        lastConfig = null
        if (ble.isConnected) log("BLE: disconnecting")
        ble.disconnect()
    }

    // ------------------------------------------------------------------------------------------
    // Log
    // ------------------------------------------------------------------------------------------

    private fun log(msg: String) {
        Log.i(TAG, msg)
        val line = "${timeFmt.format(Date())}  $msg\n"
        runOnUiThread {
            logView.append(line)
            // keep the view bounded
            if (logView.length() > 60_000) {
                logView.text = logView.text.subSequence(logView.length() - 40_000, logView.length())
            }
            logScroll.post { logScroll.fullScroll(ScrollView.FOCUS_DOWN) }
        }
    }
}
