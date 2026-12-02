package com.example.bu03uwbtester

import android.annotation.SuppressLint
import android.bluetooth.BluetoothDevice
import android.bluetooth.BluetoothGatt
import android.bluetooth.BluetoothGattCallback
import android.bluetooth.BluetoothGattCharacteristic
import android.bluetooth.BluetoothGattDescriptor
import android.bluetooth.BluetoothManager
import android.bluetooth.BluetoothProfile
import android.bluetooth.BluetoothStatusCodes
import android.bluetooth.le.ScanCallback
import android.bluetooth.le.ScanFilter
import android.bluetooth.le.ScanResult
import android.bluetooth.le.ScanSettings
import android.content.Context
import android.os.Build
import android.os.ParcelUuid
import kotlinx.coroutines.CompletableDeferred
import kotlinx.coroutines.suspendCancellableCoroutine
import kotlinx.coroutines.sync.Mutex
import kotlinx.coroutines.sync.withLock
import kotlinx.coroutines.withTimeout
import kotlinx.coroutines.withTimeoutOrNull
import kotlin.coroutines.resume

/**
 * Minimal coroutine wrapper around the Android GATT client for the BU03 OOB service.
 * One GATT operation at a time (Android drops overlapping requests), guarded by [opLock].
 * Permissions (BLUETOOTH_SCAN / BLUETOOTH_CONNECT) are checked by MainActivity before use.
 */
@SuppressLint("MissingPermission")
class BleOobClient(
    private val context: Context,
    private val log: (String) -> Unit,
    private val onStatusNotify: (ByteArray) -> Unit,
) {
    private val btManager = context.getSystemService(BluetoothManager::class.java)
    private var gatt: BluetoothGatt? = null
    private val opLock = Mutex()

    private var connectDeferred: CompletableDeferred<Unit>? = null
    private var servicesDeferred: CompletableDeferred<Int>? = null
    private var readDeferred: CompletableDeferred<Pair<Int, ByteArray>>? = null
    private var writeDeferred: CompletableDeferred<Int>? = null
    private var descDeferred: CompletableDeferred<Int>? = null

    val isConnected: Boolean get() = gatt != null

    fun bluetoothEnabled(): Boolean = btManager?.adapter?.isEnabled == true

    /** Scans for the BU03 by its 128-bit service UUID (in the ADV) or by name (in the scan response). */
    suspend fun scan(timeoutMs: Long = 10_000): BluetoothDevice {
        val scanner = btManager?.adapter?.bluetoothLeScanner
            ?: throw IllegalStateException("Bluetooth LE scanner unavailable (is Bluetooth on?)")
        return withTimeout(timeoutMs) {
            suspendCancellableCoroutine { cont ->
                val cb = object : ScanCallback() {
                    override fun onScanResult(callbackType: Int, result: ScanResult) {
                        val name = result.scanRecord?.deviceName ?: result.device.name
                        val hasSvc = result.scanRecord?.serviceUuids
                            ?.contains(ParcelUuid(OobProtocol.SERVICE_UUID)) == true
                        if (name == OobProtocol.DEVICE_NAME || hasSvc) {
                            scanner.stopScan(this)
                            log("BLE: found ${name ?: "?"} ${result.device.address} rssi=${result.rssi}")
                            if (cont.isActive) cont.resume(result.device)
                        }
                    }

                    override fun onScanFailed(errorCode: Int) {
                        if (cont.isActive) cont.cancel(IllegalStateException("BLE scan failed: $errorCode"))
                    }
                }
                val filters = listOf(
                    ScanFilter.Builder().setServiceUuid(ParcelUuid(OobProtocol.SERVICE_UUID)).build(),
                    ScanFilter.Builder().setDeviceName(OobProtocol.DEVICE_NAME).build(),
                )
                val settings = ScanSettings.Builder()
                    .setScanMode(ScanSettings.SCAN_MODE_LOW_LATENCY)
                    .build()
                log("BLE: scanning for ${OobProtocol.DEVICE_NAME} ...")
                scanner.startScan(filters, settings, cb)
                cont.invokeOnCancellation { runCatching { scanner.stopScan(cb) } }
            }
        }
    }

    suspend fun connect(device: BluetoothDevice, timeoutMs: Long = 15_000) {
        val conn = CompletableDeferred<Unit>()
        connectDeferred = conn
        gatt = device.connectGatt(context, false, callback, BluetoothDevice.TRANSPORT_LE)
        withTimeout(timeoutMs) { conn.await() }
        val svc = CompletableDeferred<Int>()
        servicesDeferred = svc
        if (gatt?.discoverServices() != true) throw IllegalStateException("discoverServices() refused")
        val st = withTimeout(timeoutMs) { svc.await() }
        if (st != BluetoothGatt.GATT_SUCCESS) throw IllegalStateException("service discovery failed: $st")
        if (gatt?.getService(OobProtocol.SERVICE_UUID) == null) {
            throw IllegalStateException("OOB service ${OobProtocol.SERVICE_UUID} not found")
        }
        log("BLE: connected, OOB service found")
    }

    private fun chr(uuid: java.util.UUID): BluetoothGattCharacteristic =
        gatt?.getService(OobProtocol.SERVICE_UUID)?.getCharacteristic(uuid)
            ?: throw IllegalStateException("characteristic $uuid not found")

    suspend fun read(uuid: java.util.UUID): ByteArray = opLock.withLock {
        val g = gatt ?: throw IllegalStateException("not connected")
        val d = CompletableDeferred<Pair<Int, ByteArray>>()
        readDeferred = d
        if (!g.readCharacteristic(chr(uuid))) throw IllegalStateException("readCharacteristic refused")
        val (status, value) = withTimeout(5_000) { d.await() }
        if (status != BluetoothGatt.GATT_SUCCESS) throw IllegalStateException("read failed: status $status")
        value
    }

    /** Write with response, so the firmware's ATT error (0x80 + code) comes back. Returns the ATT status. */
    @Suppress("DEPRECATION")
    suspend fun write(uuid: java.util.UUID, value: ByteArray): Int = opLock.withLock {
        val g = gatt ?: throw IllegalStateException("not connected")
        val c = chr(uuid)
        val d = CompletableDeferred<Int>()
        writeDeferred = d
        val type = BluetoothGattCharacteristic.WRITE_TYPE_DEFAULT
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) {
            val rc = g.writeCharacteristic(c, value, type)
            if (rc != BluetoothStatusCodes.SUCCESS) throw IllegalStateException("writeCharacteristic refused: $rc")
        } else {
            c.writeType = type
            c.value = value
            if (!g.writeCharacteristic(c)) throw IllegalStateException("writeCharacteristic refused")
        }
        withTimeout(5_000) { d.await() }
    }

    /**
     * Fire-and-forget write without response (Phone Pose, about 5 per second). If another GATT
     * operation is in progress the packet is dropped instead of queued: a newer one follows soon.
     * Returns true if the packet was handed to the Bluetooth stack.
     */
    @Suppress("DEPRECATION")
    suspend fun writeNoResponse(uuid: java.util.UUID, value: ByteArray): Boolean {
        if (!opLock.tryLock()) return false
        try {
            val g = gatt ?: return false
            val c = g.getService(OobProtocol.SERVICE_UUID)?.getCharacteristic(uuid) ?: return false
            val d = CompletableDeferred<Int>()
            writeDeferred = d
            val type = BluetoothGattCharacteristic.WRITE_TYPE_NO_RESPONSE
            val accepted = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) {
                g.writeCharacteristic(c, value, type) == BluetoothStatusCodes.SUCCESS
            } else {
                c.writeType = type
                c.value = value
                g.writeCharacteristic(c)
            }
            if (!accepted) return false
            // Android still reports onCharacteristicWrite for no-response writes once the packet
            // has been queued; wait briefly so the next GATT operation does not overlap it.
            withTimeoutOrNull(500) { d.await() }
            return true
        } finally {
            opLock.unlock()
        }
    }

    @Suppress("DEPRECATION")
    suspend fun enableNotify(uuid: java.util.UUID) = opLock.withLock {
        val g = gatt ?: throw IllegalStateException("not connected")
        val c = chr(uuid)
        if (!g.setCharacteristicNotification(c, true)) throw IllegalStateException("setCharacteristicNotification refused")
        val cccd = c.getDescriptor(OobProtocol.CCCD_UUID) ?: throw IllegalStateException("no CCCD on $uuid")
        val d = CompletableDeferred<Int>()
        descDeferred = d
        val v = BluetoothGattDescriptor.ENABLE_NOTIFICATION_VALUE
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) {
            val rc = g.writeDescriptor(cccd, v)
            if (rc != BluetoothStatusCodes.SUCCESS) throw IllegalStateException("writeDescriptor refused: $rc")
        } else {
            cccd.value = v
            if (!g.writeDescriptor(cccd)) throw IllegalStateException("writeDescriptor refused")
        }
        val st = withTimeout(5_000) { d.await() }
        if (st != BluetoothGatt.GATT_SUCCESS) throw IllegalStateException("CCCD write failed: $st")
    }

    fun disconnect() {
        gatt?.let {
            runCatching { it.disconnect() }
            runCatching { it.close() }
        }
        gatt = null
        val e = IllegalStateException("disconnected")
        connectDeferred?.completeExceptionally(e)
        servicesDeferred?.completeExceptionally(e)
        readDeferred?.completeExceptionally(e)
        writeDeferred?.completeExceptionally(e)
        descDeferred?.completeExceptionally(e)
    }

    private val callback = object : BluetoothGattCallback() {
        override fun onConnectionStateChange(g: BluetoothGatt, status: Int, newState: Int) {
            when (newState) {
                BluetoothProfile.STATE_CONNECTED -> {
                    log("BLE: link up (status $status)")
                    connectDeferred?.complete(Unit)
                }
                BluetoothProfile.STATE_DISCONNECTED -> {
                    log("BLE: disconnected (status $status)")
                    connectDeferred?.completeExceptionally(IllegalStateException("connect failed: status $status"))
                    if (gatt === g) {
                        runCatching { g.close() }
                        gatt = null
                    }
                }
            }
        }

        override fun onServicesDiscovered(g: BluetoothGatt, status: Int) {
            servicesDeferred?.complete(status)
        }

        // API 33+ delivers the value directly.
        override fun onCharacteristicRead(g: BluetoothGatt, c: BluetoothGattCharacteristic, value: ByteArray, status: Int) {
            readDeferred?.complete(status to value)
        }

        // API 31-32 path.
        @Deprecated("Deprecated in API 33")
        @Suppress("DEPRECATION")
        override fun onCharacteristicRead(g: BluetoothGatt, c: BluetoothGattCharacteristic, status: Int) {
            readDeferred?.complete(status to (c.value ?: ByteArray(0)))
        }

        override fun onCharacteristicWrite(g: BluetoothGatt, c: BluetoothGattCharacteristic, status: Int) {
            writeDeferred?.complete(status)
        }

        override fun onDescriptorWrite(g: BluetoothGatt, d: BluetoothGattDescriptor, status: Int) {
            descDeferred?.complete(status)
        }

        override fun onCharacteristicChanged(g: BluetoothGatt, c: BluetoothGattCharacteristic, value: ByteArray) {
            if (c.uuid == OobProtocol.STATUS_UUID) onStatusNotify(value)
        }

        @Deprecated("Deprecated in API 33")
        @Suppress("DEPRECATION")
        override fun onCharacteristicChanged(g: BluetoothGatt, c: BluetoothGattCharacteristic) {
            if (c.uuid == OobProtocol.STATUS_UUID) onStatusNotify(c.value ?: ByteArray(0))
        }
    }
}
