package com.ninjarobot.controller

import android.annotation.SuppressLint
import android.bluetooth.BluetoothAdapter
import android.bluetooth.BluetoothDevice
import android.bluetooth.BluetoothManager
import android.bluetooth.BluetoothSocket
import android.content.Context
import java.io.BufferedReader
import java.io.InputStreamReader
import java.io.OutputStream
import java.util.UUID
import java.util.concurrent.Executors

class BluetoothSppClient(context: Context) {

    companion object {
        private val SPP_UUID: UUID = UUID.fromString("00001101-0000-1000-8000-00805F9B34FB")
    }

    private val btManager = context.getSystemService(Context.BLUETOOTH_SERVICE) as? BluetoothManager
    private val adapter: BluetoothAdapter? = btManager?.adapter
    private val ioExecutor = Executors.newSingleThreadExecutor()

    @Volatile private var socket: BluetoothSocket? = null
    @Volatile private var outStream: OutputStream? = null
    @Volatile var isConnected: Boolean = false
        private set

    var onTelemetryLine: ((String) -> Unit)? = null
    var onConnectionState: ((Boolean, String) -> Unit)? = null

    @SuppressLint("MissingPermission")
    fun getPairedDevices(): List<BluetoothDevice> {
        return adapter?.bondedDevices?.toList() ?: emptyList()
    }

    @SuppressLint("MissingPermission")
    fun connect(device: BluetoothDevice) {
        ioExecutor.execute {
            disconnectInternal()
            try {
                adapter?.cancelDiscovery()
                val sock = device.createRfcommSocketToServiceRecord(SPP_UUID)
                sock.connect()
                socket = sock
                outStream = sock.outputStream
                isConnected = true
                onConnectionState?.invoke(true, "Connected to ${device.name ?: device.address}")

                Thread {
                    try {
                        val reader = BufferedReader(InputStreamReader(sock.inputStream))
                        while (isConnected) {
                            val line = reader.readLine() ?: break
                            onTelemetryLine?.invoke(line)
                        }
                    } catch (_: Exception) {
                    } finally {
                        if (isConnected) {
                            disconnectInternal()
                            onConnectionState?.invoke(false, "Bluetooth disconnected")
                        }
                    }
                }.start()
            } catch (ex: Exception) {
                disconnectInternal()
                onConnectionState?.invoke(false, "BT Error: ${ex.message}")
            }
        }
    }

    fun sendLine(line: String) {
        if (!isConnected) return
        ioExecutor.execute {
            try {
                outStream?.write((line + "\n").toByteArray(Charsets.UTF_8))
                outStream?.flush()
            } catch (_: Exception) {
                disconnectInternal()
                onConnectionState?.invoke(false, "Write failed")
            }
        }
    }

    fun disconnect() {
        ioExecutor.execute {
            disconnectInternal()
            onConnectionState?.invoke(false, "Disconnected")
        }
    }

    private fun disconnectInternal() {
        isConnected = false
        try { outStream?.close() } catch (_: Exception) {}
        try { socket?.close() } catch (_: Exception) {}
        outStream = null
        socket = null
    }
}
