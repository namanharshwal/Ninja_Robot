package com.ninjarobot.controller

import android.Manifest
import android.annotation.SuppressLint
import android.content.pm.PackageManager
import android.os.Build
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.widget.Button
import android.widget.EditText
import android.widget.Switch
import android.widget.TextView
import android.widget.Toast
import androidx.appcompat.app.AlertDialog
import androidx.appcompat.app.AppCompatActivity
import androidx.core.app.ActivityCompat
import androidx.core.content.ContextCompat
import java.util.Locale

class MainActivity : AppCompatActivity() {

    private lateinit var btClient: BluetoothSppClient
    private val wifiClient = WifiControlClient()
    private val handler = Handler(Looper.getMainLooper())

    private var useBluetooth = true
    private var lastJoystickSentMs = 0L
    private var neckPan = 90.0
    private var neckTilt = 90.0

    private lateinit var statusText: TextView
    private lateinit var telemetryText: TextView
    private lateinit var ipInput: EditText
    private lateinit var speakInput: EditText
    private lateinit var enrollInput: EditText
    private lateinit var trackSwitch: Switch

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_main)

        btClient = BluetoothSppClient(this)
        requestBtPermissionsIfNeeded()

        statusText = findViewById(R.id.tvStatus)
        telemetryText = findViewById(R.id.tvTelemetry)
        ipInput = findViewById(R.id.etPiIp)
        speakInput = findViewById(R.id.etSpeak)
        enrollInput = findViewById(R.id.etEnrollName)
        trackSwitch = findViewById(R.id.swAutoTrack)

        btClient.onConnectionState = { connected, msg ->
            runOnUiThread {
                statusText.text = msg
                if (connected) useBluetooth = true
            }
        }
        btClient.onTelemetryLine = { line ->
            runOnUiThread {
                telemetryText.text = "BT Telemetry: $line"
            }
        }

        findViewById<Button>(R.id.btnConnectBt).setOnClickListener { showBluetoothPicker() }
        findViewById<Button>(R.id.btnUseWifi).setOnClickListener {
            val ip = ipInput.text.toString().trim()
            if (ip.isNotEmpty()) {
                wifiClient.baseUrl = if (ip.startsWith("http")) ip else "http://$ip:8080"
                useBluetooth = false
                statusText.text = "Wi-Fi Mode: ${wifiClient.baseUrl}"
                pollWifiStatusOnce()
            }
        }

        val joystick = findViewById<JoystickView>(R.id.joystickView)
        joystick.onMoveListener = { vx, omega ->
            val now = System.currentTimeMillis()
            val isZero = (vx == 0f && omega == 0f)
            if (isZero || now - lastJoystickSentMs >= 50) {
                lastJoystickSentMs = now
                if (useBluetooth && btClient.isConnected) {
                    btClient.sendLine(String.format(Locale.US, "J:%.2f,%.2f", vx, omega))
                } else {
                    wifiClient.sendCommand("joystick", vx.toDouble(), omega.toDouble())
                }
            }
        }

        findViewById<Button>(R.id.btnEmergencyStop).setOnClickListener {
            sendCmd("stop")
        }

        findViewById<Button>(R.id.btnHello).setOnClickListener { sendCmd("gesture", text = "hello") }
        findViewById<Button>(R.id.btnNamaste).setOnClickListener { sendCmd("gesture", text = "namaste") }
        findViewById<Button>(R.id.btnWow).setOnClickListener { sendCmd("gesture", text = "wow") }
        findViewById<Button>(R.id.btnNeutral).setOnClickListener { sendCmd("gesture", text = "neutral") }

        findViewById<Button>(R.id.btnNeckLeft).setOnClickListener { nudgeNeck(12.0, 0.0) }
        findViewById<Button>(R.id.btnNeckRight).setOnClickListener { nudgeNeck(-12.0, 0.0) }
        findViewById<Button>(R.id.btnNeckUp).setOnClickListener { nudgeNeck(0.0, -10.0) }
        findViewById<Button>(R.id.btnNeckDown).setOnClickListener { nudgeNeck(0.0, 10.0) }
        findViewById<Button>(R.id.btnNeckCenter).setOnClickListener {
            neckPan = 90.0; neckTilt = 90.0
            sendCmd("neck", neckPan, neckTilt)
        }

        trackSwitch.setOnCheckedChangeListener { _, isChecked ->
            sendCmd("track", if (isChecked) 1.0 else 0.0)
        }

        findViewById<Button>(R.id.btnWake).setOnClickListener { sendCmd("wake", 1.0) }
        findViewById<Button>(R.id.btnSleep).setOnClickListener { sendCmd("wake", 0.0) }

        findViewById<Button>(R.id.btnSpeak).setOnClickListener {
            val txt = speakInput.text.toString().trim()
            if (txt.isNotEmpty()) {
                sendCmd("speak", text = txt)
                speakInput.text.clear()
            }
        }

        findViewById<Button>(R.id.btnEnroll).setOnClickListener {
            val name = enrollInput.text.toString().trim()
            if (name.isEmpty()) return@setOnClickListener
            val ip = ipInput.text.toString().trim()
            if (ip.isNotEmpty()) {
                wifiClient.baseUrl = if (ip.startsWith("http")) ip else "http://$ip:8080"
            }
            wifiClient.enrollFace(name) { ok, msg ->
                runOnUiThread {
                    Toast.makeText(this, msg, Toast.LENGTH_SHORT).show()
                    if (ok) enrollInput.text.clear()
                }
            }
        }

        startWifiPolling()
    }

    private fun nudgeNeck(dp: Double, dt: Double) {
        neckPan = (neckPan + dp).coerceIn(35.0, 145.0)
        neckTilt = (neckTilt + dt).coerceIn(55.0, 125.0)
        sendCmd("neck", neckPan, neckTilt)
    }

    private fun sendCmd(type: String, a: Double = 0.0, b: Double = 0.0, text: String = "") {
        if (useBluetooth && btClient.isConnected) {
            val line = when (type) {
                "stop" -> "S"
                "gesture" -> "G:$text"
                "neck" -> String.format(Locale.US, "N:%.1f,%.1f", a, b)
                "track" -> if (a > 0.5) "T:1" else "T:0"
                "speak" -> "W:$text"
                "wake" -> if (a > 0.5) "A:1" else "A:0"
                else -> return
            }
            btClient.sendLine(line)
        } else {
            wifiClient.sendCommand(type, a, b, text)
        }
    }

    private fun pollWifiStatusOnce() {
        wifiClient.fetchStatus { json ->
            if (json != null) {
                runOnUiThread {
                    val dist = json.optDouble("distance_cm", 200.0)
                    val st = json.optString("state", "IDLE")
                    val usr = json.optString("active_user", "")
                    val blocked = json.optBoolean("obstacle", false)
                    telemetryText.text = String.format(
                        Locale.US, "Wi-Fi | State: %s %s | Obstacle: %.1f cm %s",
                        st, if (usr.isNotEmpty()) "($usr)" else "", dist, if (blocked) "[STOP]" else ""
                    )
                }
            }
        }
    }

    private fun startWifiPolling() {
        handler.postDelayed(object : Runnable {
            override fun run() {
                if (!useBluetooth || !btClient.isConnected) {
                    pollWifiStatusOnce()
                }
                handler.postDelayed(this, 1000)
            }
        }, 1000)
    }

    @SuppressLint("MissingPermission")
    private fun showBluetoothPicker() {
        val paired = btClient.getPairedDevices()
        if (paired.isEmpty()) {
            Toast.makeText(this, "Pair HC-05 in Android Bluetooth Settings first", Toast.LENGTH_LONG).show()
            return
        }
        val labels = paired.map { "${it.name ?: "Unknown"} (${it.address})" }.toTypedArray()
        AlertDialog.Builder(this)
            .setTitle("Select HC-05 Robot Module")
            .setItems(labels) { _, idx ->
                btClient.connect(paired[idx])
            }
            .show()
    }

    private fun requestBtPermissionsIfNeeded() {
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
            val perms = arrayOf(
                Manifest.permission.BLUETOOTH_CONNECT,
                Manifest.permission.BLUETOOTH_SCAN
            )
            val missing = perms.filter {
                ContextCompat.checkSelfPermission(this, it) != PackageManager.PERMISSION_GRANTED
            }
            if (missing.isNotEmpty()) {
                ActivityCompat.requestPermissions(this, missing.toTypedArray(), 101)
            }
        }
    }

    override fun onDestroy() {
        super.onDestroy()
        btClient.disconnect()
    }
}
