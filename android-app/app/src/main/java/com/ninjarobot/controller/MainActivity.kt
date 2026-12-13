package com.ninjarobot.controller

import android.Manifest
import android.annotation.SuppressLint
import android.content.Context
import android.content.pm.PackageManager
import android.os.Build
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.text.method.ScrollingMovementMethod
import android.view.View
import android.widget.Button
import android.widget.EditText
import android.widget.ImageView
import android.widget.LinearLayout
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

    private var useBluetooth = false
    private var lastJoystickSentMs = 0L
    private var neckPan = 90.0
    private var neckTilt = 62.0
    private var syncingSwitches = false
    private var lastFacesSignature = ""

    private lateinit var statusText: TextView
    private lateinit var telemetryText: TextView
    private lateinit var neckAnglesText: TextView
    private lateinit var transcriptText: TextView
    private lateinit var hwDetailsText: TextView
    private lateinit var cameraPreview: ImageView
    private lateinit var ipInput: EditText
    private lateinit var promptInput: EditText
    private lateinit var speakInput: EditText
    private lateinit var enrollInput: EditText
    private lateinit var autoSwitch: Switch
    private lateinit var patrolSwitch: Switch
    private lateinit var trackSwitch: Switch
    private lateinit var facesContainer: LinearLayout

    private lateinit var panelDrive: View
    private lateinit var panelAi: View
    private lateinit var panelServos: View
    private lateinit var panelFaces: View

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_main)

        btClient = BluetoothSppClient(this)
        requestBtPermissionsIfNeeded()

        statusText = findViewById(R.id.tvStatus)
        telemetryText = findViewById(R.id.tvTelemetry)
        neckAnglesText = findViewById(R.id.tvNeckAngles)
        transcriptText = findViewById(R.id.tvTranscript)
        transcriptText.movementMethod = ScrollingMovementMethod()
        hwDetailsText = findViewById(R.id.tvHwDetails)
        cameraPreview = findViewById(R.id.ivCamera)
        ipInput = findViewById(R.id.etPiIp)
        promptInput = findViewById(R.id.etPrompt)
        speakInput = findViewById(R.id.etSpeak)
        enrollInput = findViewById(R.id.etEnrollName)
        autoSwitch = findViewById(R.id.swAutonomous)
        patrolSwitch = findViewById(R.id.swPatrol)
        trackSwitch = findViewById(R.id.swAutoTrack)
        facesContainer = findViewById(R.id.llFacesContainer)

        panelDrive = findViewById(R.id.panelDrive)
        panelAi = findViewById(R.id.panelAi)
        panelServos = findViewById(R.id.panelServos)
        panelFaces = findViewById(R.id.panelFaces)

        // Restore last saved Raspberry Pi IP automatically
        val prefs = getSharedPreferences("ninja_robot_prefs", Context.MODE_PRIVATE)
        val savedIp = prefs.getString("pi_ip", "192.168.1.100") ?: "192.168.1.100"
        ipInput.setText(savedIp)
        wifiClient.baseUrl = if (savedIp.startsWith("http")) savedIp else "http://$savedIp:8080"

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
                prefs.edit().putString("pi_ip", ip).apply()
                wifiClient.baseUrl = if (ip.startsWith("http")) ip else "http://$ip:8080"
                useBluetooth = false
                statusText.text = "Wi-Fi Mode: ${wifiClient.baseUrl}"
                pollWifiStatusOnce()
            }
        }

        // Autonomous & Patrol Master Controls
        autoSwitch.setOnCheckedChangeListener { _, isChecked ->
            if (!syncingSwitches) {
                sendCmd("autonomous", if (isChecked) 1.0 else 0.0)
                if (!isChecked && patrolSwitch.isChecked) {
                    syncingSwitches = true
                    patrolSwitch.isChecked = false
                    syncingSwitches = false
                }
            }
        }
        patrolSwitch.setOnCheckedChangeListener { _, isChecked ->
            if (!syncingSwitches) {
                sendCmd("patrol", if (isChecked) 1.0 else 0.0)
                if (isChecked && !autoSwitch.isChecked) {
                    syncingSwitches = true
                    autoSwitch.isChecked = true
                    syncingSwitches = false
                }
            }
        }
        findViewById<Button>(R.id.btnEmergencyStop).setOnClickListener { sendCmd("stop") }

        // Bottom 4-Tab Bar
        findViewById<Button>(R.id.btnTabDrive).setOnClickListener { showTab(0) }
        findViewById<Button>(R.id.btnTabAi).setOnClickListener { showTab(1) }
        findViewById<Button>(R.id.btnTabServos).setOnClickListener { showTab(2) }
        findViewById<Button>(R.id.btnTabFaces).setOnClickListener { showTab(3) }
        showTab(0)

        // 360 Joystick + Step Drive Pad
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
        findViewById<Button>(R.id.btnMoveFwd).setOnClickListener { sendCmd("move", text = "forward") }
        findViewById<Button>(R.id.btnMoveBack).setOnClickListener { sendCmd("move", text = "backward") }
        findViewById<Button>(R.id.btnMoveLeft).setOnClickListener { sendCmd("move", text = "left") }
        findViewById<Button>(R.id.btnMoveRight).setOnClickListener { sendCmd("move", text = "right") }
        findViewById<Button>(R.id.btnMoveStop).setOnClickListener { sendCmd("stop") }

        // AI Chat & Speech
        findViewById<Button>(R.id.btnWake).setOnClickListener { sendCmd("wake", 1.0) }
        findViewById<Button>(R.id.btnSleep).setOnClickListener { sendCmd("wake", 0.0) }
        findViewById<Button>(R.id.btnAskAi).setOnClickListener {
            val txt = promptInput.text.toString().trim()
            if (txt.isNotEmpty()) {
                sendCmd("prompt", text = txt)
                promptInput.text.clear()
            }
        }
        findViewById<Button>(R.id.btnSpeak).setOnClickListener {
            val txt = speakInput.text.toString().trim()
            if (txt.isNotEmpty()) {
                sendCmd("speak", text = txt)
                speakInput.text.clear()
            }
        }

        // Servos: Arms & Neck
        findViewById<Button>(R.id.btnHello).setOnClickListener { sendCmd("gesture", text = "hello") }
        findViewById<Button>(R.id.btnNamaste).setOnClickListener { sendCmd("gesture", text = "namaste") }
        findViewById<Button>(R.id.btnWow).setOnClickListener { sendCmd("gesture", text = "wow") }
        findViewById<Button>(R.id.btnNeutral).setOnClickListener { sendCmd("gesture", text = "neutral") }

        findViewById<Button>(R.id.btnNeckLeft).setOnClickListener { nudgeNeck(12.0, 0.0) }
        findViewById<Button>(R.id.btnNeckRight).setOnClickListener { nudgeNeck(-12.0, 0.0) }
        findViewById<Button>(R.id.btnNeckUp).setOnClickListener { nudgeNeck(0.0, -10.0) }
        findViewById<Button>(R.id.btnNeckDown).setOnClickListener { nudgeNeck(0.0, 10.0) }
        findViewById<Button>(R.id.btnNeckCenter).setOnClickListener {
            neckPan = 90.0; neckTilt = 62.0
            sendCmd("neck", neckPan, neckTilt)
        }
        findViewById<Button>(R.id.btnTestNeck).setOnClickListener { sendCmd("test_neck") }
        trackSwitch.setOnCheckedChangeListener { _, isChecked ->
            if (!syncingSwitches) sendCmd("track", if (isChecked) 1.0 else 0.0)
        }

        // Faces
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
                    if (ok) {
                        enrollInput.text.clear()
                        pollWifiStatusOnce()
                    }
                }
            }
        }

        startWifiPolling()
    }

    private fun showTab(idx: Int) {
        panelDrive.visibility = if (idx == 0) View.VISIBLE else View.GONE
        panelAi.visibility = if (idx == 1) View.VISIBLE else View.GONE
        panelServos.visibility = if (idx == 2) View.VISIBLE else View.GONE
        panelFaces.visibility = if (idx == 3) View.VISIBLE else View.GONE
    }

    private fun nudgeNeck(dp: Double, dt: Double) {
        neckPan = (neckPan + dp).coerceIn(35.0, 145.0)
        neckTilt = (neckTilt + dt).coerceIn(35.0, 95.0)
        sendCmd("neck", neckPan, neckTilt)
    }

    private fun sendCmd(type: String, a: Double = 0.0, b: Double = 0.0, text: String = "") {
        if (useBluetooth && btClient.isConnected) {
            val line = when (type) {
                "stop" -> "S"
                "move" -> "M:$text"
                "gesture" -> "G:$text"
                "neck" -> String.format(Locale.US, "N:%.1f,%.1f", a, b)
                "track" -> if (a > 0.5) "T:1" else "T:0"
                "speak" -> "W:$text"
                "prompt" -> "Q:$text"
                "wake" -> if (a > 0.5) "A:1" else "A:0"
                "autonomous" -> if (a > 0.5) "AU:1" else "AU:0"
                "patrol" -> if (a > 0.5) "PA:1" else "PA:0"
                else -> {
                    wifiClient.sendCommand(type, a, b, text)
                    return
                }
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
                    val autoOn = json.optBoolean("autonomous", true)
                    val patrolOn = json.optBoolean("patrol", false)
                    val autoPhase = json.optString("autonomous_phase", "standby")
                    val trackOn = json.optBoolean("auto_track", true)
                    neckPan = json.optDouble("pan_deg", neckPan)
                    neckTilt = json.optDouble("tilt_deg", neckTilt)

                    statusText.text = "${json.optString("robot_name", "Anushka")} | $st (${autoPhase})"
                    telemetryText.text = String.format(
                        Locale.US, "Mode: %s | Obstacle: %.0f cm %s %s",
                        if (autoOn) "AUTO" else "MANUAL",
                        dist,
                        if (blocked) "[STOP]" else "",
                        if (usr.isNotEmpty()) "| $usr" else ""
                    )
                    neckAnglesText.text = String.format(Locale.US, "Neck Pan: %.0f° | Tilt: %.0f°", neckPan, neckTilt)

                    syncingSwitches = true
                    autoSwitch.isChecked = autoOn
                    patrolSwitch.isChecked = patrolOn
                    trackSwitch.isChecked = trackOn
                    syncingSwitches = false

                    val hw = json.optJSONObject("hardware")
                    if (hw != null) {
                        hwDetailsText.text = String.format(
                            Locale.US,
                            "Driver: %s (%s)\nPCA9685 Servos: %s\nHC-SR04 Ultrasonic: %s\nHC-05 Bluetooth: %s\nCamera: %s\nPhase: %s",
                            json.optString("motor_driver", "ZK-5AD"),
                            if (hw.optBoolean("zk5ad")) "Hardware" else "Standby",
                            if (hw.optBoolean("pca9685")) "Hardware" else "Standby",
                            if (hw.optBoolean("ultrasonic")) "Hardware" else "Standby",
                            if (hw.optBoolean("hc05")) "Listening" else "Waiting",
                            if (hw.optBoolean("camera")) "Live" else "Searching",
                            autoPhase
                        )
                    }

                    val trArr = json.optJSONArray("transcript")
                    if (trArr != null && trArr.length() > 0) {
                        val sb = StringBuilder()
                        for (i in 0 until trArr.length()) {
                            val item = trArr.getJSONObject(i)
                            sb.append(item.optString("speaker")).append(": ")
                                .append(item.optString("text")).append("\n\n")
                        }
                        transcriptText.text = sb.toString().trim()
                    }

                    val facesArr = json.optJSONArray("enrolled_faces")
                    val sig = facesArr?.toString() ?: ""
                    if (sig != lastFacesSignature) {
                        lastFacesSignature = sig
                        facesContainer.removeAllViews()
                        if (facesArr != null) {
                            for (i in 0 until facesArr.length()) {
                                val fname = facesArr.getString(i)
                                val row = LinearLayout(this).apply {
                                    orientation = LinearLayout.HORIZONTAL
                                    setPadding(0, 6, 0, 6)
                                }
                                val lbl = TextView(this).apply {
                                    text = fname
                                    setTextColor(0xFFEAF0F6.toInt())
                                    textSize = 14f
                                    layoutParams = LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f)
                                }
                                val del = Button(this).apply {
                                    text = "Delete"
                                    setOnClickListener {
                                        wifiClient.deleteFace(fname) { pollWifiStatusOnce() }
                                    }
                                }
                                row.addView(lbl)
                                row.addView(del)
                                facesContainer.addView(row)
                            }
                        }
                    }
                }
            }
        }
    }

    private fun startWifiPolling() {
        handler.postDelayed(object : Runnable {
            override fun run() {
                if (!useBluetooth || !btClient.isConnected) {
                    pollWifiStatusOnce()
                    if (panelDrive.visibility == View.VISIBLE) {
                        wifiClient.fetchSnapshot { bmp ->
                            if (bmp != null) {
                                runOnUiThread { cameraPreview.setImageBitmap(bmp) }
                            }
                        }
                    }
                }
                handler.postDelayed(this, 350)
            }
        }, 400)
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
        handler.removeCallbacksAndMessages(null)
        btClient.disconnect()
    }
}
