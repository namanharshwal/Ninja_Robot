package com.ninjarobot.controller

import android.graphics.Bitmap
import android.graphics.BitmapFactory
import org.json.JSONObject
import java.io.OutputStreamWriter
import java.net.HttpURLConnection
import java.net.URL
import java.util.concurrent.Executors

class WifiControlClient {

    private val executor = Executors.newCachedThreadPool()
    @Volatile var baseUrl: String = "http://192.168.1.100:8080"

    fun sendCommand(type: String, a: Double = 0.0, b: Double = 0.0, text: String = "",
                    onDone: ((Boolean, String) -> Unit)? = null) {
        executor.execute {
            try {
                val url = URL("$baseUrl/api/command")
                val conn = (url.openConnection() as HttpURLConnection).apply {
                    requestMethod = "POST"
                    connectTimeout = 1500
                    readTimeout = 1500
                    doOutput = true
                    setRequestProperty("Content-Type", "application/json")
                }
                val payload = JSONObject().apply {
                    put("type", type)
                    put("a", a)
                    put("b", b)
                    put("text", text)
                }.toString()
                OutputStreamWriter(conn.outputStream).use { it.write(payload) }
                val ok = conn.responseCode in 200..299
                conn.disconnect()
                onDone?.invoke(ok, if (ok) "OK" else "HTTP ${conn.responseCode}")
            } catch (ex: Exception) {
                onDone?.invoke(false, ex.message ?: "Network error")
            }
        }
    }

    fun fetchStatus(onResult: (JSONObject?) -> Unit) {
        executor.execute {
            try {
                val url = URL("$baseUrl/api/status")
                val conn = (url.openConnection() as HttpURLConnection).apply {
                    requestMethod = "GET"
                    connectTimeout = 1500
                    readTimeout = 1500
                }
                if (conn.responseCode == 200) {
                    val body = conn.inputStream.bufferedReader().use { it.readText() }
                    conn.disconnect()
                    onResult(JSONObject(body))
                } else {
                    conn.disconnect()
                    onResult(null)
                }
            } catch (_: Exception) {
                onResult(null)
            }
        }
    }

    fun fetchSnapshot(onResult: (Bitmap?) -> Unit) {
        executor.execute {
            try {
                val url = URL("$baseUrl/snapshot.jpg?t=${System.currentTimeMillis()}")
                val conn = (url.openConnection() as HttpURLConnection).apply {
                    requestMethod = "GET"
                    connectTimeout = 1200
                    readTimeout = 1500
                }
                if (conn.responseCode == 200) {
                    val bmp = conn.inputStream.use { BitmapFactory.decodeStream(it) }
                    conn.disconnect()
                    onResult(bmp)
                } else {
                    conn.disconnect()
                    onResult(null)
                }
            } catch (_: Exception) {
                onResult(null)
            }
        }
    }

    fun enrollFace(name: String, onDone: (Boolean, String) -> Unit) {
        executor.execute {
            try {
                val url = URL("$baseUrl/api/faces/enroll")
                val conn = (url.openConnection() as HttpURLConnection).apply {
                    requestMethod = "POST"
                    connectTimeout = 3000
                    readTimeout = 3000
                    doOutput = true
                    setRequestProperty("Content-Type", "application/json")
                }
                val payload = JSONObject().apply { put("name", name) }.toString()
                OutputStreamWriter(conn.outputStream).use { it.write(payload) }
                val ok = conn.responseCode in 200..299
                val body = (if (ok) conn.inputStream else conn.errorStream)
                    ?.bufferedReader()?.use { it.readText() } ?: ""
                conn.disconnect()
                val msg = try { JSONObject(body).optString("message", body) } catch (_: Exception) { body }
                onDone(ok, msg)
            } catch (ex: Exception) {
                onDone(false, ex.message ?: "Error")
            }
        }
    }

    fun deleteFace(name: String, onDone: (Boolean) -> Unit) {
        executor.execute {
            try {
                val url = URL("$baseUrl/api/faces/delete")
                val conn = (url.openConnection() as HttpURLConnection).apply {
                    requestMethod = "POST"
                    connectTimeout = 2000
                    readTimeout = 2000
                    doOutput = true
                    setRequestProperty("Content-Type", "application/json")
                }
                val payload = JSONObject().apply { put("name", name) }.toString()
                OutputStreamWriter(conn.outputStream).use { it.write(payload) }
                val ok = conn.responseCode in 200..299
                conn.disconnect()
                onDone(ok)
            } catch (_: Exception) {
                onDone(false)
            }
        }
    }
}
