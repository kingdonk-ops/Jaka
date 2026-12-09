package com.jakaweld.app.net

import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.sync.Mutex
import kotlinx.coroutines.sync.withLock
import kotlinx.coroutines.withContext
import org.json.JSONArray
import org.json.JSONObject
import java.io.BufferedInputStream
import java.io.ByteArrayOutputStream
import java.io.EOFException
import java.io.IOException
import java.io.InputStream
import java.io.OutputStream
import java.net.InetSocketAddress
import java.net.Socket

/**
 * Reads one JSON object at a time from a TCP stream. The JAKA controller does not
 * newline-terminate its messages, so objects are framed by counting braces
 * (ignoring braces inside strings).
 */
class JsonFramer(private val input: InputStream) {
    private val buf = ByteArrayOutputStream(16 * 1024)

    fun next(): JSONObject {
        buf.reset()
        var depth = 0
        var inString = false
        var escaped = false
        var started = false
        while (true) {
            val b = input.read()
            if (b < 0) throw EOFException("Connection closed by robot")
            val c = b.toChar()
            if (!started) {
                if (c == '{') {
                    started = true
                    depth = 1
                    buf.write(b)
                }
                continue
            }
            buf.write(b)
            if (inString) {
                when {
                    escaped -> escaped = false
                    c == '\\' -> escaped = true
                    c == '"' -> inString = false
                }
                continue
            }
            when (c) {
                '"' -> inString = true
                '{' -> depth++
                '}' -> {
                    depth--
                    if (depth == 0) return JSONObject(buf.toString("UTF-8"))
                }
            }
        }
    }
}

/** Thrown when the controller answers with a non-zero errorCode. */
class JakaCommandException(val cmd: String, val code: String, msg: String) :
    IOException("$cmd failed (errorCode $code): ${msg.ifBlank { describeError(code) }}")

fun describeError(code: String): String = when (code) {
    "1" -> "unsupported command"
    "2" -> "call failed"
    "3" -> "permission denied - check control source"
    "4" -> "power off first"
    "5" -> "power on first"
    "6" -> "disable the robot first"
    "7" -> "enable the robot first"
    "8" -> "emergency stop active"
    "9" -> "protective stop active"
    "10" -> "parameter out of range"
    "11" -> "duplicate variable name"
    "12" -> "not allowed while a program is running or paused"
    "13" -> "invalid parameter"
    else -> "unknown error"
}

/**
 * Command channel to the JAKA controller on TCP port 10001 (JAKA TCP/IP Control Protocol V3).
 * Only one client may hold port 10001; a second connection replaces the first.
 * Calls are serialised so every request is paired with its own response.
 */
class JakaClient {
    @Volatile private var socket: Socket? = null
    private var out: OutputStream? = null
    private var framer: JsonFramer? = null
    private val mutex = Mutex()

    val isConnected: Boolean
        get() = socket?.let { it.isConnected && !it.isClosed } ?: false

    suspend fun connect(host: String, port: Int = 10001) = withContext(Dispatchers.IO) {
        close()
        val s = Socket()
        s.tcpNoDelay = true
        s.connect(InetSocketAddress(host, port), 3000)
        s.soTimeout = 8000
        socket = s
        out = s.getOutputStream()
        framer = JsonFramer(BufferedInputStream(s.getInputStream()))
    }

    fun close() {
        try { socket?.close() } catch (_: Exception) { }
        socket = null
        out = null
        framer = null
    }

    /** Sends a command and returns the raw response (does not check errorCode). */
    suspend fun raw(cmd: String, params: Map<String, Any?> = emptyMap()): JSONObject =
        mutex.withLock {
            withContext(Dispatchers.IO) {
                val o = out ?: throw IOException("Not connected")
                val f = framer ?: throw IOException("Not connected")
                val json = JSONObject().put("cmdName", cmd)
                params.forEach { (k, v) -> json.put(k, toJson(v)) }
                try {
                    o.write(json.toString().toByteArray(Charsets.UTF_8))
                    o.flush()
                    var resp: JSONObject
                    var guard = 0
                    do {
                        resp = f.next()
                        guard++
                    } while (resp.optString("cmdName", cmd) != cmd && guard < 5)
                    resp
                } catch (e: IOException) {
                    close()
                    throw e
                }
            }
        }

    /** Sends a command and throws [JakaCommandException] unless errorCode is 0. */
    suspend fun call(cmd: String, params: Map<String, Any?> = emptyMap()): JSONObject {
        val r = raw(cmd, params)
        val code = r.opt("errorCode")?.toString() ?: "0"
        if (code != "0") throw JakaCommandException(cmd, code, r.optString("errorMsg"))
        return r
    }

    // ---------- Convenience wrappers ----------

    suspend fun powerOn() = call("power_on")
    suspend fun powerOff() = call("power_off")
    suspend fun enable() = call("enable_robot")
    suspend fun disable() = call("disable_robot")
    suspend fun clearError() = call("clear_error")
    suspend fun stopProgram() = call("stop_program")
    suspend fun pauseProgram() = call("pause_program")
    suspend fun resumeProgram() = call("resume_program")
    suspend fun playProgram() = call("play_program")
    suspend fun loadProgram(name: String) = call("load_program", mapOf("programName" to name))
    suspend fun programState(): String = call("get_program_state").optString("programState", "idle")
    suspend fun setRapidRate(rate: Double) = call("rapid_rate", mapOf("rate_value" to rate.coerceIn(0.0, 1.0)))
    suspend fun setAutoMode(auto: Boolean) = call("set_auto_manual_mode", mapOf("mode" to if (auto) 1 else 0))
    suspend fun setToolId(id: Int) = call("set_tool_id", mapOf("tool_id" to id))
    suspend fun setUserId(id: Int) = call("set_user_id", mapOf("user_frame_id" to id))

    suspend fun tcpPose(): List<Double> = call("get_tcp_pos").getJSONArray("tcp_pos").toDoubles()
    suspend fun jointPose(): List<Double> = call("get_joint_pos").getJSONArray("joint_pos").toDoubles()

    /** jog_mode 1 = continuous. coordMap: 0 world, 1 joint, 2 tool. axis 0..5. Sign of vel = direction. */
    suspend fun jogContinuous(coordMap: Int, axis: Int, vel: Double) =
        call("jog", mapOf("jog_mode" to 1, "coord_map" to coordMap, "jnum" to axis, "jogvel" to vel))

    /** jog_mode 2 = incremental step. */
    suspend fun jogStep(coordMap: Int, axis: Int, vel: Double, step: Double) =
        call("jog", mapOf("jog_mode" to 2, "coord_map" to coordMap, "jnum" to axis, "jogvel" to vel, "poscmd" to step))

    suspend fun jogStop(coordMap: Int, axis: Int) =
        raw("jog", mapOf("jog_mode" to 0, "coord_map" to coordMap, "jnum" to axis))

    /** Linear move. Speed mm/s, accel mm/s^2. */
    suspend fun moveL(pose: List<Double>, speed: Double, accel: Double = 200.0, relative: Boolean = false) =
        call("moveL", mapOf("relFlag" to if (relative) 1 else 0, "cartPosition" to pose, "speed" to speed, "accel" to accel, "tol" to 0))

    /** Joint-interpolated move to a Cartesian target (not a straight line). Speed deg/s. */
    suspend fun endMove(pose: List<Double>, speed: Double, accel: Double = 90.0) =
        call("end_move", mapOf("endPosition" to pose, "speed" to speed, "accel" to accel))

    /** Arc move through mid to end. */
    suspend fun moveC(mid: List<Double>, end: List<Double>, speed: Double, accel: Double = 200.0) =
        call("movc", mapOf("relFlag" to 0, "pos_mid" to mid, "pos_end" to end, "speed" to speed, "accel" to accel, "tol" to 0, "circle_mode" to 0, "circle_cnt" to 0))

    suspend fun motionState(): JSONObject = call("get_motion_state")

    suspend fun setDigitalOutput(type: Int, index: Int, on: Boolean) =
        call("set_digital_output", mapOf("type" to type, "index" to index, "value" to if (on) 1 else 0))

    suspend fun setAnalogOutput(type: Int, index: Int, value: Double) =
        call("set_analog_output", mapOf("type" to type, "index" to index, "value" to value))

    suspend fun getDigitalInput(type: Int, index: Int): Int =
        call("get_digital_input", mapOf("type" to type, "index" to index)).optInt("value", 0)

    suspend fun setUserVariable(alias: String, type: Int, value: String) =
        call("modify_user_defined_variable", mapOf("alias" to alias, "type" to type, "value" to value))

    suspend fun getUserVariable(alias: String): JSONObject =
        call("query_user_defined_variable", mapOf("alias" to alias))

    /** Stop motion if the TCP link drops (motType 2 = stop program). */
    suspend fun setNetworkWatchdog(timeoutMs: Int) =
        raw("set_network_exception_handle", mapOf("motType" to 2, "timeLimit" to timeoutMs))

    companion object {
        fun toJson(v: Any?): Any? = when (v) {
            null -> JSONObject.NULL
            is List<*> -> JSONArray().also { a -> v.forEach { a.put(toJson(it)) } }
            is DoubleArray -> JSONArray().also { a -> v.forEach { a.put(it) } }
            is Map<*, *> -> JSONObject().also { o -> v.forEach { (k, x) -> o.put(k.toString(), toJson(x)) } }
            else -> v
        }
    }
}

fun JSONArray.toDoubles(): List<Double> = List(length()) { optDouble(it, 0.0) }
fun JSONArray.toInts(): List<Int> = List(length()) { optInt(it, 0) }
