package com.jakaweld.app.net

import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.delay
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import org.json.JSONObject
import java.io.BufferedInputStream
import java.net.InetSocketAddress
import java.net.Socket

/** Snapshot of the data the controller pushes on port 10000. */
data class RobotStatus(
    val tcp: List<Double> = List(6) { 0.0 },
    val joints: List<Double> = List(6) { 0.0 },
    val enabled: Boolean = false,
    val powered: Boolean = false,
    val estop: Boolean = false,
    val protectiveStop: Boolean = false,
    val paused: Boolean = false,
    val inPos: Boolean = true,
    val errCode: String = "0x0",
    val errMsg: String = "",
    val rapidRate: Double = 0.0,
    val toolId: Int = 0,
    val userId: Int = 0,
    val tcpSpeed: Double = 0.0,
    val din: List<Int> = emptyList(),
    val dout: List<Int> = emptyList(),
    val received: Long = 0L,
) {
    val hasError: Boolean get() = errCode != "0x0" && errCode != "0" && errCode.isNotBlank()

    companion object {
        fun parse(o: JSONObject): RobotStatus = RobotStatus(
            tcp = o.optJSONArray("actual_position")?.toDoubles() ?: List(6) { 0.0 },
            joints = o.optJSONArray("joint_actual_position")?.toDoubles() ?: List(6) { 0.0 },
            enabled = o.optBoolean("enabled", false),
            powered = o.optInt("powered_on", 0) == 1,
            estop = o.optInt("emergency_stop", 0) == 1,
            protectiveStop = o.optInt("protective_stop", 0) == 1,
            paused = o.optBoolean("paused", false),
            inPos = o.optBoolean("inpos", true),
            errCode = o.optString("errcode", "0x0"),
            errMsg = o.optString("errmsg", ""),
            rapidRate = o.optDouble("rapidrate", 0.0),
            toolId = o.optInt("current_tool_id", 0),
            userId = o.optInt("current_user_id", 0),
            tcpSpeed = o.optDouble("curr_tcp_trans_vel", 0.0),
            din = o.optJSONArray("din")?.toInts() ?: emptyList(),
            dout = o.optJSONArray("dout")?.toInts() ?: emptyList(),
            received = System.currentTimeMillis(),
        )
    }
}

/**
 * Listens on port 10000 and reports status at most every [minIntervalMs].
 * Reconnects automatically while the job is active.
 */
class StatusStream(private val scope: CoroutineScope) {
    private var job: Job? = null
    @Volatile private var socket: Socket? = null

    fun start(
        host: String,
        minIntervalMs: Long = 100,
        onStatus: (RobotStatus) -> Unit,
        onError: (String) -> Unit,
    ) {
        stop()
        job = scope.launch(Dispatchers.IO) {
            while (isActive) {
                try {
                    val s = Socket()
                    s.connect(InetSocketAddress(host, 10000), 3000)
                    s.soTimeout = 5000
                    socket = s
                    val framer = JsonFramer(BufferedInputStream(s.getInputStream(), 64 * 1024))
                    var last = 0L
                    while (isActive) {
                        val o = framer.next()
                        val now = System.currentTimeMillis()
                        if (now - last >= minIntervalMs) {
                            last = now
                            onStatus(RobotStatus.parse(o))
                        }
                    }
                } catch (e: Exception) {
                    if (isActive) onError("Status link: ${e.message}")
                } finally {
                    try { socket?.close() } catch (_: Exception) { }
                    socket = null
                }
                delay(1500)
            }
        }
    }

    fun stop() {
        job?.cancel()
        job = null
        try { socket?.close() } catch (_: Exception) { }
        socket = null
    }
}
