package com.jakaweld.app

import android.app.Application
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateListOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import androidx.lifecycle.AndroidViewModel
import androidx.lifecycle.viewModelScope
import com.jakaweld.app.data.AppSettings
import com.jakaweld.app.data.PointKind
import com.jakaweld.app.data.PoseFormat
import com.jakaweld.app.data.Seam
import com.jakaweld.app.data.Store
import com.jakaweld.app.data.WeldProgram
import com.jakaweld.app.data.WeldControl
import com.jakaweld.app.net.JakaClient
import com.jakaweld.app.net.RobotStatus
import com.jakaweld.app.net.StatusStream
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.NonCancellable
import kotlinx.coroutines.delay
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale

enum class JogFrame(val label: String, val coordMap: Int) { BASE("Base", 0), TOOL("Tool", 2), JOINT("Joint", 1) }

private val AXES = listOf("x", "y", "z", "rx", "ry", "rz")

class WeldViewModel(app: Application) : AndroidViewModel(app) {
    private val store = Store(app)
    val client = JakaClient()
    private val stream = StatusStream(viewModelScope)

    var settings by mutableStateOf(store.loadSettings()); private set
    var programs by mutableStateOf(store.loadPrograms()); private set

    var connected by mutableStateOf(false); private set
    var connecting by mutableStateOf(false); private set
    var status by mutableStateOf(RobotStatus()); private set
    var robotInfo by mutableStateOf(""); private set
    var connectMessage by mutableStateOf(""); private set
    val logLines = mutableStateListOf<String>()

    // Control-stick style selections
    var selProgram by mutableStateOf(0)   // 0..8 -> P1..P9
    var selSeam by mutableStateOf(0)      // 0..8 -> S1..S9

    // Jog
    var jogFrame by mutableStateOf(JogFrame.BASE)
    var jogRotation by mutableStateOf(false)
    var jogStep by mutableStateOf(0.0)    // 0 = continuous
    var speedOverride by mutableStateOf(30f)
    private var activeJog: Pair<Int, Int>? = null

    // Weld run
    var dryRun by mutableStateOf(true)
    var running by mutableStateOf(false); private set
    var runInfo by mutableStateOf(""); private set
    private var runJob: Job? = null

    private val tf = SimpleDateFormat("HH:mm:ss", Locale.US)

    fun log(msg: String) {
        logLines.add(0, "${tf.format(Date())}  $msg")
        while (logLines.size > 300) logLines.removeAt(logLines.lastIndex)
    }

    private fun act(label: String, block: suspend () -> Unit) {
        viewModelScope.launch {
            try { block() } catch (e: Exception) {
                log("$label: ${e.message}")
                checkLink()
            }
        }
    }

    private fun checkLink() {
        if (connected && !client.isConnected) {
            connected = false
            log("Command link lost")
        }
    }

    // ---------------- Settings / programs ----------------

    fun updateSettings(s: AppSettings) { settings = s; store.saveSettings(s) }

    fun currentSeam(): Seam = programs[selProgram].seams[selSeam]

    fun updateSeam(p: Int = selProgram, s: Int = selSeam, f: (Seam) -> Seam) {
        val prog = programs[p]
        val seams = prog.seams.toMutableList().also { it[s] = f(it[s]) }
        programs = programs.toMutableList().also { it[p] = WeldProgram(seams) }
        store.savePrograms(programs)
    }

    // ---------------- Connection ----------------

    fun connect() {
        if (connecting) return
        connecting = true
        connectMessage = "Connecting to ${settings.host}…"
        viewModelScope.launch {
            try {
                client.connect(settings.host)
                connectMessage = "Connected"
                connected = true
                log("Connected to ${settings.host}:10001")
                stream.start(settings.host, onStatus = { s -> status = s }, onError = { e -> viewModelScope.launch { log(e) } })
                runCatching {
                    val v = client.call("get_version")
                    robotInfo = "${v.optString("robot_name")}  ${v.optString("robot_id")}  ctrl ${v.optString("version")}"
                    log("Robot: $robotInfo")
                }
                runCatching { client.setNetworkWatchdog(settings.watchdogMs) }
                if (settings.toolId >= 0) runCatching { client.setToolId(settings.toolId) }.onSuccess { log("Tool frame ${settings.toolId} selected") }
                if (settings.userId >= 0) runCatching { client.setUserId(settings.userId) }.onSuccess { log("User frame ${settings.userId} selected") }
            } catch (e: Exception) {
                connected = false
                val why = when (e) {
                    is java.net.SocketTimeoutException -> "no answer from ${settings.host} (wrong IP, or this device is not on the robot network)"
                    is java.net.ConnectException -> "${settings.host} refused the connection (cabinet still booting, or wrong device)"
                    is java.net.NoRouteToHostException -> "no route to ${settings.host} (not on the robot network/subnet)"
                    else -> e.message ?: e.toString()
                }
                connectMessage = "Connect failed: $why"
                log("Connect failed: $why")
            } finally {
                connecting = false
            }
        }
    }

    fun disconnect() {
        stopAll()
        runJob?.cancel()
        stream.stop()
        client.close()
        connected = false
        log("Disconnected")
    }

    // ---------------- Basic robot control ----------------

    fun powerOn() = act("Power on") { client.powerOn(); log("Power on") }
    fun powerOff() = act("Power off") { client.powerOff(); log("Power off") }
    fun enable() = act("Enable") { client.enable(); log("Robot enabled") }
    fun disable() = act("Disable") { client.disable(); log("Robot disabled") }
    fun clearError() = act("Clear error") { client.clearError(); log("Errors cleared") }
    fun setAuto(auto: Boolean) = act("Mode") { client.setAutoMode(auto); log(if (auto) "Automatic mode" else "Manual mode") }
    fun applySpeedOverride() = act("Speed") { client.setRapidRate(speedOverride / 100.0); log("Speed override ${speedOverride.toInt()}%") }

    /** Big red STOP: halts any program or motion. Hardware E-stop remains the primary safety device. */
    fun stopAll() {
        runJob?.cancel()
        viewModelScope.launch(Dispatchers.IO + NonCancellable) {
            outputsOff()
            activeJog?.let { (c, a) -> runCatching { client.jogStop(c, a) } }
            activeJog = null
            runCatching { client.stopProgram() }
            withContext(Dispatchers.Main) { log("STOP sent"); running = false; runInfo = "Stopped" }
        }
    }

    /** Called when the app leaves the foreground (headset taken off, Meta button, another app). */
    fun onAppPaused() {
        jogRelease()
        if (running) {
            log("App paused during a run: stopping")
            stopAll()
        }
    }

    /** True while the app has the arc output switched on. */
    @Volatile private var arcOn = false

    /**
     * Switches arc, gas and wire outputs off. If the command link has dropped it reconnects once
     * and tries again, because a hardwired arc stays on until someone switches it off.
     */
    private suspend fun outputsOff() {
        val outs = listOf(
            settings.arcDoType to settings.arcDoIndex,
            settings.gasDoType to settings.gasDoIndex,
            settings.wireFeedDoType to settings.wireFeedDoIndex,
            settings.wireRetractDoType to settings.wireRetractDoIndex,
        ).filter { it.second > 0 }
        if (outs.isEmpty()) return
        suspend fun attempt(): Boolean = outs.map { (t, i) -> runCatching { client.setDigitalOutput(t, i, false) }.isSuccess }.first()
        var ok = attempt()
        if (!ok) {
            runCatching { client.connect(settings.host) }
            ok = attempt()
        }
        if (ok) arcOn = false
        withContext(Dispatchers.Main) {
            if (!ok && settings.arcDoIndex > 0) log("WARNING: could not switch the arc output off. Use the E-stop / welder switch.")
        }
    }

    // ---------------- Jog (welding control stick) ----------------

    private fun jogAxis(axisInGroup: Int): Int =
        if (jogFrame == JogFrame.JOINT) axisInGroup else axisInGroup + if (jogRotation) 3 else 0

    fun jogPress(axisInGroup: Int, positive: Boolean) {
        if (!connected || running) return
        val axis = jogAxis(axisInGroup)
        val coord = jogFrame.coordMap
        val rot = jogFrame == JogFrame.JOINT || jogRotation
        val vel = (if (rot) settings.rotJogSpeed else settings.linearJogSpeed) * if (positive) 1 else -1
        // Record the active axis before the call so a quick release always sends the stop.
        // Calls are serialised in order by the client's mutex, so the stop follows the start.
        val prev = activeJog
        val step = jogStep
        activeJog = if (step > 0) null else coord to axis
        act("Jog") {
            prev?.let { (c, a) -> client.jogStop(c, a) }
            if (step > 0) client.jogStep(coord, axis, kotlin.math.abs(vel), if (positive) step else -step)
            else client.jogContinuous(coord, axis, vel)
        }
    }

    fun jogRelease() {
        val j = activeJog ?: return
        activeJog = null
        viewModelScope.launch(NonCancellable) { runCatching { client.jogStop(j.first, j.second) } }
    }

    fun changeJogSpeed(up: Boolean) {
        val f = if (up) 1.5 else 1 / 1.5
        updateSettings(
            settings.copy(
                linearJogSpeed = (settings.linearJogSpeed * f).coerceIn(1.0, 250.0),
                rotJogSpeed = (settings.rotJogSpeed * f).coerceIn(1.0, 90.0),
            )
        )
    }

    // ---------------- Teach ----------------

    fun teach(kind: PointKind) = act("Teach") {
        val pose = client.tcpPose()
        updateSeam { it.copy(points = it.points + (kind to pose)) }
        log("P${selProgram + 1} S${selSeam + 1} ${kind.label} recorded")
    }

    fun clearPoint(kind: PointKind) = updateSeam { it.copy(points = it.points - kind) }

    fun goTo(kind: PointKind) {
        val pose = currentSeam().points[kind] ?: return
        act("Move") {
            if (kind == PointKind.SAFE1 || kind == PointKind.SAFE2) client.endMove(pose, settings.travelJointSpeed)
            else client.moveL(pose, settings.approachSpeed)
            log("Moving to ${kind.label}")
        }
    }

    // ---------------- Weld execution ----------------

    private suspend fun waitMotionDone(timeoutMs: Long = 180_000) {
        delay(250)
        val t0 = System.currentTimeMillis()
        while (System.currentTimeMillis() - t0 < timeoutMs) {
            if (status.estop) throw IllegalStateException("Emergency stop")
            if (status.protectiveStop) throw IllegalStateException("Protective stop")
            if (arcOn) {
                if (status.hasError) throw IllegalStateException("Robot error ${status.errCode} while welding")
                if (System.currentTimeMillis() - status.received > 1500) throw IllegalStateException("Lost robot status while welding")
                if (settings.arcOkDiIndex > 0 && client.getDigitalInput(settings.arcOkDiType, settings.arcOkDiIndex) != 1)
                    throw IllegalStateException("Arc lost (arc-OK input dropped)")
            }
            val m = client.motionState()
            if (m.optBoolean("inpos", false) && m.optInt("queue", 0) == 0) return
            delay(120)
        }
        throw IllegalStateException("Motion timeout")
    }

    /** Moves along the taught path with no welding at all (no program, no arc). */
    fun pathCheck() {
        val seam = currentSeam()
        if (!seam.isComplete()) { log("Seam is missing points"); return }
        startRun("Path check P${selProgram + 1} S${selSeam + 1}") {
            val p = seam.points
            runInfo = "To safe point 1"; client.endMove(p[PointKind.SAFE1]!!, settings.travelJointSpeed); waitMotionDone()
            runInfo = "Approach start"; client.moveL(p[PointKind.START]!!, settings.approachSpeed); waitMotionDone()
            runInfo = "Along seam (no arc)"
            if (seam.arc) client.moveC(p[PointKind.MID]!!, p[PointKind.END]!!, seam.weldSpeed)
            else client.moveL(p[PointKind.END]!!, seam.weldSpeed)
            waitMotionDone()
            runInfo = "Retract to safe point 2"; client.moveL(p[PointKind.SAFE2]!!, settings.approachSpeed); waitMotionDone()
        }
    }

    fun runProgram(allSeams: Boolean) {
        val prog = programs[selProgram]
        val list = if (allSeams) prog.seams.withIndex().filter { it.value.include && it.value.isComplete() }
        else listOf(IndexedValue(selSeam, currentSeam())).filter { it.value.isComplete() }
        if (list.isEmpty()) { log("No complete seams to run"); return }
        if (settings.weldControl == WeldControl.DIRECT_IO) runDirect(list) else runKitProgram(list)
    }

    /**
     * Direct IO welding, run entirely from the app:
     * safe 1 -> start -> gas -> arc -> (arc OK) -> weld move -> crater -> arc off -> post-flow -> safe 2.
     * Any error, STOP, pause or lost link switches the outputs off.
     */
    private fun runDirect(list: List<IndexedValue<Seam>>) {
        val st = settings
        if (!dryRun && st.arcDoIndex <= 0) { log("Set the Arc start output in Setup first"); return }
        val mode = if (dryRun) "DRY RUN" else "WELD"
        startRun("$mode P${selProgram + 1}: ${list.size} seam(s) (direct IO)") {
            try {
                for ((i, seam) in list) {
                    val p = seam.points
                    val tag = "$mode P${selProgram + 1} S${i + 1}"
                    runInfo = "$tag: to safe point 1"; client.endMove(p[PointKind.SAFE1]!!, st.travelJointSpeed); waitMotionDone()
                    runInfo = "$tag: approach start"; client.moveL(p[PointKind.START]!!, st.approachSpeed); waitMotionDone()
                    if (!dryRun) {
                        if (st.aoCurrentIndex > 0) client.setAnalogOutput(st.aoCurrentType, st.aoCurrentIndex, seam.aoCurrent)
                        if (st.aoVoltageIndex > 0) client.setAnalogOutput(st.aoVoltageType, st.aoVoltageIndex, seam.aoVoltage)
                        if (st.gasDoIndex > 0) {
                            runInfo = "$tag: pre-flow"
                            client.setDigitalOutput(st.gasDoType, st.gasDoIndex, true)
                            delay((st.preFlowS * 1000).toLong())
                        }
                        runInfo = "$tag: ARC START"
                        arcOn = true
                        client.setDigitalOutput(st.arcDoType, st.arcDoIndex, true)
                        if (st.arcOkDiIndex > 0) {
                            val t0 = System.currentTimeMillis()
                            while (client.getDigitalInput(st.arcOkDiType, st.arcOkDiIndex) != 1) {
                                if (System.currentTimeMillis() - t0 > (st.arcOkTimeoutS * 1000).toLong())
                                    throw IllegalStateException("Arc did not strike within ${st.arcOkTimeoutS}s")
                                delay(40)
                            }
                        }
                        delay((st.arcStartDwellS * 1000).toLong())
                    }
                    runInfo = "$tag: ${if (dryRun) "along seam (no arc)" else "WELDING"}"
                    if (seam.arc) client.moveC(p[PointKind.MID]!!, p[PointKind.END]!!, seam.weldSpeed)
                    else client.moveL(p[PointKind.END]!!, seam.weldSpeed)
                    waitMotionDone()
                    if (!dryRun) {
                        runInfo = "$tag: crater fill"
                        delay((st.craterS * 1000).toLong())
                        client.setDigitalOutput(st.arcDoType, st.arcDoIndex, false)
                        arcOn = false
                        runInfo = "$tag: post-flow"
                        delay((st.postFlowS * 1000).toLong())
                        if (st.gasDoIndex > 0) client.setDigitalOutput(st.gasDoType, st.gasDoIndex, false)
                    }
                    runInfo = "$tag: retract to safe point 2"; client.moveL(p[PointKind.SAFE2]!!, st.approachSpeed); waitMotionDone()
                    log("Seam S${i + 1} done")
                }
            } finally {
                withContext(NonCancellable) {
                    if (arcOn || !dryRun) outputsOff()
                }
            }
        }
    }

    /** Runs the welding-kit template program on the controller once per seam. */
    private fun runKitProgram(list: List<IndexedValue<Seam>>) {
        val mode = if (dryRun) "DRY RUN" else "WELD"
        startRun("$mode P${selProgram + 1}: ${list.size} seam(s)") {
            runInfo = "Checking controller variables"
            checkVariables()
            client.loadProgram(settings.templateProgram)
            for ((i, seam) in list) {
                runInfo = "$mode  P${selProgram + 1} S${i + 1}: writing variables"
                writeSeamVariables(i, seam)
                runInfo = "$mode  P${selProgram + 1} S${i + 1}: running"
                client.playProgram()
                waitProgramIdle()
                log("Seam S${i + 1} done")
            }
        }
    }

    private suspend fun waitProgramIdle() {
        val t0 = System.currentTimeMillis()
        var started = false
        while (true) {
            delay(300)
            if (status.estop) throw IllegalStateException("Emergency stop")
            if (status.protectiveStop) throw IllegalStateException("Protective stop")
            val st = client.programState()
            if (st != "idle") started = true
            if (st == "idle" && (started || System.currentTimeMillis() - t0 > 2000)) return
        }
    }

    /** Every variable the template program needs, with the type the controller should report. */
    private fun requiredVariables(): List<Pair<String, Int>> {
        val px = settings.varPrefix
        val list = mutableListOf<Pair<String, Int>>()
        for (k in PointKind.values()) {
            when (settings.poseFormat) {
                PoseFormat.POSE_VARIABLE -> list += (px + k.key) to 3
                PoseFormat.SIX_NUMBERS -> AXES.forEach { a -> list += "${px}${k.key}_$a" to 0 }
            }
        }
        listOf("arc", "weld_task", "arc_end_task", "weave_task", "speed", "dry_run", "prog", "seam")
            .forEach { list += (px + it) to 0 }
        return list
    }

    /** Queries each variable; throws with a clear list of anything missing or of the wrong type. */
    private suspend fun checkVariables(): Int {
        val missing = mutableListOf<String>()
        val wrongType = mutableListOf<String>()
        val req = requiredVariables()
        for ((alias, type) in req) {
            val r = client.raw("query_user_defined_variable", mapOf("alias" to alias))
            val code = r.opt("errorCode")?.toString() ?: "0"
            if (code != "0") missing += alias
            else if (r.has("type") && r.optInt("type", type) != type) wrongType += "$alias (is type ${r.optInt("type")}, needs $type)"
        }
        if (missing.isNotEmpty() || wrongType.isNotEmpty()) {
            val sb = StringBuilder()
            if (missing.isNotEmpty()) sb.append("Create these user-defined variables in Coboπ: ${missing.joinToString(", ")}. ")
            if (wrongType.isNotEmpty()) sb.append("Wrong type: ${wrongType.joinToString(", ")}. ")
            sb.append("(0 = Number, 3 = Pose)")
            throw IllegalStateException(sb.toString())
        }
        return req.size
    }

    private suspend fun writeSeamVariables(seamIdx: Int, seam: Seam) {
        val px = settings.varPrefix
        val pts = seam.points
        for (k in PointKind.values()) {
            val pose = pts[k] ?: pts[PointKind.START]!!
            writePose(px + k.key, pose)
        }
        num(px + "arc", if (seam.arc) 1.0 else 0.0)
        num(px + "weld_task", seam.weldTask.toDouble())
        num(px + "arc_end_task", seam.arcEndTask.toDouble())
        num(px + "weave_task", seam.weaveTask.toDouble())
        num(px + "speed", seam.weldSpeed)
        num(px + "dry_run", if (dryRun) 1.0 else 0.0)
        num(px + "prog", (selProgram + 1).toDouble())
        num(px + "seam", (seamIdx + 1).toDouble())
    }

    private suspend fun setVar(alias: String, type: Int, value: String) {
        try {
            client.setUserVariable(alias, type, value)
        } catch (e: Exception) {
            throw IllegalStateException("Writing '$alias' failed: ${e.message}")
        }
    }

    private suspend fun num(alias: String, v: Double) = setVar(alias, 0, v.toString())

    private suspend fun writePose(alias: String, pose: List<Double>) {
        when (settings.poseFormat) {
            PoseFormat.POSE_VARIABLE -> setVar(alias, 3, pose.joinToString(",", "[", "]"))
            PoseFormat.SIX_NUMBERS -> AXES.forEachIndexed { i, a -> num("${alias}_$a", pose[i]) }
        }
    }

    /** Checks the variables exist, writes the current seam, and reads one back. */
    fun testVariables() = startRun("Check variables") {
        val n = checkVariables()
        log("All $n variables found on the controller")
        val seam = currentSeam()
        if (!seam.isComplete()) { log("Teach the seam to test writing"); return@startRun }
        writeSeamVariables(selSeam, seam)
        val alias = settings.varPrefix + if (settings.poseFormat == PoseFormat.POSE_VARIABLE) "start" else "start_x"
        val r = client.getUserVariable(alias)
        log("Write OK. $alias = ${r.opt("value")}")
    }

    private fun startRun(name: String, block: suspend () -> Unit) {
        if (!connected || running) return
        running = true
        runInfo = name
        log("Start: $name")
        runJob = viewModelScope.launch {
            try {
                block()
                log("Finished: $name"); runInfo = "Finished"
            } catch (e: kotlinx.coroutines.CancellationException) {
                runInfo = "Cancelled"
            } catch (e: Exception) {
                log("$name stopped: ${e.message}"); runInfo = "Error: ${e.message}"
                withContext(NonCancellable) { runCatching { client.stopProgram() } }
                checkLink()
            } finally {
                running = false
            }
        }
    }

    fun pauseRun() = act("Pause") { client.pauseProgram(); log("Paused") }
    fun resumeRun() = act("Resume") { client.resumeProgram(); log("Resumed") }

    // ---------------- Quick controls (hardwired DO) ----------------

    fun holdOutput(type: Int, index: Int, on: Boolean, name: String) {
        if (index <= 0) { if (on) log("$name output not configured in Setup"); return }
        viewModelScope.launch(NonCancellable) {
            try { client.setDigitalOutput(type, index, on) } catch (e: Exception) { log("$name: ${e.message}") }
        }
    }

    override fun onCleared() {
        stream.stop()
        client.close()
    }
}
