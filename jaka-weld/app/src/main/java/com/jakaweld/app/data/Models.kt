package com.jakaweld.app.data

import android.content.Context
import org.json.JSONArray
import org.json.JSONObject

/** The five points the JAKA welding control stick records for each seam. */
enum class PointKind(val label: String, val short: String, val key: String) {
    SAFE1("Safe point 1", "S1", "safe1"),
    START("Weld start", "Start", "start"),
    MID("Weld mid (arc seams)", "Mid", "mid"),
    END("Weld end", "End", "end"),
    SAFE2("Safe point 2", "S2", "safe2"),
}

data class Seam(
    val points: Map<PointKind, List<Double>> = emptyMap(),
    val arc: Boolean = false,
    /** Welding-kit task number: JOB task (JOB mode) or arc-start/weld task (Program mode). */
    val weldTask: Int = 1,
    /** Program mode only: arc-end task number. */
    val arcEndTask: Int = 1,
    /** Weaving task number, 0 = no weaving. */
    val weaveTask: Int = 0,
    /** Travel speed while welding, mm/s (kit max 500). */
    val weldSpeed: Double = 6.0,
    val include: Boolean = true,
    /** Direct IO: analog command to the welder (volts at the AO), e.g. wire speed/current and voltage trim. */
    val aoCurrent: Double = 0.0,
    val aoVoltage: Double = 0.0,
) {
    fun isComplete(): Boolean {
        val needed = mutableListOf(PointKind.SAFE1, PointKind.START, PointKind.END, PointKind.SAFE2)
        if (arc) needed += PointKind.MID
        return needed.all { points.containsKey(it) }
    }
}

data class WeldProgram(val seams: List<Seam> = List(9) { Seam() })

enum class PoseFormat { POSE_VARIABLE, SIX_NUMBERS }

/** DIRECT_IO: the app drives a hardwired welder through cabinet IO (no Coboπ needed).
 *  WELDING_KIT: the app runs a JAKA welding-kit template program (needs Coboπ + licence). */
enum class WeldControl { DIRECT_IO, WELDING_KIT }

data class AppSettings(
    val host: String = "10.5.5.100",   // usual address on the cabinet Wi-Fi / LAN1
    val toolId: Int = -1,            // -1 = leave unchanged
    val userId: Int = -1,
    val templateProgram: String = "weld_template.jks",
    val varPrefix: String = "wp_",
    val poseFormat: PoseFormat = PoseFormat.SIX_NUMBERS,  // plain numbers in mm/deg: safest format
    val jobMode: Boolean = true,     // true = JOB welding, false = Program welding
    val linearJogSpeed: Double = 20.0,   // mm/s
    val rotJogSpeed: Double = 10.0,      // deg/s
    val approachSpeed: Double = 50.0,    // mm/s for moveL to start/away
    val travelJointSpeed: Double = 20.0, // deg/s for moves to safe points
    // Quick-control outputs (hardwired welders). index 0 = not configured.
    val gasDoType: Int = 0, val gasDoIndex: Int = 0,
    val wireFeedDoType: Int = 0, val wireFeedDoIndex: Int = 0,
    val wireRetractDoType: Int = 0, val wireRetractDoIndex: Int = 0,
    val watchdogMs: Int = 1000,
    val weldControl: WeldControl = WeldControl.DIRECT_IO,
    // Direct IO welding. index 0 = not configured.
    val arcDoType: Int = 0, val arcDoIndex: Int = 0,
    val arcOkDiType: Int = 0, val arcOkDiIndex: Int = 0,
    val aoCurrentType: Int = 0, val aoCurrentIndex: Int = 0,
    val aoVoltageType: Int = 0, val aoVoltageIndex: Int = 0,
    val preFlowS: Double = 0.5,
    val arcOkTimeoutS: Double = 2.0,
    val arcStartDwellS: Double = 0.2,
    val craterS: Double = 0.3,
    val postFlowS: Double = 1.0,
)

/** Simple persistence in SharedPreferences as JSON. */
class Store(context: Context) {
    private val prefs = context.getSharedPreferences("jaka_weld", Context.MODE_PRIVATE)

    fun loadSettings(): AppSettings {
        val s = prefs.getString("settings", null) ?: return AppSettings()
        return try {
            val o = JSONObject(s)
            val d = AppSettings()
            AppSettings(
                host = o.optString("host", d.host),
                toolId = o.optInt("toolId", d.toolId),
                userId = o.optInt("userId", d.userId),
                templateProgram = o.optString("templateProgram", d.templateProgram),
                varPrefix = o.optString("varPrefix", d.varPrefix),
                poseFormat = runCatching { PoseFormat.valueOf(o.optString("poseFormat2")) }.getOrDefault(d.poseFormat),
                jobMode = o.optBoolean("jobMode", d.jobMode),
                linearJogSpeed = o.optDouble("linearJogSpeed", d.linearJogSpeed),
                rotJogSpeed = o.optDouble("rotJogSpeed", d.rotJogSpeed),
                approachSpeed = o.optDouble("approachSpeed", d.approachSpeed),
                travelJointSpeed = o.optDouble("travelJointSpeed", d.travelJointSpeed),
                gasDoType = o.optInt("gasDoType", 0), gasDoIndex = o.optInt("gasDoIndex", 0),
                wireFeedDoType = o.optInt("wireFeedDoType", 0), wireFeedDoIndex = o.optInt("wireFeedDoIndex", 0),
                wireRetractDoType = o.optInt("wireRetractDoType", 0), wireRetractDoIndex = o.optInt("wireRetractDoIndex", 0),
                watchdogMs = o.optInt("watchdogMs", d.watchdogMs),
                weldControl = runCatching { WeldControl.valueOf(o.optString("weldControl")) }.getOrDefault(d.weldControl),
                arcDoType = o.optInt("arcDoType", 0), arcDoIndex = o.optInt("arcDoIndex", 0),
                arcOkDiType = o.optInt("arcOkDiType", 0), arcOkDiIndex = o.optInt("arcOkDiIndex", 0),
                aoCurrentType = o.optInt("aoCurrentType", 0), aoCurrentIndex = o.optInt("aoCurrentIndex", 0),
                aoVoltageType = o.optInt("aoVoltageType", 0), aoVoltageIndex = o.optInt("aoVoltageIndex", 0),
                preFlowS = o.optDouble("preFlowS", d.preFlowS),
                arcOkTimeoutS = o.optDouble("arcOkTimeoutS", d.arcOkTimeoutS),
                arcStartDwellS = o.optDouble("arcStartDwellS", d.arcStartDwellS),
                craterS = o.optDouble("craterS", d.craterS),
                postFlowS = o.optDouble("postFlowS", d.postFlowS),
            )
        } catch (e: Exception) { AppSettings() }
    }

    fun saveSettings(s: AppSettings) {
        val o = JSONObject()
            .put("host", s.host).put("toolId", s.toolId).put("userId", s.userId)
            .put("templateProgram", s.templateProgram).put("varPrefix", s.varPrefix)
            .put("poseFormat2", s.poseFormat.name).put("jobMode", s.jobMode)
            .put("linearJogSpeed", s.linearJogSpeed).put("rotJogSpeed", s.rotJogSpeed)
            .put("approachSpeed", s.approachSpeed).put("travelJointSpeed", s.travelJointSpeed)
            .put("gasDoType", s.gasDoType).put("gasDoIndex", s.gasDoIndex)
            .put("wireFeedDoType", s.wireFeedDoType).put("wireFeedDoIndex", s.wireFeedDoIndex)
            .put("wireRetractDoType", s.wireRetractDoType).put("wireRetractDoIndex", s.wireRetractDoIndex)
            .put("watchdogMs", s.watchdogMs)
            .put("weldControl", s.weldControl.name)
            .put("arcDoType", s.arcDoType).put("arcDoIndex", s.arcDoIndex)
            .put("arcOkDiType", s.arcOkDiType).put("arcOkDiIndex", s.arcOkDiIndex)
            .put("aoCurrentType", s.aoCurrentType).put("aoCurrentIndex", s.aoCurrentIndex)
            .put("aoVoltageType", s.aoVoltageType).put("aoVoltageIndex", s.aoVoltageIndex)
            .put("preFlowS", s.preFlowS).put("arcOkTimeoutS", s.arcOkTimeoutS)
            .put("arcStartDwellS", s.arcStartDwellS).put("craterS", s.craterS).put("postFlowS", s.postFlowS)
        prefs.edit().putString("settings", o.toString()).apply()
    }

    fun loadPrograms(): List<WeldProgram> {
        val s = prefs.getString("programs", null) ?: return List(9) { WeldProgram() }
        return try {
            val arr = JSONArray(s)
            List(9) { p -> if (p < arr.length()) programFromJson(arr.getJSONObject(p)) else WeldProgram() }
        } catch (e: Exception) { List(9) { WeldProgram() } }
    }

    fun savePrograms(programs: List<WeldProgram>) {
        val arr = JSONArray()
        programs.forEach { arr.put(programToJson(it)) }
        prefs.edit().putString("programs", arr.toString()).apply()
    }

    private fun programToJson(p: WeldProgram): JSONObject {
        val seams = JSONArray()
        p.seams.forEach { s ->
            val pts = JSONObject()
            s.points.forEach { (k, v) -> pts.put(k.key, JSONArray(v)) }
            seams.put(
                JSONObject().put("points", pts).put("arc", s.arc).put("weldTask", s.weldTask)
                    .put("arcEndTask", s.arcEndTask).put("weaveTask", s.weaveTask)
                    .put("weldSpeed", s.weldSpeed).put("include", s.include)
                    .put("aoCurrent", s.aoCurrent).put("aoVoltage", s.aoVoltage)
            )
        }
        return JSONObject().put("seams", seams)
    }

    private fun programFromJson(o: JSONObject): WeldProgram {
        val arr = o.optJSONArray("seams") ?: return WeldProgram()
        return WeldProgram(List(9) { i ->
            if (i >= arr.length()) Seam() else {
                val s = arr.getJSONObject(i)
                val pts = s.optJSONObject("points")
                val map = mutableMapOf<PointKind, List<Double>>()
                if (pts != null) PointKind.values().forEach { k ->
                    pts.optJSONArray(k.key)?.let { a -> map[k] = List(a.length()) { a.optDouble(it) } }
                }
                Seam(
                    points = map, arc = s.optBoolean("arc"), weldTask = s.optInt("weldTask", 1),
                    arcEndTask = s.optInt("arcEndTask", 1), weaveTask = s.optInt("weaveTask", 0),
                    weldSpeed = s.optDouble("weldSpeed", 6.0), include = s.optBoolean("include", true),
                    aoCurrent = s.optDouble("aoCurrent", 0.0), aoVoltage = s.optDouble("aoVoltage", 0.0),
                )
            }
        })
    }
}

fun List<Double>.fmtPose(): String =
    if (size < 6) "-" else "X%.1f Y%.1f Z%.1f  Rx%.1f Ry%.1f Rz%.1f".format(this[0], this[1], this[2], this[3], this[4], this[5])
