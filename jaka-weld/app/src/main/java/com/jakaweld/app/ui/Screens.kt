package com.jakaweld.app.ui

import androidx.compose.foundation.background
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.safeDrawingPadding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Slider
import androidx.compose.material3.Switch
import androidx.compose.material3.Tab
import androidx.compose.material3.TabRow
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.jakaweld.app.JogFrame
import com.jakaweld.app.WeldViewModel
import com.jakaweld.app.data.PointKind
import com.jakaweld.app.data.PoseFormat
import com.jakaweld.app.data.WeldControl
import com.jakaweld.app.data.fmtPose

private val tabs = listOf("Setup", "Jog", "Teach", "Weld", "Monitor")

@Composable
fun App(vm: WeldViewModel) {
    var tab by rememberSaveable { mutableIntStateOf(0) }
    Column(
        Modifier.fillMaxSize().background(MaterialTheme.colorScheme.background).safeDrawingPadding()
    ) {
        TopBar(vm)
        TabRow(selectedTabIndex = tab, containerColor = Panel) {
            tabs.forEachIndexed { i, t -> Tab(selected = tab == i, onClick = { tab = i }, text = { Text(t) }) }
        }
        Box(Modifier.fillMaxSize().padding(horizontal = 10.dp)) {
            Column(Modifier.fillMaxSize().verticalScroll(rememberScrollState()).padding(vertical = 6.dp)) {
                when (tab) {
                    0 -> SetupScreen(vm)
                    1 -> JogScreen(vm)
                    2 -> TeachScreen(vm)
                    3 -> WeldScreen(vm)
                    4 -> MonitorScreen(vm)
                }
                Spacer(Modifier.height(24.dp))
            }
        }
    }
}

@Composable
private fun TopBar(vm: WeldViewModel) {
    val s = vm.status
    val (label, color) = when {
        !vm.connected -> "OFFLINE" to Color.Gray
        s.estop -> "E-STOP" to Danger
        s.protectiveStop -> "PROTECTIVE STOP" to Danger
        s.hasError -> "ERROR ${s.errCode}" to Danger
        vm.running -> "RUNNING" to Amber
        s.enabled -> "ENABLED" to Ok
        s.powered -> "POWERED" to Color(0xFF1E88E5)
        else -> "CONNECTED" to Color(0xFF607D8B)
    }
    Row(
        Modifier.fillMaxWidth().background(Panel).padding(8.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Box(Modifier.size(14.dp).background(color, CircleShape))
        Spacer(Modifier.width(8.dp))
        Column(Modifier.weight(1f)) {
            Text("JAKA Weld  P${vm.selProgram + 1} S${vm.selSeam + 1}", fontWeight = FontWeight.Bold, color = Color.White)
            Text(label + if (vm.running) "  ${vm.runInfo}" else "", color = color, fontSize = 12.sp, maxLines = 1)
        }
        PadButton("STOP", Modifier.width(120.dp), color = Danger) { vm.stopAll() }
    }
}

// ------------------------------------------------------------------ Setup

@Composable
private fun SetupScreen(vm: WeldViewModel) {
    val st = vm.settings
    Section("Robot connection") {
        OutlinedTextField(
            value = st.host, onValueChange = { vm.updateSettings(st.copy(host = it.trim())) },
            label = { Text("Robot IP address") }, singleLine = true, modifier = Modifier.fillMaxWidth(),
        )
        Text("Phone/tablet must be on the robot network (same subnet as the control cabinet). Cabinet Wi-Fi / LAN1 is usually 10.5.5.100. Uses TCP ports 10001 (commands) and 10000 (status).",
            fontSize = 12.sp, color = Color.LightGray, modifier = Modifier.padding(vertical = 6.dp))
        ButtonRow {
            PadButton(if (vm.connecting) "Connecting…" else "Connect", Modifier.weight(1f), enabled = !vm.connected && !vm.connecting, color = Ok) { vm.connect() }
            PadButton("Disconnect", Modifier.weight(1f), enabled = vm.connected) { vm.disconnect() }
        }
        if (vm.connectMessage.isNotBlank()) Text(vm.connectMessage, fontSize = 13.sp,
            color = if (vm.connectMessage.startsWith("Connect failed")) Danger else Amber, modifier = Modifier.padding(top = 4.dp))
        if (vm.robotInfo.isNotBlank()) Text(vm.robotInfo, fontSize = 12.sp, color = Color.LightGray)
    }
    Section("Power and enable") {
        ButtonRow {
            PadButton("Power ON", Modifier.weight(1f), enabled = vm.connected) { vm.powerOn() }
            PadButton("Enable", Modifier.weight(1f), enabled = vm.connected) { vm.enable() }
            PadButton("Clear error", Modifier.weight(1f), enabled = vm.connected) { vm.clearError() }
        }
        ButtonRow {
            PadButton("Power OFF", Modifier.weight(1f), enabled = vm.connected) { vm.powerOff() }
            PadButton("Disable", Modifier.weight(1f), enabled = vm.connected) { vm.disable() }
            PadButton("Manual", Modifier.weight(1f), enabled = vm.connected) { vm.setAuto(false) }
            PadButton("Auto", Modifier.weight(1f), enabled = vm.connected) { vm.setAuto(true) }
        }
    }
    Section("Frames") {
        Text("Torch TCP must be calibrated in Coboπ first (six-point method). Enter the tool ID that holds the torch TCP so taught points are torch-tip poses. -1 leaves the current frame.",
            fontSize = 12.sp, color = Color.LightGray)
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            IntField("Tool ID", st.toolId, Modifier.weight(1f)) { vm.updateSettings(st.copy(toolId = it)) }
            IntField("User frame ID", st.userId, Modifier.weight(1f)) { vm.updateSettings(st.copy(userId = it)) }
        }
    }
    Section("How the welder is controlled") {
        ButtonRow {
            val d = st.weldControl == WeldControl.DIRECT_IO
            PadButton("Direct IO (no Coboπ)", Modifier.weight(1f), color = if (d) Amber else PanelHi, textColor = if (d) Color.Black else Color.White) {
                vm.updateSettings(st.copy(weldControl = WeldControl.DIRECT_IO))
            }
            PadButton("JAKA welding kit", Modifier.weight(1f), color = if (!d) Amber else PanelHi, textColor = if (!d) Color.Black else Color.White) {
                vm.updateSettings(st.copy(weldControl = WeldControl.WELDING_KIT))
            }
        }
        Text(
            if (st.weldControl == WeldControl.DIRECT_IO)
                "The app switches the welder's arc-start (and gas) wires through the control cabinet's digital outputs and moves the torch itself. Needs a welder with a hardwired robot interface, and the arc must also be cut by the E-stop in hardware (see guide)."
            else "The app runs a JAKA welding-kit program on the controller. Needs Coboπ, the welding kit licence and a template program.",
            fontSize = 12.sp, color = Color.LightGray,
        )
    }
    if (st.weldControl == WeldControl.DIRECT_IO) Section("Direct IO welder wiring") {
        Text("Type 0 = cabinet IO, 1 = tool IO. Index = channel number (from 1). Index 0 = not used.", fontSize = 12.sp, color = Color.LightGray)
        DoRow("Arc start (DO)", st.arcDoType, st.arcDoIndex) { t, i -> vm.updateSettings(st.copy(arcDoType = t, arcDoIndex = i)) }
        DoRow("Gas valve (DO)", st.gasDoType, st.gasDoIndex) { t, i -> vm.updateSettings(st.copy(gasDoType = t, gasDoIndex = i)) }
        DoRow("Arc OK / current flowing (DI)", st.arcOkDiType, st.arcOkDiIndex) { t, i -> vm.updateSettings(st.copy(arcOkDiType = t, arcOkDiIndex = i)) }
        DoRow("Wire speed / current (AO)", st.aoCurrentType, st.aoCurrentIndex) { t, i -> vm.updateSettings(st.copy(aoCurrentType = t, aoCurrentIndex = i)) }
        DoRow("Voltage (AO)", st.aoVoltageType, st.aoVoltageIndex) { t, i -> vm.updateSettings(st.copy(aoVoltageType = t, aoVoltageIndex = i)) }
        Text("Timing (seconds)", color = Amber, fontSize = 13.sp, modifier = Modifier.padding(top = 6.dp))
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            NumberField("Gas pre-flow", st.preFlowS, Modifier.weight(1f)) { vm.updateSettings(st.copy(preFlowS = it.coerceIn(0.0, 5.0))) }
            NumberField("Arc OK timeout", st.arcOkTimeoutS, Modifier.weight(1f)) { vm.updateSettings(st.copy(arcOkTimeoutS = it.coerceIn(0.2, 5.0))) }
            NumberField("Start dwell", st.arcStartDwellS, Modifier.weight(1f)) { vm.updateSettings(st.copy(arcStartDwellS = it.coerceIn(0.0, 5.0))) }
        }
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            NumberField("Crater fill", st.craterS, Modifier.weight(1f)) { vm.updateSettings(st.copy(craterS = it.coerceIn(0.0, 5.0))) }
            NumberField("Gas post-flow", st.postFlowS, Modifier.weight(1f)) { vm.updateSettings(st.copy(postFlowS = it.coerceIn(0.0, 5.0))) }
        }
        if (st.arcOkDiIndex <= 0) Text("Strongly recommended: wire the welder's 'arc OK / current flowing' signal to a DI. Without it the app cannot tell that the arc failed or went out.",
            fontSize = 12.sp, color = Color(0xFFFF8A80), modifier = Modifier.padding(top = 4.dp))
    }
    if (st.weldControl == WeldControl.WELDING_KIT) Section("Welding kit template program") {
        Text("Arcs are struck only by the JAKA welding kit, inside a template program on the controller. The app writes the taught points and task numbers into user-defined system variables, then runs the program once per seam. See SETUP_GUIDE.md.",
            fontSize = 12.sp, color = Color.LightGray)
        OutlinedTextField(st.templateProgram, { vm.updateSettings(st.copy(templateProgram = it.trim())) },
            label = { Text("Program file (on controller)") }, singleLine = true, modifier = Modifier.fillMaxWidth())
        OutlinedTextField(st.varPrefix, { vm.updateSettings(st.copy(varPrefix = it.trim())) },
            label = { Text("Variable prefix") }, singleLine = true, modifier = Modifier.fillMaxWidth())
        Row(verticalAlignment = Alignment.CenterVertically) {
            Text("JOB welding (off = Program welding)", Modifier.weight(1f))
            Switch(st.jobMode, { vm.updateSettings(st.copy(jobMode = it)) })
        }
        Row(verticalAlignment = Alignment.CenterVertically) {
            Text("Write poses as 6 numbers (_x … _rz) instead of pose variables", Modifier.weight(1f), fontSize = 13.sp)
            Switch(st.poseFormat == PoseFormat.SIX_NUMBERS, {
                vm.updateSettings(st.copy(poseFormat = if (it) PoseFormat.SIX_NUMBERS else PoseFormat.POSE_VARIABLE))
            })
        }
    }
    Section("Speeds") {
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            NumberField("Jog mm/s", st.linearJogSpeed, Modifier.weight(1f)) { vm.updateSettings(st.copy(linearJogSpeed = it)) }
            NumberField("Jog °/s", st.rotJogSpeed, Modifier.weight(1f)) { vm.updateSettings(st.copy(rotJogSpeed = it)) }
        }
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            NumberField("Approach mm/s", st.approachSpeed, Modifier.weight(1f)) { vm.updateSettings(st.copy(approachSpeed = it)) }
            NumberField("Travel joint °/s", st.travelJointSpeed, Modifier.weight(1f)) { vm.updateSettings(st.copy(travelJointSpeed = it)) }
        }
        IntField("Network watchdog ms (stop if link drops)", st.watchdogMs, Modifier.fillMaxWidth()) { vm.updateSettings(st.copy(watchdogMs = it)) }
    }
    Section("Quick-control outputs (hardwired welders only)") {
        Text("Digital outputs that drive gas test / wire inch / retract on a hardwired welder. Type 0 = cabinet IO, 1 = tool IO. Index 0 = not used. Leave at 0 for Modbus welders and use the Coboπ Quick Controls.",
            fontSize = 12.sp, color = Color.LightGray)
        DoRow("Gas test", st.gasDoType, st.gasDoIndex) { t, i -> vm.updateSettings(st.copy(gasDoType = t, gasDoIndex = i)) }
        DoRow("Wire feed", st.wireFeedDoType, st.wireFeedDoIndex) { t, i -> vm.updateSettings(st.copy(wireFeedDoType = t, wireFeedDoIndex = i)) }
        DoRow("Wire retract", st.wireRetractDoType, st.wireRetractDoIndex) { t, i -> vm.updateSettings(st.copy(wireRetractDoType = t, wireRetractDoIndex = i)) }
    }
}

@Composable
private fun DoRow(name: String, type: Int, index: Int, onChange: (Int, Int) -> Unit) {
    Row(horizontalArrangement = Arrangement.spacedBy(8.dp), verticalAlignment = Alignment.CenterVertically) {
        Text(name, Modifier.weight(1f))
        IntField("Type", type, Modifier.width(90.dp)) { onChange(it, index) }
        IntField("DO index", index, Modifier.width(110.dp)) { onChange(type, it) }
    }
}

// ------------------------------------------------------------------ Jog

@Composable
private fun JogScreen(vm: WeldViewModel) {
    val canJog = vm.connected && !vm.running
    Section("Frame and mode") {
        ButtonRow {
            JogFrame.values().forEach { f ->
                val sel = vm.jogFrame == f
                PadButton(f.label, Modifier.weight(1f), color = if (sel) Amber else PanelHi, textColor = if (sel) Color.Black else Color.White) { vm.jogFrame = f }
            }
        }
        if (vm.jogFrame != JogFrame.JOINT) ButtonRow {
            PadButton("Linear", Modifier.weight(1f), color = if (!vm.jogRotation) Amber else PanelHi, textColor = if (!vm.jogRotation) Color.Black else Color.White) { vm.jogRotation = false }
            PadButton("Rotation", Modifier.weight(1f), color = if (vm.jogRotation) Amber else PanelHi, textColor = if (vm.jogRotation) Color.Black else Color.White) { vm.jogRotation = true }
        }
        ButtonRow {
            listOf(0.0 to "Hold", 0.1 to "0.1", 1.0 to "1", 5.0 to "5").forEach { (v, l) ->
                val sel = vm.jogStep == v
                PadButton(if (v == 0.0) l else "Step $l", Modifier.weight(1f), color = if (sel) Amber else PanelHi, textColor = if (sel) Color.Black else Color.White) { vm.jogStep = v }
            }
        }
    }
    Section("Jog  (hold to move, release to stop)") {
        val labels = when {
            vm.jogFrame == JogFrame.JOINT -> listOf("J1", "J2", "J3", "J4", "J5", "J6")
            vm.jogRotation -> listOf("Rx", "Ry", "Rz")
            else -> listOf("X", "Y", "Z")
        }
        labels.forEachIndexed { i, l ->
            ButtonRow {
                HoldButton("$l −", Modifier.weight(1f), enabled = canJog, onPress = { vm.jogPress(i, false) }, onRelease = { vm.jogRelease() })
                HoldButton("$l +", Modifier.weight(1f), enabled = canJog, onPress = { vm.jogPress(i, true) }, onRelease = { vm.jogRelease() })
            }
        }
        Spacer(Modifier.height(6.dp))
        Row(verticalAlignment = Alignment.CenterVertically) {
            PadButton("Speed −", Modifier.weight(1f)) { vm.changeJogSpeed(false) }
            Text("  %.0f mm/s · %.0f °/s  ".format(vm.settings.linearJogSpeed, vm.settings.rotJogSpeed), fontFamily = FontFamily.Monospace)
            PadButton("Speed +", Modifier.weight(1f)) { vm.changeJogSpeed(true) }
        }
    }
    Section("Speed override (program and moves)") {
        Text("${vm.speedOverride.toInt()} %")
        Slider(vm.speedOverride, { vm.speedOverride = it }, valueRange = 1f..100f, onValueChangeFinished = { vm.applySpeedOverride() }, enabled = vm.connected)
    }
    Section("Torch quick controls") {
        val st = vm.settings
        ButtonRow {
            HoldButton("Wire feed", Modifier.weight(1f), enabled = vm.connected,
                onPress = { vm.holdOutput(st.wireFeedDoType, st.wireFeedDoIndex, true, "Wire feed") },
                onRelease = { vm.holdOutput(st.wireFeedDoType, st.wireFeedDoIndex, false, "Wire feed") })
            HoldButton("Wire retract", Modifier.weight(1f), enabled = vm.connected,
                onPress = { vm.holdOutput(st.wireRetractDoType, st.wireRetractDoIndex, true, "Wire retract") },
                onRelease = { vm.holdOutput(st.wireRetractDoType, st.wireRetractDoIndex, false, "Wire retract") })
            HoldButton("Gas test", Modifier.weight(1f), enabled = vm.connected,
                onPress = { vm.holdOutput(st.gasDoType, st.gasDoIndex, true, "Gas") },
                onRelease = { vm.holdOutput(st.gasDoType, st.gasDoIndex, false, "Gas") })
        }
    }
    PoseReadout(vm)
}

@Composable
private fun PoseReadout(vm: WeldViewModel) {
    Section("Current position") {
        Text("TCP  " + vm.status.tcp.fmtPose(), fontFamily = FontFamily.Monospace, fontSize = 13.sp)
        Text("Jnt  " + vm.status.joints.joinToString("  ") { "%.1f".format(it) }, fontFamily = FontFamily.Monospace, fontSize = 13.sp)
    }
}

// ------------------------------------------------------------------ Teach

@Composable
private fun TeachScreen(vm: WeldViewModel) {
    val prog = vm.programs[vm.selProgram]
    Section("Program") {
        NumberSelector("P", vm.selProgram, marked = { p -> vm.programs[p].seams.any { it.points.isNotEmpty() } }) { vm.selProgram = it }
    }
    Section("Seam") {
        NumberSelector("S", vm.selSeam, marked = { s -> prog.seams[s].isComplete() }) { vm.selSeam = it }
    }
    val seam = vm.currentSeam()
    Section("Seam P${vm.selProgram + 1} S${vm.selSeam + 1}") {
        Row(verticalAlignment = Alignment.CenterVertically) {
            Text("Arc seam (uses weld mid point)", Modifier.weight(1f))
            Switch(seam.arc, { v -> vm.updateSeam { it.copy(arc = v) } })
        }
        Row(verticalAlignment = Alignment.CenterVertically) {
            Text("Include in 'Run all seams'", Modifier.weight(1f))
            Switch(seam.include, { v -> vm.updateSeam { it.copy(include = v) } })
        }
        Spacer(Modifier.height(6.dp))
        PointKind.values().forEach { k ->
            val pose = seam.points[k]
            val needed = k != PointKind.MID || seam.arc
            Column(
                Modifier.fillMaxWidth().padding(vertical = 3.dp)
                    .background(PanelHi, RoundedCornerShape(8.dp)).padding(8.dp)
            ) {
                Row(verticalAlignment = Alignment.CenterVertically) {
                    Text(k.label, Modifier.weight(1f), fontWeight = FontWeight.SemiBold,
                        color = if (!needed) Color.Gray else if (pose != null) Ok else Color.White)
                    PadButton("Record", Modifier.width(88.dp), enabled = vm.connected && !vm.running, color = Amber, textColor = Color.Black) { vm.teach(k) }
                    Spacer(Modifier.width(4.dp))
                    PadButton("Go", Modifier.width(56.dp), enabled = vm.connected && !vm.running && pose != null) { vm.goTo(k) }
                    Spacer(Modifier.width(4.dp))
                    PadButton("✕", Modifier.width(44.dp), enabled = pose != null) { vm.clearPoint(k) }
                }
                Text(pose?.fmtPose() ?: "not taught", fontFamily = FontFamily.Monospace, fontSize = 12.sp, color = Color.LightGray)
            }
        }
        Text("Record stores the current torch-tip pose (like the buttons on the JAKA welding control stick). 'Go' to safe points uses joint moves; to weld points uses straight-line moves at approach speed.",
            fontSize = 12.sp, color = Color.LightGray, modifier = Modifier.padding(top = 6.dp))
    }
    PoseReadout(vm)
}

// ------------------------------------------------------------------ Weld

@Composable
private fun WeldScreen(vm: WeldViewModel) {
    val seam = vm.currentSeam()
    val jobMode = vm.settings.jobMode
    Section("Program") {
        NumberSelector("P", vm.selProgram, marked = { p -> vm.programs[p].seams.any { it.isComplete() } }) { vm.selProgram = it }
        Spacer(Modifier.height(4.dp))
        NumberSelector("S", vm.selSeam, marked = { s -> vm.programs[vm.selProgram].seams[s].isComplete() }) { vm.selSeam = it }
    }
    val direct = vm.settings.weldControl == WeldControl.DIRECT_IO
    if (direct) Section("Welding parameters  P${vm.selProgram + 1} S${vm.selSeam + 1}  (direct IO)") {
        NumberField("Weld travel speed mm/s", seam.weldSpeed, Modifier.fillMaxWidth()) { v -> vm.updateSeam { it.copy(weldSpeed = v.coerceIn(0.1, 500.0)) } }
        if (vm.settings.aoCurrentIndex > 0 || vm.settings.aoVoltageIndex > 0) Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            if (vm.settings.aoCurrentIndex > 0) NumberField("Wire/current AO (V)", seam.aoCurrent, Modifier.weight(1f)) { v -> vm.updateSeam { it.copy(aoCurrent = v.coerceIn(0.0, 10.0)) } }
            if (vm.settings.aoVoltageIndex > 0) NumberField("Voltage AO (V)", seam.aoVoltage, Modifier.weight(1f)) { v -> vm.updateSeam { it.copy(aoVoltage = v.coerceIn(0.0, 10.0)) } }
        }
        Text("Current and voltage are set on the welder itself unless you wired its analog inputs to the cabinet AOs (Setup). Analog values are the volts sent to the welder interface; check its scaling.",
            fontSize = 12.sp, color = Color.LightGray)
    } else Section("Welding parameters  P${vm.selProgram + 1} S${vm.selSeam + 1}  (${if (jobMode) "JOB" else "Program"} welding)") {
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            IntField(if (jobMode) "JOB task no." else "Arc start / weld task", seam.weldTask, Modifier.weight(1f)) { v -> vm.updateSeam { it.copy(weldTask = v) } }
            if (!jobMode) IntField("Arc end task", seam.arcEndTask, Modifier.weight(1f)) { v -> vm.updateSeam { it.copy(arcEndTask = v) } }
        }
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            IntField("Weave task (0 = off)", seam.weaveTask, Modifier.weight(1f)) { v -> vm.updateSeam { it.copy(weaveTask = v) } }
            NumberField("Weld speed mm/s", seam.weldSpeed, Modifier.weight(1f)) { v -> vm.updateSeam { it.copy(weldSpeed = v.coerceIn(0.1, 500.0)) } }
        }
        Text("Task numbers refer to the tasks set up in the welding kit (Program/JOB parameters, Weaving parameters, up to 50 each).",
            fontSize = 12.sp, color = Color.LightGray)
    }
    Section("Run") {
        Row(
            Modifier.fillMaxWidth().background(if (vm.dryRun) PanelHi else Color(0xFF4A1414), RoundedCornerShape(8.dp)).padding(10.dp),
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Column(Modifier.weight(1f)) {
                Text(if (vm.dryRun) "DRY RUN — no arc" else "WELD MODE — ARC WILL STRIKE",
                    fontWeight = FontWeight.Bold, color = if (vm.dryRun) Color.White else Color(0xFFFF8A80))
                Text(if (direct) "Dry run moves along the seam with gas and arc outputs left off." else "Template program switches the welding kit to dry-run or weld mode from this flag.",
                    fontSize = 11.sp, color = Color.LightGray)
            }
            Switch(!vm.dryRun, { vm.dryRun = !it }, enabled = !vm.running)
        }
        Spacer(Modifier.height(8.dp))
        val ready = vm.connected && !vm.running
        ButtonRow {
            PadButton("Path check (motion only)", Modifier.weight(1f), enabled = ready && seam.isComplete()) { vm.pathCheck() }
            if (!direct) PadButton("Check variables", Modifier.weight(1f), enabled = ready) { vm.testVariables() }
        }
        ButtonRow {
            PadButton("Run this seam", Modifier.weight(1f), enabled = ready && seam.isComplete(), color = if (vm.dryRun) Ok else Danger) { vm.runProgram(false) }
            PadButton("Run all seams", Modifier.weight(1f), enabled = ready, color = if (vm.dryRun) Ok else Danger) { vm.runProgram(true) }
        }
        ButtonRow {
            PadButton("Pause", Modifier.weight(1f), enabled = vm.connected) { vm.pauseRun() }
            PadButton("Resume", Modifier.weight(1f), enabled = vm.connected) { vm.resumeRun() }
            PadButton("STOP", Modifier.weight(1f), color = Danger) { vm.stopAll() }
        }
        if (vm.runInfo.isNotBlank()) Text(vm.runInfo, color = Amber, modifier = Modifier.padding(top = 6.dp))
        if (!seam.isComplete()) Text("Teach Safe 1, Start, End and Safe 2 (and Mid for arc seams) on the Teach tab first.",
            fontSize = 12.sp, color = Color.LightGray)
    }
    Section("Live") {
        Text("TCP speed  %.1f mm/s".format(vm.status.tcpSpeed), fontFamily = FontFamily.Monospace)
        Text("TCP  " + vm.status.tcp.fmtPose(), fontFamily = FontFamily.Monospace, fontSize = 12.sp)
    }
}

// ------------------------------------------------------------------ Monitor

@Composable
private fun MonitorScreen(vm: WeldViewModel) {
    val s = vm.status
    Section("Robot state") {
        StateLine("Connected", vm.connected)
        StateLine("Powered", s.powered)
        StateLine("Enabled", s.enabled)
        StateLine("Emergency stop", s.estop, bad = true)
        StateLine("Protective stop", s.protectiveStop, bad = true)
        StateLine("Paused", s.paused)
        StateLine("In position", s.inPos)
        Text("Error: ${s.errCode} ${s.errMsg}", fontFamily = FontFamily.Monospace, fontSize = 12.sp)
        Text("Tool ${s.toolId}  User ${s.userId}  Rate %.0f%%".format(s.rapidRate * 100), fontFamily = FontFamily.Monospace, fontSize = 12.sp)
    }
    PoseReadout(vm)
    Section("Cabinet IO (raw array index 0-15)") {
        IoRow("DI", s.din)
        IoRow("DO", s.dout)
    }
    Section("Log") {
        vm.logLines.take(80).forEach { Text(it, fontFamily = FontFamily.Monospace, fontSize = 11.sp, color = Color.LightGray) }
    }
}

@Composable
private fun StateLine(name: String, on: Boolean, bad: Boolean = false) {
    Row(verticalAlignment = Alignment.CenterVertically, modifier = Modifier.padding(vertical = 2.dp)) {
        Box(Modifier.size(10.dp).background(if (on) (if (bad) Danger else Ok) else Color.DarkGray, CircleShape))
        Spacer(Modifier.width(8.dp))
        Text(name, fontSize = 14.sp)
    }
}

@Composable
private fun IoRow(label: String, values: List<Int>) {
    Row(horizontalArrangement = Arrangement.spacedBy(3.dp), verticalAlignment = Alignment.CenterVertically) {
        Text(label, Modifier.width(28.dp), fontSize = 12.sp)
        for (i in 0 until 16) {
            val on = values.getOrNull(i) == 1
            Box(Modifier.weight(1f).height(22.dp).background(if (on) Ok else PanelHi, RoundedCornerShape(4.dp)), contentAlignment = Alignment.Center) {
                Text("$i", fontSize = 9.sp, color = if (on) Color.Black else Color.Gray)
            }
        }
    }
}
