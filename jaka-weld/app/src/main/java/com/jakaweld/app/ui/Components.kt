package com.jakaweld.app.ui

import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.gestures.detectTapGestures
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.RowScope
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.material3.Card
import androidx.compose.material3.CardDefaults
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Text
import androidx.compose.material3.darkColorScheme
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberUpdatedState
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.alpha
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp

val Amber = Color(0xFFFFB300)
val Danger = Color(0xFFD32F2F)
val Ok = Color(0xFF43A047)
val Panel = Color(0xFF1E2329)
val PanelHi = Color(0xFF2B323A)

@Composable
fun WeldTheme(content: @Composable () -> Unit) {
    MaterialTheme(
        colorScheme = darkColorScheme(
            primary = Amber, onPrimary = Color.Black,
            secondary = Color(0xFF90A4AE),
            background = Color(0xFF121518), surface = Panel,
            error = Danger,
        ),
        content = content,
    )
}

@Composable
fun Section(title: String, modifier: Modifier = Modifier, content: @Composable () -> Unit) {
    Card(
        modifier = modifier.fillMaxWidth().padding(vertical = 4.dp),
        colors = CardDefaults.cardColors(containerColor = Panel),
    ) {
        Column(Modifier.padding(12.dp)) {
            Text(title, color = Amber, fontWeight = FontWeight.Bold, fontSize = 14.sp)
            Box(Modifier.height(8.dp))
            content()
        }
    }
}

/** Button that acts while held: onPress on touch-down, onRelease on lift or cancel. */
@Composable
fun HoldButton(
    text: String,
    modifier: Modifier = Modifier,
    enabled: Boolean = true,
    color: Color = PanelHi,
    textColor: Color = Color.White,
    onPress: () -> Unit,
    onRelease: () -> Unit,
) {
    var pressed by remember { mutableStateOf(false) }
    val press by rememberUpdatedState(onPress)
    val release by rememberUpdatedState(onRelease)
    val en by rememberUpdatedState(enabled)
    Box(
        modifier
            .height(56.dp)
            .alpha(if (enabled) 1f else 0.4f)
            .background(if (pressed) Amber else color, RoundedCornerShape(10.dp))
            .border(1.dp, Color(0xFF3C444D), RoundedCornerShape(10.dp))
            .pointerInput(Unit) {
                detectTapGestures(onPress = {
                    if (!en) return@detectTapGestures
                    pressed = true
                    press()
                    try { tryAwaitRelease() } finally {
                        pressed = false
                        release()
                    }
                })
            },
        contentAlignment = Alignment.Center,
    ) {
        Text(text, color = if (pressed) Color.Black else textColor, fontWeight = FontWeight.Bold, fontSize = 16.sp)
    }
}

/** Simple tap button with the same look. */
@Composable
fun PadButton(
    text: String,
    modifier: Modifier = Modifier,
    enabled: Boolean = true,
    color: Color = PanelHi,
    textColor: Color = Color.White,
    onClick: () -> Unit,
) {
    val click by rememberUpdatedState(onClick)
    val en by rememberUpdatedState(enabled)
    Box(
        modifier
            .height(48.dp)
            .alpha(if (enabled) 1f else 0.4f)
            .background(color, RoundedCornerShape(10.dp))
            .border(1.dp, Color(0xFF3C444D), RoundedCornerShape(10.dp))
            .pointerInput(Unit) { detectTapGestures(onTap = { if (en) click() }) },
        contentAlignment = Alignment.Center,
    ) {
        Text(text, color = textColor, fontWeight = FontWeight.SemiBold, fontSize = 14.sp)
    }
}

@Composable
fun ButtonRow(content: @Composable RowScope.() -> Unit) {
    Row(Modifier.fillMaxWidth().padding(vertical = 3.dp), horizontalArrangement = Arrangement.spacedBy(6.dp), content = content)
}

/** A row of numbered selectors, e.g. P1..P9. */
@Composable
fun NumberSelector(prefix: String, selected: Int, count: Int = 9, marked: (Int) -> Boolean = { false }, onSelect: (Int) -> Unit) {
    Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(4.dp)) {
        for (i in 0 until count) {
            val sel = i == selected
            PadButton(
                text = "$prefix${i + 1}" + if (marked(i)) "•" else "",
                modifier = Modifier.weight(1f),
                color = if (sel) Amber else PanelHi,
                textColor = if (sel) Color.Black else Color.White,
            ) { onSelect(i) }
        }
    }
}

@Composable
fun NumberField(label: String, value: Double, modifier: Modifier = Modifier, onChange: (Double) -> Unit) {
    var text by remember(value) { mutableStateOf(trimNum(value)) }
    OutlinedTextField(
        value = text,
        onValueChange = { t -> text = t; t.toDoubleOrNull()?.let(onChange) },
        label = { Text(label, fontSize = 12.sp) },
        singleLine = true,
        keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Decimal),
        modifier = modifier,
    )
}

@Composable
fun IntField(label: String, value: Int, modifier: Modifier = Modifier, onChange: (Int) -> Unit) {
    var text by remember(value) { mutableStateOf(value.toString()) }
    OutlinedTextField(
        value = text,
        onValueChange = { t -> text = t; t.toIntOrNull()?.let(onChange) },
        label = { Text(label, fontSize = 12.sp) },
        singleLine = true,
        keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Number),
        modifier = modifier,
    )
}

fun trimNum(v: Double): String = if (v == v.toLong().toDouble()) v.toLong().toString() else v.toString()
