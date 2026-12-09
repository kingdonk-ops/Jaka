package com.jakaweld.app

import android.os.Bundle
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.activity.viewModels
import com.jakaweld.app.ui.App
import com.jakaweld.app.ui.WeldTheme

class MainActivity : ComponentActivity() {
    private val vm: WeldViewModel by viewModels()

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContent { WeldTheme { App(vm) } }
    }

    override fun onPause() {
        // Never leave a jog or a weld running when the app loses focus (e.g. headset taken off).
        vm.onAppPaused()
        super.onPause()
    }
}
