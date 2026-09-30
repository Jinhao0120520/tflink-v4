package com.dronecontrol.app.data

import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.asStateFlow

object DroneEndpoint {
    private val _host = MutableStateFlow(DEFAULT_HOST)
    val host = _host.asStateFlow()

    fun update(value: String) {
        if (value.isNotBlank()) _host.value = value
    }

    const val DEFAULT_HOST = "192.168.4.1"
}
