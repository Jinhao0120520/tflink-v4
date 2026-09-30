package com.dronecontrol.app.data

import com.dronecontrol.app.model.StickVector
import com.dronecontrol.app.model.Telemetry

data class LimitedVerticalInput(val stick: StickVector, val blockedReason: String? = null)

/** Fail closed: upward input needs fresh/connected altitude telemetry. */
fun limitUpwardInput(
    input: StickVector,
    telemetry: Telemetry,
    maxAltitudeMeters: Float,
): LimitedVerticalInput {
    if (input.y <= 0f) return LimitedVerticalInput(input)
    if (!telemetry.connected) {
        return LimitedVerticalInput(input.copy(y = 0f), "高度遙測未連線，已阻斷上升")
    }
    if (telemetry.altitudeMeters >= maxAltitudeMeters) {
        return LimitedVerticalInput(input.copy(y = 0f), "已達限高 %.1f m，已阻斷上升".format(maxAltitudeMeters))
    }
    return LimitedVerticalInput(input)
}
