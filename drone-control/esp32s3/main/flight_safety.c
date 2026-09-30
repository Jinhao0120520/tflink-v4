#include "flight_safety.h"
#include <math.h>

#define FENCE_CLEARANCE_M 1.0f
#define FENCE_DESCENT_LEVEL (-8)

void flight_safety_update_altitude(flight_safety_state_t *state, float altitude_m, bool valid) {
    if (state == NULL) return;
    state->altitude_valid = valid && isfinite(altitude_m);
    state->altitude_m = altitude_m;
}

bool flight_safety_apply(
    flight_safety_state_t *state,
    const drone_config_t *config,
    app_control_command_t *command
) {
    if (state == NULL || config == NULL || command == NULL) return false;
    if (!state->altitude_valid) {
        if (command->vertical_level > 0) command->vertical_level = 0;
        return false;
    }
    if (state->altitude_m > config->max_altitude_m) state->fence_recovery = true;
    if (!state->fence_recovery) {
        if (state->altitude_m >= config->max_altitude_m - FENCE_CLEARANCE_M && command->vertical_level > 0) {
            command->vertical_level = 0;
        }
        return false;
    }

    command->horizontal_x = 0.0f;
    command->horizontal_y = 0.0f;
    command->yaw = 0.0f;
    if (state->altitude_m > config->max_altitude_m - FENCE_CLEARANCE_M) {
        command->vertical_level = FENCE_DESCENT_LEVEL;
    } else {
        const int8_t requested_vertical = command->vertical_level;
        command->vertical_level = 0; // hover below the fence
        if (requested_vertical <= 0) state->fence_recovery = false;
    }
    return true;
}
