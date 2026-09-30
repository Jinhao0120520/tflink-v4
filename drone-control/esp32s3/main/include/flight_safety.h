#pragma once
#include <stdbool.h>
#include "app_protocol.h"
#include "config_store.h"

typedef struct {
    bool altitude_valid;
    float altitude_m;
    bool fence_recovery;
} flight_safety_state_t;

void flight_safety_update_altitude(flight_safety_state_t *state, float altitude_m, bool valid);
bool flight_safety_apply(
    flight_safety_state_t *state,
    const drone_config_t *config,
    app_control_command_t *command
);
