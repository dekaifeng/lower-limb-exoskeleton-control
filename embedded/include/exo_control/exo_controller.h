#ifndef EXO_CONTROL_EXO_CONTROLLER_H
#define EXO_CONTROL_EXO_CONTROLLER_H

#include <stdint.h>

#include "exo_control/exo_dynamics.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    EXO_CONTROL_NONE = 0,
    EXO_CONTROL_PD = 1,
    EXO_CONTROL_INVERSE_DYNAMICS = 2
} exo_control_mode_t;

typedef enum {
    EXO_STATUS_OK = 0,
    EXO_STATUS_NULL_POINTER = 1,
    EXO_STATUS_INVALID_CONFIGURATION = 2,
    EXO_STATUS_INVALID_INPUT = 3,
    EXO_STATUS_INVALID_MODE = 4
} exo_status_t;

typedef enum {
    EXO_FAULT_NONE = 0,
    EXO_FAULT_CONFIGURATION = 1,
    EXO_FAULT_INPUT = 2
} exo_fault_t;

typedef struct {
    exo_real_t kp;
    exo_real_t kd;
    exo_real_t feedforward_scale;
    exo_real_t torque_limit;
    exo_real_t torque_rate_limit;
    exo_real_t measurement_filter_alpha;
    exo_real_t control_period;
} exo_controller_config_t;

typedef struct {
    exo_real_t knee;
    exo_real_t knee_velocity;
} exo_measurement_state_t;

typedef struct {
    exo_real_t last_torque;
    exo_real_t filtered_knee;
    exo_real_t filtered_knee_velocity;
    uint8_t initialized;
    exo_fault_t fault;
} exo_controller_state_t;

typedef struct {
    exo_control_mode_t mode;
    exo_model_parameters_t model;
    exo_controller_config_t config;
    exo_controller_state_t state;
} exo_controller_t;

exo_status_t exo_controller_init(
    exo_controller_t *controller,
    exo_control_mode_t mode,
    const exo_model_parameters_t *model,
    const exo_controller_config_t *config);

exo_status_t exo_controller_reset(exo_controller_t *controller);

exo_status_t exo_controller_step(
    exo_controller_t *controller,
    const exo_reference_state_t *reference,
    const exo_measurement_state_t *measurement,
    exo_real_t *output_torque);

#ifdef __cplusplus
}
#endif

#endif
