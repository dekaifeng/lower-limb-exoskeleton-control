#include "exo_control/exo_controller.h"

#include <math.h>
#include <stddef.h>

static int finite_real(exo_real_t value)
{
    return isfinite((double)value) != 0;
}

static exo_real_t clamp_real(exo_real_t value, exo_real_t lower, exo_real_t upper)
{
    if (value < lower) {
        return lower;
    }
    if (value > upper) {
        return upper;
    }
    return value;
}

static int mode_valid(exo_control_mode_t mode)
{
    return mode == EXO_CONTROL_NONE || mode == EXO_CONTROL_PD ||
           mode == EXO_CONTROL_INVERSE_DYNAMICS;
}

static int config_valid(const exo_controller_config_t *config)
{
    if (config == NULL) {
        return 0;
    }
    return finite_real(config->kp) && finite_real(config->kd) &&
           finite_real(config->feedforward_scale) && finite_real(config->torque_limit) &&
           finite_real(config->torque_rate_limit) &&
           finite_real(config->measurement_filter_alpha) &&
           finite_real(config->control_period) && config->torque_limit > 0.0F &&
           config->torque_rate_limit > 0.0F && config->control_period > 0.0F &&
           config->measurement_filter_alpha >= 0.0F &&
           config->measurement_filter_alpha <= 1.0F;
}

exo_status_t exo_controller_init(
    exo_controller_t *controller,
    exo_control_mode_t mode,
    const exo_model_parameters_t *model,
    const exo_controller_config_t *config)
{
    if (controller == NULL || model == NULL || config == NULL) {
        return EXO_STATUS_NULL_POINTER;
    }
    if (!mode_valid(mode)) {
        return EXO_STATUS_INVALID_MODE;
    }
    if (!exo_model_parameters_valid(model) || !config_valid(config)) {
        return EXO_STATUS_INVALID_CONFIGURATION;
    }
    controller->mode = mode;
    controller->model = *model;
    controller->config = *config;
    return exo_controller_reset(controller);
}

exo_status_t exo_controller_reset(exo_controller_t *controller)
{
    if (controller == NULL) {
        return EXO_STATUS_NULL_POINTER;
    }
    controller->state.last_torque = 0.0F;
    controller->state.filtered_knee = 0.0F;
    controller->state.filtered_knee_velocity = 0.0F;
    controller->state.initialized = 0U;
    controller->state.fault = EXO_FAULT_NONE;
    return EXO_STATUS_OK;
}

exo_status_t exo_controller_step(
    exo_controller_t *controller,
    const exo_reference_state_t *reference,
    const exo_measurement_state_t *measurement,
    exo_real_t *output_torque)
{
    exo_real_t requested;
    exo_real_t feedback;
    exo_real_t feedforward;
    exo_real_t saturated;
    exo_real_t maximum_delta;

    if (output_torque == NULL) {
        return EXO_STATUS_NULL_POINTER;
    }
    *output_torque = 0.0F;
    if (controller == NULL || reference == NULL || measurement == NULL) {
        return EXO_STATUS_NULL_POINTER;
    }
    if (!mode_valid(controller->mode) || !config_valid(&controller->config) ||
        !exo_model_parameters_valid(&controller->model)) {
        controller->state.fault = EXO_FAULT_CONFIGURATION;
        return EXO_STATUS_INVALID_CONFIGURATION;
    }
    if (!finite_real(reference->hip) || !finite_real(reference->hip_velocity) ||
        !finite_real(reference->hip_acceleration) || !finite_real(reference->knee) ||
        !finite_real(reference->knee_velocity) || !finite_real(reference->knee_acceleration) ||
        !finite_real(measurement->knee) || !finite_real(measurement->knee_velocity)) {
        controller->state.fault = EXO_FAULT_INPUT;
        return EXO_STATUS_INVALID_INPUT;
    }

    if (controller->state.initialized == 0U) {
        controller->state.filtered_knee = measurement->knee;
        controller->state.filtered_knee_velocity = measurement->knee_velocity;
        controller->state.initialized = 1U;
    } else {
        controller->state.filtered_knee += controller->config.measurement_filter_alpha *
                                           (measurement->knee - controller->state.filtered_knee);
        controller->state.filtered_knee_velocity +=
            controller->config.measurement_filter_alpha *
            (measurement->knee_velocity - controller->state.filtered_knee_velocity);
    }

    feedback = controller->config.kp *
                   (reference->knee - controller->state.filtered_knee) +
               controller->config.kd *
                   (reference->knee_velocity - controller->state.filtered_knee_velocity);
    feedforward = 0.0F;
    if (controller->mode == EXO_CONTROL_NONE) {
        requested = 0.0F;
    } else if (controller->mode == EXO_CONTROL_PD) {
        requested = feedback;
    } else {
        if (!exo_dynamics_required_knee_torque(
                &controller->model, reference, &feedforward)) {
            controller->state.fault = EXO_FAULT_INPUT;
            return EXO_STATUS_INVALID_INPUT;
        }
        requested = controller->config.feedforward_scale * feedforward + feedback;
    }
    if (!finite_real(requested)) {
        controller->state.fault = EXO_FAULT_INPUT;
        return EXO_STATUS_INVALID_INPUT;
    }

    saturated = clamp_real(
        requested, -controller->config.torque_limit, controller->config.torque_limit);
    maximum_delta = controller->config.torque_rate_limit * controller->config.control_period;
    *output_torque = clamp_real(
        saturated,
        controller->state.last_torque - maximum_delta,
        controller->state.last_torque + maximum_delta);
    controller->state.last_torque = *output_torque;
    controller->state.fault = EXO_FAULT_NONE;
    return EXO_STATUS_OK;
}
