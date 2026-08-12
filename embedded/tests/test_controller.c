#include "exo_control/exo_controller.h"
#include "default_parameters.h"

#include <math.h>
#include <stddef.h>
#include <stdio.h>

#define CHECK(condition)                                                               \
    do {                                                                               \
        if (!(condition)) {                                                            \
            (void)fprintf(stderr, "CHECK failed at %s:%d: %s\n", __FILE__, __LINE__, \
                          #condition);                                                  \
            return 1;                                                                  \
        }                                                                              \
    } while (0)

static exo_reference_state_t reference_state(void)
{
    const exo_reference_state_t reference = {0.2F, 0.4F, -0.3F, 0.5F, 0.6F, 0.7F};
    return reference;
}

static int test_initialization_and_validation(void)
{
    exo_model_parameters_t model = EXO_DEFAULT_MODEL_PARAMETERS;
    exo_controller_config_t config = EXO_DEFAULT_CONTROLLER_CONFIG;
    exo_controller_t controller;

    CHECK(exo_controller_init(&controller, EXO_CONTROL_PD, &model, &config) == EXO_STATUS_OK);
    CHECK(controller.state.initialized == 0U);
    CHECK(exo_controller_init(NULL, EXO_CONTROL_PD, &model, &config) ==
          EXO_STATUS_NULL_POINTER);
    config.control_period = 0.0F;
    CHECK(exo_controller_init(&controller, EXO_CONTROL_PD, &model, &config) ==
          EXO_STATUS_INVALID_CONFIGURATION);
    config.control_period = 0.002F;
    config.measurement_filter_alpha = 1.01F;
    CHECK(exo_controller_init(&controller, EXO_CONTROL_PD, &model, &config) ==
          EXO_STATUS_INVALID_CONFIGURATION);
    config.measurement_filter_alpha = 0.22F;
    config.torque_limit = -1.0F;
    CHECK(exo_controller_init(&controller, EXO_CONTROL_PD, &model, &config) ==
          EXO_STATUS_INVALID_CONFIGURATION);
    return 0;
}

static int test_none_invalid_inputs_and_reset(void)
{
    const exo_model_parameters_t model = EXO_DEFAULT_MODEL_PARAMETERS;
    const exo_controller_config_t config = EXO_DEFAULT_CONTROLLER_CONFIG;
    exo_controller_t controller;
    exo_reference_state_t reference = reference_state();
    exo_measurement_state_t measurement = {0.0F, 0.0F};
    exo_real_t torque = 123.0F;

    CHECK(exo_controller_init(&controller, EXO_CONTROL_NONE, &model, &config) == EXO_STATUS_OK);
    CHECK(exo_controller_step(&controller, &reference, &measurement, NULL) ==
          EXO_STATUS_NULL_POINTER);
    CHECK(exo_controller_step(&controller, &reference, &measurement, &torque) == EXO_STATUS_OK);
    CHECK(torque == 0.0F);
    measurement.knee = 1.0F;
    CHECK(exo_controller_step(&controller, &reference, &measurement, &torque) == EXO_STATUS_OK);
    CHECK(torque == 0.0F);
    measurement.knee = NAN;
    torque = 123.0F;
    CHECK(exo_controller_step(&controller, &reference, &measurement, &torque) ==
          EXO_STATUS_INVALID_INPUT);
    CHECK(torque == 0.0F);
    measurement.knee = 0.0F;
    reference.hip = INFINITY;
    CHECK(exo_controller_step(&controller, &reference, &measurement, &torque) ==
          EXO_STATUS_INVALID_INPUT);
    CHECK(exo_controller_step(&controller, NULL, &measurement, &torque) ==
          EXO_STATUS_NULL_POINTER);
    CHECK(exo_controller_reset(&controller) == EXO_STATUS_OK);
    CHECK(controller.state.initialized == 0U);
    CHECK(controller.state.last_torque == 0.0F);
    return 0;
}

static int test_pd_direction_limits_and_filter(void)
{
    const exo_model_parameters_t model = EXO_DEFAULT_MODEL_PARAMETERS;
    exo_controller_config_t config = EXO_DEFAULT_CONTROLLER_CONFIG;
    exo_controller_t controller;
    exo_reference_state_t reference = reference_state();
    exo_measurement_state_t measurement = {0.0F, 0.0F};
    exo_real_t torque;

    config.kp = 1000.0F;
    config.kd = 0.0F;
    config.torque_limit = 5.0F;
    config.torque_rate_limit = 10.0F;
    config.control_period = 0.1F;
    config.measurement_filter_alpha = 0.5F;
    CHECK(exo_controller_init(&controller, EXO_CONTROL_PD, &model, &config) == EXO_STATUS_OK);
    CHECK(exo_controller_step(&controller, &reference, &measurement, &torque) == EXO_STATUS_OK);
    CHECK(fabsf(torque - 1.0F) < 1.0e-6F);
    CHECK(controller.state.filtered_knee == measurement.knee);
    CHECK(exo_controller_step(&controller, &reference, &measurement, &torque) == EXO_STATUS_OK);
    CHECK(fabsf(torque - 2.0F) < 1.0e-6F);
    CHECK(exo_controller_step(&controller, &reference, &measurement, &torque) == EXO_STATUS_OK);
    CHECK(exo_controller_step(&controller, &reference, &measurement, &torque) == EXO_STATUS_OK);
    CHECK(exo_controller_step(&controller, &reference, &measurement, &torque) == EXO_STATUS_OK);
    CHECK(fabsf(torque - 5.0F) < 1.0e-6F);
    reference.knee = -1.0F;
    CHECK(exo_controller_step(&controller, &reference, &measurement, &torque) == EXO_STATUS_OK);
    CHECK(fabsf(torque - 4.0F) < 1.0e-6F);
    CHECK(exo_controller_reset(&controller) == EXO_STATUS_OK);
    reference.knee = 0.5F;
    CHECK(exo_controller_step(&controller, &reference, &measurement, &torque) == EXO_STATUS_OK);
    CHECK(fabsf(torque - 1.0F) < 1.0e-6F);
    return 0;
}

static int test_inverse_dynamics_is_finite(void)
{
    const exo_model_parameters_t model = EXO_DEFAULT_MODEL_PARAMETERS;
    const exo_controller_config_t config = EXO_DEFAULT_CONTROLLER_CONFIG;
    exo_controller_t controller;
    const exo_reference_state_t reference = reference_state();
    const exo_measurement_state_t measurement = {0.45F, 0.55F};
    exo_real_t torque;

    CHECK(exo_controller_init(
              &controller, EXO_CONTROL_INVERSE_DYNAMICS, &model, &config) == EXO_STATUS_OK);
    CHECK(exo_controller_step(&controller, &reference, &measurement, &torque) == EXO_STATUS_OK);
    CHECK(isfinite((double)torque) != 0);
    CHECK(fabsf(torque) <= config.torque_limit);
    return 0;
}

int main(void)
{
    CHECK(test_initialization_and_validation() == 0);
    CHECK(test_none_invalid_inputs_and_reset() == 0);
    CHECK(test_pd_direction_limits_and_filter() == 0);
    CHECK(test_inverse_dynamics_is_finite() == 0);
    return 0;
}
