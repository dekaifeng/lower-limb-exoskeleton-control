#include "exo_control/exo_dynamics.h"

#include <math.h>
#include <stddef.h>

static int finite_real(exo_real_t value)
{
    return isfinite((double)value) != 0;
}

int exo_model_parameters_valid(const exo_model_parameters_t *parameters)
{
    if (parameters == NULL) {
        return 0;
    }
    return finite_real(parameters->thigh_mass) && finite_real(parameters->shank_mass) &&
           finite_real(parameters->thigh_length) && finite_real(parameters->shank_length) &&
           finite_real(parameters->thigh_com) && finite_real(parameters->shank_com) &&
           finite_real(parameters->thigh_inertia) && finite_real(parameters->shank_inertia) &&
           finite_real(parameters->hip_viscous_friction) &&
           finite_real(parameters->knee_viscous_friction) && finite_real(parameters->gravity) &&
           parameters->thigh_mass > 0.0F && parameters->shank_mass > 0.0F &&
           parameters->thigh_length > 0.0F && parameters->shank_length > 0.0F &&
           parameters->thigh_com > 0.0F && parameters->shank_com > 0.0F &&
           parameters->thigh_inertia > 0.0F && parameters->shank_inertia > 0.0F &&
           parameters->hip_viscous_friction >= 0.0F &&
           parameters->knee_viscous_friction >= 0.0F && parameters->gravity > 0.0F;
}

int exo_dynamics_mass_matrix(
    const exo_model_parameters_t *parameters,
    exo_real_t hip,
    exo_real_t knee,
    exo_real_t mass_matrix[2][2])
{
    exo_real_t coupling;
    exo_real_t cosine;

    if (!exo_model_parameters_valid(parameters) || mass_matrix == NULL ||
        !finite_real(hip) || !finite_real(knee)) {
        return 0;
    }
    (void)hip;
    coupling = parameters->shank_mass * parameters->thigh_length * parameters->shank_com;
    cosine = cosf(knee);
    mass_matrix[0][0] =
        parameters->thigh_inertia + parameters->shank_inertia +
        parameters->thigh_mass * parameters->thigh_com * parameters->thigh_com +
        parameters->shank_mass *
            (parameters->thigh_length * parameters->thigh_length +
             parameters->shank_com * parameters->shank_com) +
        2.0F * coupling * cosine;
    mass_matrix[0][1] =
        parameters->shank_inertia +
        parameters->shank_mass *
            (parameters->shank_com * parameters->shank_com +
             parameters->thigh_length * parameters->shank_com * cosine);
    mass_matrix[1][0] = mass_matrix[0][1];
    mass_matrix[1][1] = parameters->shank_inertia +
                        parameters->shank_mass * parameters->shank_com * parameters->shank_com;
    return 1;
}

int exo_dynamics_knee_terms(
    const exo_model_parameters_t *parameters,
    const exo_reference_state_t *state,
    exo_real_t *coriolis,
    exo_real_t *gravity,
    exo_real_t *friction)
{
    if (!exo_model_parameters_valid(parameters) || state == NULL || coriolis == NULL ||
        gravity == NULL || friction == NULL) {
        return 0;
    }
    if (!finite_real(state->hip) || !finite_real(state->hip_velocity) ||
        !finite_real(state->hip_acceleration) || !finite_real(state->knee) ||
        !finite_real(state->knee_velocity) || !finite_real(state->knee_acceleration)) {
        return 0;
    }
    *coriolis = parameters->shank_mass * parameters->thigh_length *
                parameters->shank_com * sinf(state->knee) *
                state->hip_velocity * state->hip_velocity;
    *gravity = parameters->shank_mass * parameters->shank_com * parameters->gravity *
               sinf(state->hip + state->knee);
    *friction = parameters->knee_viscous_friction * state->knee_velocity;
    return 1;
}

int exo_dynamics_required_knee_torque(
    const exo_model_parameters_t *parameters,
    const exo_reference_state_t *reference,
    exo_real_t *torque)
{
    exo_real_t mass_matrix[2][2];
    exo_real_t coriolis;
    exo_real_t gravity;
    exo_real_t friction;

    if (torque == NULL) {
        return 0;
    }
    *torque = 0.0F;
    if (!exo_dynamics_mass_matrix(parameters, reference != NULL ? reference->hip : 0.0F,
                                  reference != NULL ? reference->knee : 0.0F, mass_matrix) ||
        !exo_dynamics_knee_terms(parameters, reference, &coriolis, &gravity, &friction)) {
        return 0;
    }
    *torque = mass_matrix[1][0] * reference->hip_acceleration +
              mass_matrix[1][1] * reference->knee_acceleration + coriolis + gravity + friction;
    return finite_real(*torque);
}
