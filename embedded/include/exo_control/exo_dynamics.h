#ifndef EXO_CONTROL_EXO_DYNAMICS_H
#define EXO_CONTROL_EXO_DYNAMICS_H

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Portable sagittal-plane two-link dynamics in SI units.
 * q1: thigh angle relative to vertical [rad].
 * q2: relative knee angle [rad].
 * Rates and accelerations use rad/s and rad/s^2; torques use N*m.
 * Parameters are synthetic demonstration values, not identified human or
 * commercial-device parameters.
 */
typedef float exo_real_t;

typedef struct {
    exo_real_t thigh_mass;
    exo_real_t shank_mass;
    exo_real_t thigh_length;
    exo_real_t shank_length;
    exo_real_t thigh_com;
    exo_real_t shank_com;
    exo_real_t thigh_inertia;
    exo_real_t shank_inertia;
    exo_real_t hip_viscous_friction;
    exo_real_t knee_viscous_friction;
    exo_real_t gravity;
} exo_model_parameters_t;

typedef struct {
    exo_real_t hip;
    exo_real_t hip_velocity;
    exo_real_t hip_acceleration;
    exo_real_t knee;
    exo_real_t knee_velocity;
    exo_real_t knee_acceleration;
} exo_reference_state_t;

int exo_model_parameters_valid(const exo_model_parameters_t *parameters);

int exo_dynamics_mass_matrix(
    const exo_model_parameters_t *parameters,
    exo_real_t hip,
    exo_real_t knee,
    exo_real_t mass_matrix[2][2]);

int exo_dynamics_knee_terms(
    const exo_model_parameters_t *parameters,
    const exo_reference_state_t *state,
    exo_real_t *coriolis,
    exo_real_t *gravity,
    exo_real_t *friction);

int exo_dynamics_required_knee_torque(
    const exo_model_parameters_t *parameters,
    const exo_reference_state_t *reference,
    exo_real_t *torque);

#ifdef __cplusplus
}
#endif

#endif
