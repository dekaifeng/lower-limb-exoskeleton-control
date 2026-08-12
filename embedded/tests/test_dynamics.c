#include "exo_control/exo_dynamics.h"
#include "default_parameters.h"

#include <math.h>
#include <stdio.h>

#define CHECK(condition)                                                               \
    do {                                                                               \
        if (!(condition)) {                                                            \
            (void)fprintf(stderr, "CHECK failed at %s:%d: %s\n", __FILE__, __LINE__, \
                          #condition);                                                  \
            return 1;                                                                  \
        }                                                                              \
    } while (0)

static int test_mass_matrix(void)
{
    const exo_model_parameters_t model = EXO_DEFAULT_MODEL_PARAMETERS;
    exo_real_t mass[2][2];
    exo_real_t determinant;

    CHECK(exo_dynamics_mass_matrix(&model, 0.2F, 0.5F, mass) == 1);
    CHECK(fabsf(mass[0][1] - mass[1][0]) < 1.0e-7F);
    determinant = mass[0][0] * mass[1][1] - mass[0][1] * mass[1][0];
    CHECK(mass[0][0] > 0.0F);
    CHECK(determinant > 0.0F);
    CHECK(exo_dynamics_mass_matrix(NULL, 0.0F, 0.0F, mass) == 0);
    CHECK(exo_dynamics_mass_matrix(&model, NAN, 0.0F, mass) == 0);
    return 0;
}

static int test_gravity_convention_and_typical_output(void)
{
    const exo_model_parameters_t model = EXO_DEFAULT_MODEL_PARAMETERS;
    exo_reference_state_t state = {0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F};
    exo_real_t coriolis;
    exo_real_t gravity;
    exo_real_t friction;
    exo_real_t torque;

    CHECK(exo_dynamics_knee_terms(&model, &state, &coriolis, &gravity, &friction) == 1);
    CHECK(fabsf(gravity) < 1.0e-7F);
    state.hip = 0.2F;
    state.knee = 0.3F;
    state.hip_velocity = 0.4F;
    state.knee_velocity = -0.2F;
    state.hip_acceleration = 0.5F;
    state.knee_acceleration = -0.6F;
    CHECK(exo_dynamics_knee_terms(&model, &state, &coriolis, &gravity, &friction) == 1);
    CHECK(gravity > 0.0F);
    CHECK(exo_dynamics_required_knee_torque(&model, &state, &torque) == 1);
    CHECK(isfinite((double)torque) != 0);
    CHECK(exo_dynamics_required_knee_torque(&model, NULL, &torque) == 0);
    return 0;
}

int main(void)
{
    CHECK(test_mass_matrix() == 0);
    CHECK(test_gravity_convention_and_typical_output() == 0);
    return 0;
}
