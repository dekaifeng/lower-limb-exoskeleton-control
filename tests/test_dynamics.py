import numpy as np

from exo_control.models.planar_leg import PlanarLegModel


def test_dynamics_terms_have_expected_shape_and_are_finite() -> None:
    model = PlanarLegModel()
    q = np.array([0.2, 0.5])
    dq = np.array([0.4, -0.3])
    terms = (model.mass_matrix(q), model.coriolis(q, dq), model.gravity(q), model.friction(dq))
    assert terms[0].shape == (2, 2)
    assert all(term.shape == (2,) for term in terms[1:])
    assert all(np.all(np.isfinite(term)) for term in terms)


def test_mass_matrix_is_symmetric_positive_definite() -> None:
    model = PlanarLegModel()
    for knee_angle in np.linspace(-1.2, 1.2, 25):
        mass = model.mass_matrix([0.1, knee_angle])
        np.testing.assert_allclose(mass, mass.T, atol=1e-12)
        assert np.all(np.linalg.eigvalsh(mass) > 0.0)


def test_gravity_is_zero_when_links_are_vertical() -> None:
    gravity = PlanarLegModel().gravity([0.0, 0.0])
    np.testing.assert_allclose(gravity, [0.0, 0.0], atol=1e-12)


def test_knee_gravity_has_expected_sign_in_flexed_pose() -> None:
    assert PlanarLegModel().gravity([0.2, 0.3])[1] > 0.0
