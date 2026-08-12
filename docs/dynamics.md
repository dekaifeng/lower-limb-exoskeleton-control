# Planar leg dynamics

The model is an independent implementation of the standard two-link planar
manipulator equations. The generalized coordinates are the thigh angle from
vertical, `q1`, and relative knee angle, `q2`.

\[
M(q)\ddot q + c(q,\dot q) + G(q) + B\dot q = \tau
\]

For link masses `m1`, `m2`, inertias `I1`, `I2`, thigh length `l1`, and
center-of-mass distances `r1`, `r2`, the implemented inertia terms are:

\[
M_{11}=I_1+I_2+m_1r_1^2+m_2(l_1^2+r_2^2+2l_1r_2\cos q_2)
\]

\[
M_{12}=M_{21}=I_2+m_2(r_2^2+l_1r_2\cos q_2),\qquad
M_{22}=I_2+m_2r_2^2.
\]

The hip position, velocity, and acceleration are prescribed by the analytic
synthetic gait generator. The simulator solves only the knee row:

\[
\ddot q_2 = M_{22}^{-1}(\tau_2-M_{21}\ddot q_1-c_2-G_2-B_2\dot q_2).
\]

All numerical values in `configs/` are illustrative synthetic parameters, not
identified human-subject or commercial-device parameters.
