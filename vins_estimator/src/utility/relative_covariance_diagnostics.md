The relative covariance recorder is disabled unless
`VINS_RELATIVE_COVARIANCE_PATH` names a writable TSV file. Sampling defaults to
one optimized window per second; `VINS_RELATIVE_COVARIANCE_INTERVAL_SEC` can
change that interval (minimum 0.1 seconds). It writes diagnostics only and does
not change the solver, estimated states, ROS messages, or Fusion weights.

Each sample contains two relative transforms: window node 0 to node 10, and
node 9 to node 10. Their timestamps come from the same optimized window. The
reported covariance describes translation of the second IMU in the first
IMU frame, and a right-multiplicative small rotation of the relative attitude.
Translation blocks are in m², rotation blocks in rad², and cross blocks in
m·rad. `sigma_translation_rms_m` and `sigma_rotation_rms_rad` are the square
roots of one third of the corresponding covariance traces. `sigma_along_m`
projects translation uncertainty along the current relative displacement.

Ceres computes the joint covariance, including cross blocks, using every
active residual and the same robust losses. The relative covariance is
`J Σ_joint Jᵀ`, not a sum of independent pose marginals. VINS's analytic factors
and pose parameterization use a six-dimensional local Jacobian embedded in
the first six ambient columns; the diagnostic parameterization follows this
convention rather than interpreting a quaternion's ambient covariance.

A separate problem clone shares read-only factor objects and parameter
values. It conditions the first pose's three position coordinates and its
global yaw, while retaining both tilt directions and all other unfixed
estimator variables. This removes the four usual VIO gauge freedoms without
changing the original optimization problem. With GNSS anchors or an absolute
marginalization prior, this is explicitly a *conditioned* posterior, not an
unconditional absolute covariance. GNSS settling is marked in the output.

SPARSE_QR rejects rank deficiency; failures produce `valid=0` and NaN
covariance, never a zero covariance or a silently truncated pseudoinverse.
The recorder runs before `double2vector()` changes the publication gauge.
`compute_sec` records cloning, evaluation and covariance factorization time.

These are local posterior uncertainties under VINS's effective residual
weights, frozen marginalization linearization and robust losses. They cannot
account for calibration errors, shared attitude biases, incorrect residual
noise assumptions or arbitrary errors outside that model. Their metric units
do not make them calibrated real-world error covariances. Assess sensitivity
to degradation and empirical coverage before using them to set Fusion weights.

The stand-alone math check in `vins_estimator/test/relative_covariance_math_test.cpp`
verifies the relative-transform Jacobian by finite differences, cancellation
of common translation uncertainty through the cross blocks, and invariance
to the global yaw gauge.
