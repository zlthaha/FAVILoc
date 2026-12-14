# Stage C.3: Recovery Covariance Consistency

C.3 removes the scalar `1/trace(R)` approximation from recovery estimation.
Translation re-estimation after scale-prior fusion and local SE(2) refinement
now use the complete two-dimensional information matrix `R^-1`.  The local
SE(2) refinement solves the Gauss-Newton normal equations with the position
Jacobian `[I, d(Rp)/d yaw]`, then recomputes inliers and covariance.

This change affects only recovery proposal estimation.  The ordinary
innovation gate, physical residual gate, factor covariance inflation, and
alignment-covariance policy are unchanged.  In particular, alignment
covariance is still not added to the ordinary gate, so C.3 does not introduce
double counting or silently change healthy tracking behavior.

The unit test `HandlesAnisotropicTranslationCovariance` checks that positive
anisotropic ENU covariances are accepted and produce a finite weighted
recovery solution.  Validate runtime behavior with fixed-input A/B replay on
Zhouzhi 4 and 9 before enabling any further covariance changes.
