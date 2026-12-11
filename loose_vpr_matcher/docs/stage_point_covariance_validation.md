# Point-Level Covariance Validation

## Scope

This experiment evaluates whether LightGlue scores can be converted directly
into per-match pixel variances and used for weighted geometric estimation.  It
is an offline diagnostic only; the online Matcher continues to use the
standard RANSAC Homography.

## Models

For each candidate, the experiment compares:

1. standard RANSAC Homography;
2. score-weighted Homography;
3. standard Similarity/Procrustes;
4. score-weighted Similarity/Procrustes.

The score-weighted models use an experimental score-to-sigma mapping.  The
LightGlue score is not a calibrated feature localization covariance.

## Results

| Dataset | Model | Median GT error | P95 GT error | GT error >10 m |
|---|---|---:|---:|---:|
| Zhouzhi 4 | standard Homography | 3.506 m | 7.054 m | 62 |
| Zhouzhi 4 | weighted Homography | 3.619 m | 15.773 m | 149 |
| Zhouzhi 9 | standard Homography | 2.812 m | 5.847 m | 19 |
| Zhouzhi 9 | weighted Homography | 3.044 m | 10.134 m | 83 |

The weighted Homography also has higher pixel RMSE and more large pixel
residuals on both datasets.  The degradation is therefore not caused only by
a few georeferencing outliers.

## Conclusion

LightGlue scores must not be treated as statistically calibrated pixel
uncertainties.  In the tested form, score weighting makes high-score wrong
matches dominate the DLT/RANSAC hypothesis and worsens both geometric and
geographic accuracy.  The weighted Homography and weighted Procrustes models
are not promoted to the online Matcher.

The raw point diagnostics remain useful for coverage, residual, principal-ray
support, and degeneracy analysis.  These quantities may support candidate
quality evidence or conservative covariance inflation, but they do not justify
changing the point estimator without a separately calibrated localization
noise model.

## Stage Status

Fusion C.1, C.2, and C.3 are complete.  The point-level covariance study is
also complete as an offline negative result.  The next stage should freeze the
estimator and validate cross-scene generalization, recovery stress cases, and
runtime cost before considering any new online covariance model.
