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
