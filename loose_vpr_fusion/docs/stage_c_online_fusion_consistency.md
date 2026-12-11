# Stage C.1: Online Fusion Consistency Diagnostics

This stage is diagnostic-only and intentionally preserves estimator behavior.

- `anchor`: a global-retrieval observation used to initialize the epoch-static
  `G_EV` alignment. It is not inserted a second time as an instantaneous factor.
- `instant_vpr`: a normal predicted-position VPR observation used by the
  fixed-lag graph during healthy tracking.
- `recovery`: an independently retrieved observation collected while a global
  probe or recovery is active.

The measurement timestamp remains the camera exposure timestamp. C.1 and C.2
use only the exact optimized VIO pose with the same timestamp. Diagnostics
report `exact` or `none`; there is no Fusion-side time offset or interpolation.

`matcher_processing_sec` records Matcher pipeline duration. It is not an
exposure-to-result timestamp error and is not used to construct `R_delay`.
Under the current VINS message contract, timestamp uncertainty is zero and
`R_delay` is therefore zero.

Alignment covariance is propagated through graph initialization,
marginalization, and output covariance. It is not added again to the normal
innovation gate, avoiding double counting of the graph prior. Repeated-tile
inflation and process variance remain unchanged and are reported separately.

C.2 is validated with fixed-input replay to ensure exact association preserves
the previous estimator behavior.
