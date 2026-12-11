# vpr_loose_msgs

This package defines the ROS messages used by the VINS-Mono/VPR loose-coupling
pipeline.

The package and message names are intentionally distinct from the
VINS-Fusion interfaces:

- VINS-Fusion: `vins/vpr_msg`, `vins/vpr_query_msg`
- Loose coupling: `vpr_loose_msgs/LooseVprQuery`,
  `vpr_loose_msgs/LooseVprRetrieval`,
  `vpr_loose_msgs/LooseVprMeasurement`,
  `vpr_loose_msgs/LooseVprFusionStatus`

The default topics are `/loose_vpr/query`, `/loose_vpr/retrieval` and
`/loose_vpr/measurement`; fusion diagnostics use
`/loose_vpr/fusion/status`. The retrieval message contains DINO/VLAD candidate
tile IDs only. Local feature matching and georeferencing belong to the
fusion-side asynchronous matcher that produces `LooseVprMeasurement`.
Contract v8 requires a one-pass distorted-image-to-virtual-nadir remap and
explicitly records whether Query has also applied the North rotation.
Retrieval and Matcher consume the same pixels without rotating them again;
when yaw is unknown, they retain the original initialization path. The valid
mask and virtual-nadir semantics let Matcher map the virtual principal point
to the physical camera center horizontally.
The contract also labels candidates and measurements as
global-retrieval or fused-position-predicted. Fusion may use the latter for
efficient local tracking, but never as independent evidence for a large
relocalization.
`LooseVprFusionStatus` contract v10 includes the event-driven
`STATE_GLOBAL_PROBE` and quarantined sparse recovery-position hypotheses.
Retrieval may use those hypotheses only to order global candidates; Fusion
still requires the existing independent multi-frame validation before any
graph transaction.
For a fused-position prediction, `predicted_tile_id` is the primary tile
nearest the predicted position, while `tile_id` is the candidate actually
selected by Matcher. It may be the primary tile or one of its bounded
neighbours; both remain prediction-derived measurements in Fusion.
The message definitions in `msg/` are the authoritative source for field,
timestamp, frame and covariance requirements.
