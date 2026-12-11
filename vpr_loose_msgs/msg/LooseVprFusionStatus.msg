# Runtime status and paper-experiment diagnostics of the loose 2.5D fusion
# node.  This is deliberately separate from VINS-Fusion diagnostics.
std_msgs/Header header

uint16 CONTRACT_VERSION=11
uint16 contract_version
uint32 vio_epoch

uint8 STATE_WAITING_FOR_EPOCH=0
uint8 STATE_BOOTSTRAP_COLLECTING=1
uint8 STATE_ALIGNED=2
uint8 STATE_GLOBAL_RECOVERY=3
uint8 STATE_GLOBAL_PROBE=4
uint8 state

uint8 EVENT_NONE=0
uint8 EVENT_EPOCH_RESET=1
uint8 EVENT_BOOTSTRAP_SAMPLE_ACCEPTED=2
uint8 EVENT_BOOTSTRAP_SAMPLE_REJECTED=3
uint8 EVENT_BOOTSTRAP_INITIALIZED=4
uint8 EVENT_UPDATE_ACCEPTED=5
uint8 EVENT_UPDATE_REJECTED_INNOVATION=6
uint8 EVENT_MEASUREMENT_INVALID=7
uint8 EVENT_MEASUREMENT_STALE_EPOCH=8
uint8 EVENT_MEASUREMENT_NO_ODOM=9
uint8 EVENT_MEASUREMENT_QUEUE_OVERFLOW=10
uint8 EVENT_MATCHER_NON_VALID=11
uint8 EVENT_UPDATE_NUMERICAL_FAILURE=12
uint8 EVENT_MEASUREMENT_OUT_OF_ORDER=13
uint8 EVENT_GLOBAL_RECOVERY_REQUESTED=14
uint8 EVENT_GLOBAL_RECOVERY_ACCEPTED=15
uint8 EVENT_PREDICTED_MEASUREMENT_SUPPRESSED=16
uint8 EVENT_GLOBAL_PROBE_STARTED=17
uint8 EVENT_GLOBAL_PROBE_SAMPLE=18
uint8 EVENT_GLOBAL_PROBE_CANCELLED=19
uint8 event
string event_detail

uint64 query_id
string tile_id

uint32 bootstrap_sample_count
uint32 bootstrap_inlier_count
uint32 bootstrap_unique_tile_count
float64 bootstrap_baseline_m
float64 bootstrap_rmse_m
float64 innovation_chi2

uint32 accepted_measurement_count
uint32 rejected_measurement_count
uint32 dropped_no_odom_count
uint32 matcher_failure_count

# Local scale applied only to VIO translation increments at the newest active
# graph node. The satellite map and ENU coordinates always remain metric.
float64 vio_translation_scale

# Online health/recovery state.  STATE_GLOBAL_RECOVERY keeps publishing the
# propagated fused trajectory, but requests independent global retrieval and
# prevents predicted-tile measurements from authorizing relocalization.
bool global_recovery_required
# Event-driven global retrieval may run before formal recovery. Probe samples
# are quarantined and cannot directly update the graph.
bool global_probe_required
uint32 consecutive_matcher_failures
# Spatially separated innovation contradictions retained in the current
# rejection streak; accepted absolute evidence clears the count.
uint32 consecutive_innovation_rejections
uint32 global_recovery_sample_count
uint32 global_probe_sample_count
# Quarantined translation hypotheses formed from sparse, spatially separated
# global observations. Corrections are added to the current internal fused EN
# position only for recovery candidate ordering; they never update the graph.
uint32 recovery_hint_count
float64[] recovery_hint_east_correction_m
float64[] recovery_hint_north_correction_m
float64[] recovery_hint_sigma_m
uint32[] recovery_hint_support_count
float64[] recovery_hint_baseline_m
# True only while the public causal output is smoothly catching up after an
# independently validated recovery commit.
bool recovery_output_convergence_active
float64 seconds_since_last_absolute
float64 distance_since_last_absolute_m

# Bounded recovery retrieval starts from the last trusted absolute camera
# observation and propagates only raw VIO relative motion with its saved yaw
# and scale. This search-only reference never changes graph innovations,
# graph states, or the independently validated recovery commit. "Trusted"
# means admitted by the estimator, not ground-truth certified. Quarantined
# recovery observations/hints cannot move this reference.
# Stamp is the raw VIO sample used for the current camera prediction; clients
# must check its freshness against the query exposure timestamp. A stale or
# absent reference must never authorize an unbounded global recovery search.
bool recovery_search_valid
builtin_interfaces/Time recovery_search_stamp
builtin_interfaces/Time recovery_search_reference_stamp
float64 recovery_search_east_m
float64 recovery_search_north_m

# Instantaneous VINS-to-ENU correction at the newest active pose-graph node.
# It is a diagnostic/output transform, not a claim that one rigid transform
# explains the entire drift-corrected history; scale is reported separately
# above because it cannot be represented by a ROS rigid transform. Covariance
# is NaN before init.
geometry_msgs/PoseWithCovariance alignment
