# Absolute horizontal measurement produced by the fusion-side local-feature
# matcher for one associated LooseVprQuery and LooseVprRetrieval pair.
#
# header.stamp must be the original query image timestamp, not the result
# publication time. header.frame_id identifies the physical reference point
# frame and must equal the originating query image optical frame. WGS84 is the
# fixed geodetic datum of longitude/latitude fields, not a TF frame_id.
std_msgs/Header header

# Must match the originating LooseVprQuery contract version.
uint16 CONTRACT_VERSION=8
uint16 contract_version

# Must exactly match LooseVprQuery.query_id.
uint32 vio_epoch
uint64 query_id

# Processing result. Zero-initialized messages are never valid. The fusion
# node consumes position fields only when status is STATUS_VALID.
uint8 STATUS_UNKNOWN=0
uint8 STATUS_VALID=1
uint8 STATUS_NO_RETRIEVAL_CANDIDATE=2
uint8 STATUS_NO_GEOMETRIC_MATCH=3
uint8 STATUS_LOW_GEOMETRIC_QUALITY=4
uint8 STATUS_GEOREFERENCE_ERROR=5
uint8 STATUS_INVALID_QUERY=6
uint8 STATUS_NO_EXTRINSIC=7
uint8 STATUS_INTERNAL_ERROR=255
uint8 status

# Candidate provenance and prediction context copied exactly from the
# associated LooseVprRetrieval. predicted_tile_id is the primary tile nearest
# the fused prediction; tile_id below is the candidate selected by Matcher and
# may be that primary tile or one of its bounded neighbours. Fusion must not
# use any position-predicted measurement as independent evidence for a large
# global relocalization.
uint8 SOURCE_UNKNOWN=0
uint8 SOURCE_GLOBAL_RETRIEVAL=1
uint8 SOURCE_FUSED_POSITION_PREDICTION=2
uint8 candidate_source
bool fused_prediction_valid
float64 fused_prediction_east_m
float64 fused_prediction_north_m
string predicted_tile_id
float64 predicted_tile_distance_m

# Monotonic time from Query/Retrieval association to Measurement construction,
# including Matcher task-queue wait. ROS publication delay is excluded.
# Retrieval latency is reported by LooseVprRetrieval.processing_time.
builtin_interfaces/Duration processing_time

# Stable identifiers/checksums for the database manifest and VPR configuration,
# followed by the matched tile identifier.
string database_id
string vpr_config_id
string tile_id

# Exact online camera-IMU extrinsic snapshot used by the fusion-side matcher.
# It maps camera coordinates into the VIO IMU/body frame:
#   p_body = R(body_to_camera.rotation) * p_camera
#          + body_to_camera.translation
# extrinsic_stamp must exactly equal the query image timestamp and
# extrinsic_time_error must be zero. STATUS_VALID requires
# extrinsic_valid=true; interpolation is not part of the contract.
bool extrinsic_valid
builtin_interfaces/Time extrinsic_stamp
builtin_interfaces/Duration extrinsic_time_error
geometry_msgs/Transform body_to_camera

# Estimated horizontal WGS84 position of the query camera optical center.
# longitude_deg is in [-180, 180] and latitude_deg is in [-90, 90]. A mapped
# principal-ray ground point must be compensated or conservatively bounded
# before it can be reported as the camera-center position. No ECEF coordinate
# is carried in this interface.
float64 longitude_deg
float64 latitude_deg

# Horizontal covariance in the local East-North tangent plane at the reported
# WGS84 position, row-major [EE, EN, NE, NN], in m^2. For STATUS_VALID
# results it must be finite, symmetric and positive definite.
float64[4] horizontal_covariance_enu

uint8 COVARIANCE_UNKNOWN=0
uint8 COVARIANCE_APPROXIMATED=1
uint8 COVARIANCE_EMPIRICAL=2
uint8 COVARIANCE_BOOTSTRAP=3
uint8 covariance_type

# Retrieval diagnostics copied from the associated LooseVprRetrieval and
# geometric-verification diagnostics produced by the fusion-side matcher.
# Scores are algorithm specific but must be consistent within one
# database/configuration version.
float32 retrieval_score
float32 retrieval_margin
uint32 candidate_count
uint32 raw_match_count
uint32 inlier_count
float32 inlier_ratio
float32 reprojection_rmse_px
float32 inlier_coverage

# Local support for the particular principal point projected into the map.
# Unknown/unavailable support is neutral. These flags are confidence evidence,
# not a new validity gate or a statistically calibrated position covariance.
bool principal_support_evaluated
bool principal_support_strong

# Source-camera off-nadir angle between optical +Z and local Down (-Up), in
# degrees. 0 means vertically downward. Query has already removed this tilt in
# its virtual-nadir image, so the value is diagnostic only and never an
# acceptance gate or altitude correction. Set NaN when attitude is invalid.
float32 camera_tilt_deg

# Matcher-local rotation applied before SuperPoint/LightGlue. It is zero when
# Query already applied North-up in its composite remap. During no-prior
# startup the matcher may use a discrete sweep angle instead.
float64 applied_rotation_deg

# A valid local match may estimate the full pre-yaw-query-to-North rotation
# from the applied sweep angle plus affine-RANSAC residual rotation. Query uses
# this one-shot feedback as the reference for later VIO-relative propagation.
bool yaw_initialization_valid
float64 initialized_north_rotation_deg
