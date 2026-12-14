# Pure global-descriptor retrieval result for one LooseVprQuery.
#
# header.stamp and header.frame_id must exactly copy the originating query
# header. This message contains candidate tile identifiers only; it must not
# contain local-feature matches, a homography or a geodetic position.
std_msgs/Header header

# Must match the originating LooseVprQuery contract version.
uint16 CONTRACT_VERSION=8
uint16 contract_version

# Must exactly match the originating query.
uint32 vio_epoch
uint64 query_id

# Retrieval status. Zero-initialized messages are never publishable results.
uint8 STATUS_UNKNOWN=0
uint8 STATUS_SUCCESS=1
uint8 STATUS_INVALID_QUERY=2
uint8 STATUS_NO_CANDIDATE=3
uint8 STATUS_SUPERSEDED=4
uint8 STATUS_INTERNAL_ERROR=255
uint8 status

# Provenance of the candidate list.  Position-predicted candidates are useful
# for efficient tracking but are not independent evidence for a large global
# relocalization.  GLOBAL candidates are produced by DINO/VLAD retrieval and
# may be used as independent recovery evidence after geometric verification.
uint8 SOURCE_UNKNOWN=0
uint8 SOURCE_GLOBAL_RETRIEVAL=1
uint8 SOURCE_FUSED_POSITION_PREDICTION=2
uint8 candidate_source

# Snapshot of the fused-position prediction available when this query was
# processed.  It is diagnostic context even when candidate_source is GLOBAL.
# EN coordinates use the fusion map frame. predicted_tile_distance_m is the
# distance from the prediction to predicted_tile_id's centre.
bool fused_prediction_valid
float64 fused_prediction_east_m
float64 fused_prediction_north_m
string predicted_tile_id
float64 predicted_tile_distance_m

# Monotonic-clock duration from query receipt by the retrieval node to result
# publication, including time spent in its latest-query input buffer.
builtin_interfaces/Duration processing_time

# Stable identifiers/checksums for the global-descriptor database and the
# DINO/VLAD retrieval configuration. database_id must identify the same tile
# manifest used by the fusion-side satellite feature-cache index.
string database_id
string vpr_config_id

# Exact north-rotation state consumed by retrieval, copied from the query so
# the matcher can verify that both stages used the same normalization.
bool north_rotation_valid
float64 north_rotation_deg
uint8 north_rotation_source
bool north_rotation_applied

# requested_top_k is the configured retrieval output limit. On SUCCESS,
# tile_ids and scores have equal non-zero lengths no greater than this limit,
# are sorted by descending score, and contain no duplicate tile IDs.
# A position-prediction result keeps predicted_tile_id first and may append
# nearby fallback tiles in increasing centre-distance order. A tile_id has no
# file extension and must be resolvable by the matcher feature-cache index.
# Higher scores always mean better candidate order.
uint32 requested_top_k
string[] tile_ids
float32[] scores
