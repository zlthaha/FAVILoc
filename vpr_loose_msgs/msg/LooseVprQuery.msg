# Query contract from the VINS-Mono side to the loose-coupled VPR node.
#
# header.stamp is the original camera exposure timestamp.
# header.frame_id is the VINS local world frame, normally "vins_world".
# image.header.stamp must equal header.stamp.
# image.header.frame_id identifies the camera optical frame.
std_msgs/Header header

# Runtime contract guard. Publishers must set contract_version to this value.
uint16 CONTRACT_VERSION=8
uint16 contract_version

# Monotonically increasing identifier assigned by the query bridge.
# The VPR node must copy it into LooseVprRetrieval.query_id. The fusion-side
# matcher subsequently copies it into LooseVprMeasurement.query_id.
# vio_epoch increments whenever the VINS local world frame is reset or time
# moves backwards. query_id is monotonic only within one epoch.
uint32 vio_epoch
uint64 query_id

# Geometry-normalized query image. The query bridge uses one inverse remap to
# rectify the selected frontend frame, reproject it to a same-centre virtual
# nadir camera, and optionally apply a known North-up rotation. Appearance
# enhancement remains a downstream operation.
sensor_msgs/Image image

# Binary uint8 mask matching image pixels: 255 denotes pixels backed by the
# original camera image and 0 denotes remap/warp padding.
sensor_msgs/Image valid_mask

# Virtual-camera calibration matching image pixels. camera_info.header must
# match the image timestamp and optical frame. K's principal point is the
# gravity-down reference pixel whose mapped satellite coordinate observes the
# original camera center horizontally.
sensor_msgs/CameraInfo camera_info

# True when image pixels are rectified according to camera_info. Contract-v8
# Query publishers set true; Retrieval and Matcher reject false instead of
# performing another full-image rectification.
bool image_is_rectified

# True when image has additionally been reprojected to a same-center virtual
# camera whose optical axis is gravity-down. Contract-v8 Query publishers set
# true; Retrieval and Matcher reject false because horizontal georeferencing
# maps this virtual principal point. The remap changes image rays and the
# principal point but never changes the physical camera center.
bool image_is_virtual_nadir

# True only when q_vins_body is valid and normalized.
bool body_attitude_valid

# Exact frontend-image/optimized-VIO association is required. Publishers set
# this to zero; interpolation is not part of the contract.
builtin_interfaces/Duration body_attitude_time_error

# Rotation from the VIO IMU/body frame to header.frame_id (VINS world).
# In vector form: v_vins = R(q_vins_body) * v_body.
# The pure retrieval node must not use it. The fusion-side matcher combines it
# with a timestamp-associated online B<-C extrinsic snapshot. When
# body_attitude_valid is false, publishers must send the identity quaternion.
geometry_msgs/Quaternion q_vins_body

# Full North-up normalization associated with this query. When
# north_rotation_applied is false, this angle remains for Retrieval/Matcher to
# apply downstream. When true, Query has already included it in the single
# inverse remap and downstream consumers must not rotate the image again.
# Positive values follow cv::getRotationMatrix2D: counter-clockwise image
# rotation in degrees, normalized to [-180, 180].  When false, retrieval uses
# the unrotated image and matcher may initialize this angle geometrically.
uint8 ROTATION_SOURCE_NONE=0
uint8 ROTATION_SOURCE_PRIOR=1
uint8 ROTATION_SOURCE_MATCHER=2
bool north_rotation_valid
float64 north_rotation_deg
uint8 north_rotation_source
bool north_rotation_applied
