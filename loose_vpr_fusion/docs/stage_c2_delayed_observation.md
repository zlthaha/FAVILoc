# Stage C.2: Exact Exposure-Time VIO Association

Fusion uses the camera exposure timestamp directly. VINS applies its `td`
internally while integrating IMU data, but publishes optimized odometry with
the original image timestamp. Fusion therefore performs only an exact lookup
in its retained VIO history.

Nearest-neighbour association, interpolation, extrapolation, and a second
Fusion-side camera/VIO offset are unsupported. If the exact pose has left the
retained history or active graph, the measurement is rejected and the reason
is logged as `EVENT_MEASUREMENT_NO_ODOM`.

Matcher processing duration remains a performance diagnostic only. It is not a
timestamp error and is not converted into a covariance term. Existing delay
covariance output columns remain zero-valued for schema compatibility.
