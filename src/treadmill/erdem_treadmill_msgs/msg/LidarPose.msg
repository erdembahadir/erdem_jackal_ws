# Pose of base_link in the treadmill frame from lidar scan-to-reference registration (one per scan).
std_msgs/Header header          # stamp = scan stamp, frame_id = treadmill frame
float64 x
float64 y
float64 yaw
float64[9] covariance           # row-major 3x3 over (x, y, yaw), inflated in weak directions
float64[3] eigenvalues          # eigenvalues of the registration Hessian per inlier, ascending
float64[9] eigenvectors         # row i = eigenvector of eigenvalues[i] over (x [m], y [m], yaw [rad])
float64 fitness                 # RMS point-to-reference distance of the inliers [m]
float64 inlier_ratio
uint32 num_source               # points after crop + downsampling
uint32 num_inliers
uint32 iterations
float64 processing_ms           # wall time of the registration
float64 latency_ms              # wall time from receiving the scan to publishing the pose
bool converged
bool valid                      # converged and fitness / inlier ratio acceptable
