# EKF output: pose of base_link in the treadmill (ground) frame, belt speed, quality.
std_msgs/Header header          # frame_id = treadmill frame
float64 x
float64 y
float64 yaw
float64[9] covariance           # row-major 3x3 over (x, y, yaw)
float64 belt_speed              # v_b [m/s], belt moves toward the rear
float64 belt_speed_variance
float64 icp_fitness             # of the last lidar update [m]
float64[3] icp_eigenvalues      # of the last lidar update (see LidarPose)
bool valid                      # lidar updates fresh (< timeout) and good
float64 lidar_age               # time since the last accepted lidar update [s]
float64 v_wheel                 # wheel speed input [m/s] (debug)
float64 gyro_bias               # [rad/s]
