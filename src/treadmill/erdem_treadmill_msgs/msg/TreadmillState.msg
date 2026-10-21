# Commanded treadmill state after limits and ramps (what the sim is told to do).
std_msgs/Header header
float64 speed_target        # accepted belt speed target [m/s]
float64 speed               # current ramped belt speed magnitude [m/s]; belt moves toward the rear
float64 incline_target      # accepted incline target [%]
float64 incline             # current ramped incline [%]
float64 incline_angle_deg   # atan(incline/100) [deg]
