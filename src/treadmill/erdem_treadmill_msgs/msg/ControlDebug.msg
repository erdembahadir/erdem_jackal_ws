# Controller debug: errors, terms, saturation, mode (published by controller_node at 50 Hz).
std_msgs/Header header
string controller               # active plugin: pid | ff_only
string mode                     # run | low_speed | ff | invalid
string input                    # estimate topic in use
float64 ex                      # position errors in the treadmill frame (estimate - setpoint)
float64 ey
float64 eyaw
float64 v_b_hat                 # estimated belt speed used as feed-forward [m/s]
float64 v_cmd                   # commanded wheel speed [m/s]
float64 w_cmd                   # commanded yaw rate [rad/s]
float64 ff                      # feed-forward term of v
float64 p_x                     # -kp_x * ex
float64 i_x                     # integral term of the longitudinal loop (velocity units)
float64 d_x
float64 p_yaw                   # -2 zeta wn eyaw
float64 p_y                     # -(wn^2 / v_sched) ey
float64 i_y
bool sat_v
bool sat_w
bool valid
bool freeze                       # integrators frozen (supervisor hold / estop)
bool reentry                      # bumpless re-entry rate limit active
string supervisor                 # supervisor state seen by the controller: normal | hold | estop | ''
uint32 jump_count                 # cumulative estimate-jump detections (jump_position / jump_yaw)
float64 compute_us                # wall time of the active controller's compute() in this cycle [us], steady clock; 0 = no
                                  # compute this cycle (disengaged, invalid, e-stop) or a bag recorded before the field existed
