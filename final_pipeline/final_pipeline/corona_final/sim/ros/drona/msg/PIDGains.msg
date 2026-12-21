# /drone/pid_gains  -  full PID gain set for control_sim.py (all 12 applied together).
# Units as in control_sim.py: RC microseconds per cm of error (Kp), per cm*s (Ki),
# per cm/s (Kd). Yaw: per degree. All values must be finite and >= 0.

string SOURCE_GUI=gui
string SOURCE_AUTO_TUNING=auto_tuning

std_msgs/Header header
string source            # SOURCE_GUI or SOURCE_AUTO_TUNING

# camera x -> PITCH
float64 kp_x
float64 ki_x
float64 kd_x

# camera y -> ROLL
float64 kp_y
float64 ki_y
float64 kd_y

# height -> THROTTLE
float64 kp_z
float64 ki_z
float64 kd_z

# heading -> YAW
float64 kp_yaw
float64 ki_yaw
float64 kd_yaw
