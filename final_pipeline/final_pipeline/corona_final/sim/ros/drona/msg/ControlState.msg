# /drone/control_state  -  published by control_sim.py at CONTROL_HZ (40 Hz).
# Same 18 values, order and units as the old Float32MultiArray (index in brackets).
# Values that are not available are NaN (e.g. errors while not FLYING).

uint8 DISARMED=0
uint8 ARMED=1
uint8 TAKEOFF=2
uint8 FLYING=3
uint8 LANDING=4

std_msgs/Header header

# filtered drone position (height above ground)
float32 est_x_m          # [0]
float32 est_y_m          # [1]
float32 est_h_m          # [2]

# ramped internal target
float32 tgt_x_m          # [3]
float32 tgt_y_m          # [4]
float32 tgt_h_m          # [5]

# position error (target - estimate)
float32 err_x_cm         # [6]
float32 err_y_cm         # [7]
float32 err_h_cm         # [8]

# filtered velocity
float32 vel_x_mps        # [9]
float32 vel_y_mps        # [10]
float32 vel_h_mps        # [11]

float32 pose_age_s       # [12] time since the last accepted camera pose (capped at 99)
uint8 state              # [13] one of the constants above
float32 ground_cam_z_m   # [14] camera->drone distance on the ground, measured at arming

# last raw WhyCon sample
float32 raw_cam_x_m      # [15]
float32 raw_cam_y_m      # [16]
float32 raw_cam_z_m      # [17]
