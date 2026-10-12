# The inside of one control step, for logs and the ground station. Not used for control.
# Angles in degrees and rates in degrees per second, in the rocket convention of
# docs/GUIDE.md: index 0 pitch (about body x), 1 yaw (about body y), 2 roll (about the thrust axis).

std_msgs/Header header

string phase                # idle, spool, climb, fly, land, done; empty outside a flight
string note                 # why the sequence is waiting, for the operator

float64[3] attitude_deg     # measured
float64[3] error_deg        # tilt about x, tilt about y, twist about z (desired minus measured)
float64[3] rate_dps         # measured body rates
float64[3] rate_target_dps  # output of the attitude loop
float64 tilt_deg            # thrust axis of the body from vertical

float64 height_m            # height estimate above the floor the flight started from
float64 height_target_m     # NaN while the altitude loop is off
float64 climb_mps           # climb-rate estimate

float64 thrust_n            # thrust handed to the allocation; 0 while the attitude loop is off
bool hold_integrators

float64 dt_s                # time step this control step used
float64 state_age_s         # age of the state estimate when the step started
float64 compute_s           # time the step took
