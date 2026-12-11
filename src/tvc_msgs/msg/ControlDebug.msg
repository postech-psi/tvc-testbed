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

# Vehicle-confirmed horizontal hold state; never inferred from a laptop button.
string position_hold_state
string position_hold_reason
bool position_hold_enabled
bool position_hold_ready    # current navigation usable; ON captures the current local XY
float32 position_error_x_m
float32 position_error_y_m
float32 position_reference_x_m
float32 position_reference_y_m

# Vehicle-confirmed runtime altitude hold, independent of horizontal hold.
string altitude_hold_state
string altitude_hold_reason
bool altitude_hold_enabled
bool altitude_hold_active
float32 altitude_hold_target_m
bool altitude_reference_ready

# Finite horizontal test status; its targets share the GPS hold's local frame.
string position_test_state
string position_test_reason
string position_test_pattern
bool position_test_active
bool position_test_ready
int32 position_test_leg
int32 position_test_legs
float32 position_target_x_m
float32 position_target_y_m
# XZ paths (2026-12-11): height added to the ALT HOLD target, path origin, start gate.
float32 xz_offset_m
float32 position_test_origin_x_m
float32 position_test_origin_y_m
string xz_start_reason      # empty when an XZ path may start

# Operator-requested velocity descent; operator confirms contact and disarms.
string landing_state
string landing_reason
bool landing_enabled
bool landing_active
float32 landing_descend_mps
