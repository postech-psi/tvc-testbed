# What the controller and the ground station need to know about the autopilot and the pilot,
# in one message.
#
# Published by whichever program stands between the controller and the vehicle: the PX4
# bridge on the vehicle, the Gazebo adapter in simulation. The controller therefore never
# reads PX4's own messages and runs unchanged in both.

std_msgs/Header header

# --- autopilot ----------------------------------------------------------------
bool armed                  # the outputs are live
bool offboard               # the autopilot is applying this computer's actuator commands
bool preflight_ok           # the autopilot's arming checks pass for its current mode
string mode                 # the autopilot's mode, as text, for people
bool height_valid           # the autopilot has a height and climb-rate estimate

# --- pilot --------------------------------------------------------------------
bool rc_valid               # the transmitter is being received
float32 throttle            # throttle stick, 0 (bottom) to 1 (top); NaN without RC
float32 stick_roll          # right stick: to the right positive, -1 to 1
float32 stick_pitch         # right stick: forward positive, -1 to 1
float32 stick_yaw
bool kill_switch_visible    # the kill switch channel reaches this computer
bool kill_switch            # and it is engaged

# --- battery ------------------------------------------------------------------
float32 battery_v           # NaN when unknown
float32 battery_a

# --- how a flight ended -------------------------------------------------------
bool stopping               # a stop is being carried out: motors off, disarm sent
string end_reason           # why the last flight ended; empty again once the next is armed

# --- timing -------------------------------------------------------------------
# state_age_s: from the instant the autopilot sampled its sensors to the arrival of that
# state here. It compares the autopilot's clock with this computer's, so it is only as good
# as their synchronisation. loop_s: from the arrival of a state here to the command computed
# from it leaving for the autopilot, on this computer's clock alone. NaN while unknown.
float32 state_age_s
float32 loop_s
