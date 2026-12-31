std_msgs/Header header
string owner
string mode
string reason
float64[3] base_velocity
float64 pitch
float64 pitch_target
float64 linear_speed
float64 angular_speed
uint8 support_count
float64[6] arm_target
bool mpc_active
bool mpc_warm
float64 mpc_ms
float64 mpc_position_error
float64 mpc_orientation_error
float64 mpc_bound_violation
float64 mpc_defect
# MuJoCo task instrumentation, valid only in the grasp scene
string payload_id
bool payload_present
float64[3] payload_xyz
bool bilateral
bool grounded
# Simulation time and the current world target used for MPC error reporting.
float64 sim_time
float64[3] mpc_reference_xyz
