# MuJoCo world axes, SI units. Forces are QP references before blending.
std_msgs/Header header
string mode
float64 mass
float64[3] com
float64[9] inertia_row_major
float64[3] base_xyz
float64[3] base_rpy
float64 blend
float64 pitch_target
bool solved
# Order FL FR RL RR
float64[4] target_fz
float64[4] contact_fz
