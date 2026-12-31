# Repeated by the active skill. Position in world (m), unit quaternion wxyz.
string session_id
uint8 WALK=1
uint8 STANCE=2
uint8 mode
float64[3] position
float64[4] orientation_wxyz
# Optional local parking reference in WALK. Ignored for ordinary TCP tracking.
bool park
float64[3] parking_xy_yaw
bool close_gripper
# Optional validated STANCE posture from PlanParking
bool guided
float64 pitch_reference
float64[6] arm_reference
# Optional world XYZ triples at +20 ms through +600 ms, same orientation.
# Empty for ordinary pose targets. A shorter preview holds its final position.
float64[<=90] future_xyz
