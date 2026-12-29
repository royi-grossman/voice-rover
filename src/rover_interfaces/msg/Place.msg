uint8 TAG=0
uint8 VOICE=1
uint8 START=2

string name
geometry_msgs/Pose pose    # where the robot should stand, in the map frame
uint8 source
uint32 observations
float32 sign_distance        # m from there straight ahead to the sign; 0 if there is none
geometry_msgs/Pose other_pose  # the same before the other face of the sign,
float32 other_sign_distance  # 0 if that is not known
