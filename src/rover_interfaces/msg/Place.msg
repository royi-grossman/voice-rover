uint8 TAG=0
uint8 VOICE=1
uint8 START=2

string name
geometry_msgs/Pose pose    # where the robot should stand, in the map frame
uint8 source
uint32 observations
float32 sign_distance        # m from there straight ahead to the sign; 0 if there is none
