uint8 IDLE=0
uint8 NAVIGATING=1
uint8 EXPLORING=2
uint8 PAUSED=3
uint8 SUCCEEDED=4
uint8 FAILED=5
uint8 DOCKING=6
uint8 CHARGING=7
uint8 UNDOCKING=8
uint8 HANDLING=20

std_msgs/Header header
uint8 state
string place
float32 distance_remaining
string detail
string[] remaining   # stops after `place`, in order; on a patrol the round goes on with the first
