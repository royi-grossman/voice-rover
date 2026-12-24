uint8 UNKNOWN=0
uint8 GO_TO=1
uint8 EXPLORE=2
uint8 STOP=3
uint8 PAUSE=4
uint8 RESUME=5
uint8 REMEMBER=6
uint8 STATUS=7
uint8 LIST_PLACES=8
uint8 RETURN_HOME=9

std_msgs/Header header
string transcript
uint8 action
string place          # set for GO_TO and REMEMBER
float32 confidence    # 0..1
