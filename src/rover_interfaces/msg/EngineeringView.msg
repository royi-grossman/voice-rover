# What the robot considers right now and how fresh its inputs are, for people to watch.
# Published five times a second, and only while somebody listens.
std_msgs/Header header        # frame of the points below, time of the candidates
uint16 points                 # of each candidate
float32[] candidates          # x, y of every point, one motion the controller considers after another
float32[] chosen              # x, y of the motion it has settled on
float32 wanted_speed          # m/s, what the controller asks for
float32 wanted_turn           # rad/s
float32 sent_speed            # m/s, what is left after the smoother and the collision monitor
float32 sent_turn             # rad/s
string[] streams              # inputs, by name
float32[] rates               # Hz of simulated time, over the last seconds
float32[] ages                # s of simulated time since the newest one was taken; -1: none yet
float32 real_time_factor
float64[12] projection        # 3x4, by rows: from a point in base_footprint to a pixel of the camera
