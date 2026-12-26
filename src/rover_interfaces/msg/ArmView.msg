# What the arm is about to do, for people to watch. All of it is what the robot itself measures,
# sees or plans. Points are in base_footprint, metres. Published only while somebody listens.
std_msgs/Header header
string stage                    # "looking", "approaching", "gripping", ...; empty between tasks
string item                     # the box it is about
geometry_msgs/Point[] joints    # shoulder, elbow, wrist, and the point between the finger pads
geometry_msgs/Point[] path      # the way the hand is about to take or has just taken
geometry_msgs/Point[] target    # middle of the box to pick, or where it is to stand; none or one
float32 gap                     # m between the finger pads
float32 box_width               # m; fingers stopped at about this gap are holding a box
float32 box_height              # m
string[] box_names              # the boxes it has recognised by their tape in this task, and
geometry_msgs/Pose[] boxes      # where their middles were when it last looked
float64[12] projection          # 3x4, by rows: from a point to a pixel of the camera's image
uint16[] tag_ids                # the signs the arm knows, and what they are on
string[] tag_names
