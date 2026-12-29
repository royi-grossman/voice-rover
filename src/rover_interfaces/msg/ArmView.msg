# What the arm is about to do, for people to watch. All of it is what the robot itself measures,
# sees or plans. Points are in base_footprint, metres. Published only while somebody listens.
std_msgs/Header header
string stage                    # "looking", "approaching", "gripping", ...; empty between tasks
string item                     # the box it is about
geometry_msgs/Point[] joints    # shoulder, elbow, wrist, and the middle of the suction cups
geometry_msgs/Point[] path      # the way the hand is about to take or has just taken
geometry_msgs/Point[] target    # middle of the box to pick, or where it is to stand; none or one
float32 vacuum                  # kPa in the suction cups, below the air around
float32 vacuum_held             # kPa; above this a box is on the cups
float32 box_width               # m
float32 box_height              # m
string[] box_names              # the boxes it has recognised by their tape in this task, and
geometry_msgs/Pose[] boxes      # where their middles were when it last looked
float64[12] projection          # 3x4, by rows: from a point to a pixel of the camera's image
uint16[] tag_ids                # the signs the arm knows, and what they are on
string[] tag_names
