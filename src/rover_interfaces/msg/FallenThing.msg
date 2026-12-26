# Something found on floor that was seen empty before (rover_lookout).
std_msgs/Header header              # stamp of the camera image; frame of the pose: map
uint32 id                           # counts up while the node runs
geometry_msgs/Pose pose             # where it stands; no orientation is estimated
string place                        # nearest known place, empty if none is known
float32 distance                    # to that place, m
sensor_msgs/CompressedImage photo   # the camera image with the thing boxed; empty if there was none
