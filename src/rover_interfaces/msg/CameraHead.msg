# Which way the camera on the mast looks. While its motor turns it, no picture has a sure pose: a
# picture may be used if the head is at rest and the picture is not older than header.stamp.
# Published when the head starts to move and when it has come to rest. Frame base_footprint.
std_msgs/Header header      # since when this holds
bool moving
string view                 # the view it holds or turns to, see rover_sensors/config/camera_head.yaml
float64 tilt                # rad, how far it looks down
geometry_msgs/Pose pose     # of camera_head_link, the part that turns
