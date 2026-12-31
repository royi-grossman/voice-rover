# What a robot that explores tells the others (rover_explore). Positions are on the header's map.
std_msgs/Header header
string robot
bool exploring
geometry_msgs/Point position
geometry_msgs/Point[] goal       # where it is driving; empty if nowhere
geometry_msgs/Point[] given_up   # goals that are done or that it could not get to
geometry_msgs/Point[] read       # walls its camera has read; z is the side, 0 to 3: +x, -x, +y, -y
