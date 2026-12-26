# What the robot saw when it arrived at a place, compared with its last visit (rover_nightwatch).
string place
uint32 visit                        # 1 is the first
builtin_interfaces/Time taken       # time of day and not of the simulation
bool compared                       # false on a first visit, or if the robot stood too differently
geometry_msgs/Point[] appeared      # on the map, m; z is not used
geometry_msgs/Point[] gone
sensor_msgs/CompressedImage photo   # as it is; if compared, beside the last one with the changes boxed
