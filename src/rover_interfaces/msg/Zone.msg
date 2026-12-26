# A rectangle on the map, along the axes of the map frame, that the operator has drawn (rover_zones).
uint8 KEEPOUT=0   # the robot plans around it
uint8 SLOW=1      # the robot drives slowly in it
uint8 kind
geometry_msgs/Point min   # corners, m; z is not used
geometry_msgs/Point max
