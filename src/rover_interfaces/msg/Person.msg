# One tracked person, in the frame of the PersonArray's header. vision_msgs has no velocity.
uint32 id                                # from 1, stays with the person while tracked, never reused
geometry_msgs/PoseWithCovariance pose    # where they stand on the floor; yaw is where they walk to
geometry_msgs/TwistWithCovariance twist  # linear x and y, along the axes of the header's frame
float32 confidence                       # 0..1, of the last detection
float32 unseen                           # s since the camera last saw them: a prediction if above 0
