# Where a box stands on the pick-up table, as somebody beside the table would say it.
# For the simulator and the people who watch, never for the robot: it has to look.
string item
bool on_table       # false: on the floor or in the robot's hand, the rest means nothing
float32 along       # m from the middle of the table, to the right of somebody who faces it
float32 inset       # m from the front edge of the table to the middle of the box
float32 turn        # rad, counter-clockwise from above, 0: square to the table
