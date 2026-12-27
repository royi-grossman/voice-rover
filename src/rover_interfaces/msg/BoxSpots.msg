# The boxes on the pick-up table and where they may be put. See BoxSpot.
BoxSpot[] boxes
float32 width       # m, size of the table top
float32 depth
float32 box_size    # m, edge of a box
float32 along_max   # m, a box may stand this far to either side of the middle
float32 inset_min   # m
float32 inset_max
string refused      # why the last wish was not followed, empty if it was
