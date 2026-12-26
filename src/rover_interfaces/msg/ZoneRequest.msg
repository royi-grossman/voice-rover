# From the operator to rover_zones. The answer is a new ZoneArray, or a sentence on voice/say.
uint8 ADD=0
uint8 CLEAR=1   # removes all zones; `zone` is not used
uint8 op
Zone zone       # its corners in any order
