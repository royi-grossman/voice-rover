uint8 UNKNOWN=0
uint8 GO_TO=1
uint8 EXPLORE=2
uint8 STOP=3
uint8 PAUSE=4
uint8 RESUME=5
uint8 REMEMBER=6
uint8 STATUS=7
uint8 LIST_PLACES=8
uint8 RETURN_HOME=9
uint8 PATROL=10       # visit places over and over; no place: all known areas
uint8 CHARGE=11
uint8 FOLLOW=12
uint8 WHERE=13        # where something is; `item` names it, the inventory answers
uint8 SCHEDULE=14    # `place`: the order; `item`: when, see rover_schedule
uint8 SWEEP=16      # `place`: where to sweep, see rover_sweep
uint8 DELIVER=20

std_msgs/Header header
string transcript
uint8 action
string place          # GO_TO, REMEMBER, PATROL; on UNKNOWN: the unknown name, or "area B or area D"
float32 confidence    # 0..1
string[] stops        # GO_TO, PATROL: every place in order when there are several, `place` first;
                      # on UNKNOWN: an order that mixes charging with others, such as area A, charge
string item           # DELIVER: which box; "all": one after the other, until the table stays empty;
                      # empty: the one the robot is holding. WHERE: the thing asked for;
                      # GO_TO: "best", the robot may choose the order of the stops (rover_order)
