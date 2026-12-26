# Labelled goods the camera has read more than once (rover_inventory).
string name
geometry_msgs/Point position      # on the map, m, weighted mean of the sightings; z is not used
string where                      # for people: "2 metres from area B", empty if no place is known
builtin_interfaces/Time seen      # last sighting, time of day and not of the simulation
uint32 sightings
