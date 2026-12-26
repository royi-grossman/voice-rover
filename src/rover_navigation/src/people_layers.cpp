#include "rover_navigation/people_layers.hpp"

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(rover_navigation::PeopleLayer, nav2_costmap_2d::Layer)
PLUGINLIB_EXPORT_CLASS(rover_navigation::PeopleVoxelLayer, nav2_costmap_2d::Layer)
