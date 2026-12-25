#!/bin/bash
# usage: run.sh LABEL...   before = CycloneDDS as on main, small = the same with a stock Ubuntu buffer, after = the image's settings
cd "$(dirname "$0")"
for label in "$@"; do
  (
    case $label in
      before|small) export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ;;&
      small) export CYCLONEDDS_URI=file://$PWD/small.xml ;;
    esac
    timeout 520 python3 probe.py $label
  )
done
