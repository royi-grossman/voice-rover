set +x
env | grep -E "RMW|RTPS|ROS_AUTO"
cd /ws; rm -rf /colcon/*
colcon build --base-paths src --build-base /colcon/build --install-base /colcon/install --symlink-install 2>&1 | tail -2
source /colcon/install/setup.bash
bash probe/run.sh after
ls /dev/shm | wc -l; du -sm /dev/shm
ros2 run rover_benchmark nav_check --goals 1 --out out/nav_check | tail -5
ls /dev/shm | wc -l; du -sm /dev/shm
RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file:///ws/probe/small.xml ros2 run rover_benchmark nav_check --goals 1 --out out/nav_check_blind | tail -5
