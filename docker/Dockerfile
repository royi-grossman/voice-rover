# Development and simulation image: ROS 2 Jazzy + Gazebo Harmonic.
FROM ros:jazzy-ros-base-noble

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-ros-gz \
        ros-jazzy-slam-toolbox \
        ros-jazzy-navigation2 \
        ros-jazzy-nav2-bringup \
        ros-jazzy-nav2-smac-planner \
        ros-jazzy-nav2-theta-star-planner \
        ros-jazzy-nav2-mppi-controller \
        ros-jazzy-nav2-collision-monitor \
        ros-jazzy-nav2-velocity-smoother \
        ros-jazzy-opennav-docking \
        ros-jazzy-robot-localization \
        ros-jazzy-robot-state-publisher \
        ros-jazzy-apriltag-ros \
        ros-jazzy-cv-bridge \
        ros-jazzy-rosbridge-suite \
        ros-jazzy-xacro \
        ros-jazzy-image-transport-plugins \
        ros-jazzy-rosbag2-storage-mcap \
        ros-jazzy-tf2-tools \
        ros-jazzy-rviz2 \
        ros-jazzy-octomap-server \
        ros-jazzy-diagnostic-aggregator \
        ros-jazzy-topic-tools \
        ros-jazzy-gz-ros2-control \
        ros-jazzy-controller-manager \
        ros-jazzy-joint-state-broadcaster \
        ros-jazzy-joint-trajectory-controller \
        ros-jazzy-moveit-ros-move-group \
        ros-jazzy-moveit-planners-ompl \
        ros-jazzy-moveit-kinematics \
        ros-jazzy-moveit-simple-controller-manager \
        libgl1-mesa-dri libglx-mesa0 libegl1 libegl-mesa0 mesa-utils \
        xvfb xauth ffmpeg \
        python3-numpy python3-opencv python3-pil python3-yaml \
        python3-pytest python3-pip \
    && rm -rf /var/lib/apt/lists/*

RUN pip3 install --no-cache-dir --break-system-packages ruff==0.8.4

# Python requirements of the voice stack, late so that editing them does not rebuild the layers
# above. The globs make the file optional.
COPY compose.yaml src/rover_voic[e]/requirements.tx[t] /tmp/req/
RUN if [ -f /tmp/req/requirements.txt ]; then \
        pip3 install --no-cache-dir --break-system-packages -r /tmp/req/requirements.txt; \
    fi && rm -rf /tmp/req

# Speech models are fetched at build time: nothing is downloaded when the robot runs.
# GERMAN=true adds the German recogniser and voice (about 730 MB).
ARG GERMAN=false
COPY compose.yaml src/rover_voic[e]/scripts/download_model[s].py /tmp/models/
RUN if [ -f /tmp/models/download_models.py ]; then \
        python3 /tmp/models/download_models.py $([ "$GERMAN" = true ] && echo --german); \
    fi && rm -rf /tmp/models

# The network that finds people, the same way.
COPY compose.yaml src/rover_peopl[e]/scripts/download_mode[l].py /tmp/models/
RUN if [ -f /tmp/models/download_model.py ]; then \
        python3 /tmp/models/download_model.py; \
    fi && rm -rf /tmp/models

COPY docker/entrypoint.sh /usr/local/bin/entrypoint.sh
RUN chmod +x /usr/local/bin/entrypoint.sh \
    && echo 'source /opt/ros/jazzy/setup.bash; [ -f /colcon/install/setup.bash ] && source /colcon/install/setup.bash' >> /etc/bash.bashrc

# Fast DDS over shared memory only: see the file. SYSTEM_DEFAULT leaves the transports to that file;
# LOCALHOST would add Fast DDS's own, among them UDP.
COPY docker/fastdds.xml /etc/rover/fastdds.xml
ENV RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    FASTRTPS_DEFAULT_PROFILES_FILE=/etc/rover/fastdds.xml \
    ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT \
    COLCON_LOG_PATH=/colcon/log

WORKDIR /ws
ENTRYPOINT ["/usr/local/bin/entrypoint.sh"]
CMD ["bash"]
