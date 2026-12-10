# PUTN (IROS 2022) - Plane-fitting based Uneven Terrain Navigation, ROS 1 Melodic + Gazebo 9.
#
# Build:
#   docker build --progress=plain -t osrr/jianzhuozhuthu__putn:demo .
#
# Headless closed-loop demo (default CMD): gzserver with the "map1" uneven-terrain world,
# Scout 2.0 robot with a simulated HDL-32 lidar, A-LOAM mapping, PF-RRT* global planner,
# GPR traversability module, NMPC local planner and the upstream keyboard controller (driven
# through a pseudo-terminal). A goal is sent, auto mode is switched on, and the run ends with
# "[demo] RESULT: PASS|FAIL" depending on whether the robot reaches the goal.
#   docker run --rm --name osrr_putn -e ROS_MASTER_URI=http://localhost:11359 \
#       osrr/jianzhuozhuthu__putn:demo
#   # options (env): SCENE=map1|map2  GOAL_X / GOAL_Y  TIMEOUT (s, default 300)
#
# Interactive upstream launch (needs X11 for rviz/gzclient and gnome-terminal):
#   docker run --rm -it --name osrr_putn -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
#       osrr/jianzhuozhuthu__putn:demo roslaunch putn_launch simulation.launch
FROM osrf/ros:melodic-desktop-full-bionic

ENV DEBIAN_FRONTEND=noninteractive \
    MPLBACKEND=Agg

RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-melodic-ompl ros-melodic-rviz-visual-tools \
        ros-melodic-robot-state-publisher ros-melodic-joint-state-controller \
        ros-melodic-controller-manager ros-melodic-velocity-controllers \
        ros-melodic-effort-controllers ros-melodic-gazebo-ros-control \
        ros-melodic-velodyne-description ros-melodic-velodyne-gazebo-plugins \
        ros-melodic-velodyne-simulator ros-melodic-lms1xx \
        libceres-dev libgoogle-glog-dev python-pip python-matplotlib python-numpy \
        git \
    && rm -rf /var/lib/apt/lists/*

# casadi: last release with Python 2.7 wheels
RUN pip install --no-cache-dir casadi==3.5.5

# A-LOAM (lidar SLAM used by PUTN), pinned
RUN mkdir -p /putn_ws/src && cd /putn_ws/src \
    && git clone https://github.com/HKUST-Aerial-Robotics/A-LOAM.git \
    && cd A-LOAM && git checkout e51f88c12b483ce42dfa219783712c7234dc8c08

COPY . /putn_ws/src/putn
RUN chmod +x /putn_ws/src/putn/src/putn/putn_mpc/scripts/*.py /putn_ws/src/putn/docker/demo/*.py \
             /putn_ws/src/putn/docker/demo/*.sh \
    && rm -rf /putn_ws/src/putn/docker/Dockerfile* \
    && . /opt/ros/melodic/setup.sh && cd /putn_ws \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j"$(nproc)"

RUN echo "source /putn_ws/devel/setup.bash" >> /root/.bashrc
WORKDIR /putn_ws
COPY docker/demo/entrypoint.sh /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["/putn_ws/src/putn/docker/demo/run_demo.sh"]
