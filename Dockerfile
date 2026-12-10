# MAP-Controller (ICRA 2023) -- MAP vs Pure Pursuit in the bundled F1TENTH ROS 1 simulator, headless.
#
# Build:   docker build -t osrr/eth-pbl__map-controller:demo .
#
# Default run: headless benchmark. For each speed scale (SCALES, default "0.6 0.8 1.0 1.2")
# and each controller (MAP with the SIM_linear lookup table, Pure Pursuit) the simulator,
# map_server, waypoint bag and controller are launched without RViz; docker/demo/lap_evaluator.py
# records LAPS laps (default 3) of lap time / RMS / mean / max lateral error, then a summary table
# and "[demo] RESULT: PASS|FAIL" are printed.
#          docker run --rm --cpus=3 -e ROS_DOMAIN_ID=272 osrr/eth-pbl__map-controller:demo
#          docker run --rm --cpus=3 -e MAP_NAME=berlin -e SCALES="0.8 1.0" -e LAPS=2 \
#              osrr/eth-pbl__map-controller:demo
#
# Upstream launch files (with RViz, needs X11):
#          docker run --rm -it -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
#              osrr/eth-pbl__map-controller:demo roslaunch map_controller sim_MAP.launch
#          ... roslaunch map_controller sim_PP.launch rviz:=False
#
# The ROS master runs on ROS_MASTER_PORT (default 11572) to avoid clashes on shared hosts.

FROM ros:noetic

ENV DEBIAN_FRONTEND=noninteractive PYTHONUNBUFFERED=1

RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-catkin-tools python3-scipy python3-numpy libeigen3-dev \
        ros-noetic-tf2-geometry-msgs ros-noetic-ackermann-msgs ros-noetic-map-server \
        ros-noetic-joy ros-noetic-interactive-markers ros-noetic-robot-state-publisher \
        ros-noetic-xacro ros-noetic-tf ros-noetic-rosbag ros-noetic-cv-bridge \
        ros-noetic-image-transport ros-noetic-visualization-msgs ros-noetic-nav-msgs \
    && rm -rf /var/lib/apt/lists/*

COPY . /catkin_ws/src/MAP-Controller
WORKDIR /catkin_ws
RUN . /opt/ros/noetic/setup.sh \
    && catkin config --extend /opt/ros/noetic -DCMAKE_BUILD_TYPE=Release \
    && catkin build -j3 --no-status \
    && mkdir -p /catkin_ws/src/MAP-Controller/F110_ROS_Simulator/logs

ENV ROS_MASTER_PORT=11572 ROS_DOMAIN_ID=272
ENTRYPOINT ["/catkin_ws/src/MAP-Controller/docker/entrypoint.sh"]
CMD ["/catkin_ws/src/MAP-Controller/docker/demo/run_demo.bash"]
