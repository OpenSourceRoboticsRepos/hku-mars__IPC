# IPC (RAL 2024, hku-mars) - Integrated Planning and Control for quadrotors, CPU-only replication image.
#
# Build:
#   docker build --progress=plain -t osrr/hku-mars__ipc:demo .
# Run the headless demo (sudden-obstacle benchmark sweep + forest navigation in MARSIM-style simulator):
#   docker run --rm --cpus=3 --name osrr_ipc -e ROS_DOMAIN_ID=311 osrr/hku-mars__ipc:demo
#   (optional: -v $PWD/out:/out to keep CSV logs; env DEMO=avoid|forest|all, TRIGGER_DISTS="1.0 2.0 3.0")
# The ROS master listens on port 11300+ROS_DOMAIN_ID (11611 by default).
# No GPU needed: the LiDAR simulator (local_sensing) is built with ENABLE_CUDA=false (upstream default).
FROM ros:noetic-perception-focal

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake git wget ca-certificates \
      ros-noetic-mavros-msgs ros-noetic-mavros ros-noetic-rosfmt ros-noetic-nodelet ros-noetic-tf \
      ros-noetic-eigen-conversions ros-noetic-cmake-modules ros-noetic-laser-geometry \
      libeigen3-dev libpcl-dev libopencv-dev libarmadillo-dev libdw-dev libtbb-dev libboost-all-dev \
      python3-numpy python3-scipy python3-pandas \
    && rm -rf /var/lib/apt/lists/*

# OSQP < 0.6.3 (README requirement) and OSQP-Eigen v0.7.0 (first release with OsqpEigen::Status; solve() still returns bool)
RUN git clone --depth 1 --branch v0.6.2 --recursive https://github.com/osqp/osqp /opt/osqp \
 && cmake -S /opt/osqp -B /opt/osqp/build -DCMAKE_BUILD_TYPE=Release \
 && make -C /opt/osqp/build -j3 install \
 && git clone --depth 1 --branch v0.7.0 https://github.com/robotology/osqp-eigen /opt/osqp-eigen \
 && cmake -S /opt/osqp-eigen -B /opt/osqp-eigen/build -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
 && make -C /opt/osqp-eigen/build -j3 install && ldconfig

# backward.hpp debug helper (pinned release)
RUN wget -q -O /usr/include/backward.hpp https://raw.githubusercontent.com/bombela/backward-cpp/v1.6/backward.hpp

WORKDIR /ws
COPY IPC /ws/src/IPC/IPC
COPY mars_uav_sim /ws/src/IPC/mars_uav_sim
# rviz_plugins only provides RViz panels (not needed headless)
RUN touch /ws/src/IPC/mars_uav_sim/rviz_plugins/CATKIN_IGNORE \
 && . /opt/ros/noetic/setup.sh \
 && catkin_make -j3 -DCMAKE_BUILD_TYPE=Release

# headless demo package (launch files without RViz, monitors) - built incrementally on top
COPY docker/ipc_demo /ws/src/ipc_demo
RUN . /opt/ros/noetic/setup.sh && catkin_make -j3 -DCMAKE_BUILD_TYPE=Release
COPY docker/run_demo.bash /run_demo.bash
RUN chmod +x /run_demo.bash /ws/src/ipc_demo/scripts/*.py
CMD ["/run_demo.bash"]
