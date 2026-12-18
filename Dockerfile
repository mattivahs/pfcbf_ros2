# pfcbf_ros2 -- risk-aware (CVaR) control barrier function filter for robots with
# particle-filter (non-Gaussian) beliefs, ROS 2 Humble, CPU only.
#
# Build:   docker build -t pfcbf .
#
# Run the headless closed-loop demo (default CMD): a small Python simulator publishes a
# non-Gaussian (bimodal) particle cloud and a goal-seeking reference velocity that drives
# straight through a circular avoid region; pfcbf_node filters /cmd_vel_ref into /cmd_vel.
# The demo checks that the robot stays outside the region and still gets past it, and
# compares with the unfiltered reference. It ends with "[demo] RESULT: PASS|FAIL".
#          docker run --rm -e ROS_DOMAIN_ID=42 pfcbf
#
# Tuning (environment variables read by docker/run_demo.sh / docker/pfcbf_demo_sim.py):
#          DEMO_DURATION (s, default 30), DEMO_OUT (output dir, default: a tempfile dir)
#
# Run the node on its own (e.g. next to the TurtleBot3 + Nav2 example from the README):
#          docker run --rm -it --net=host pfcbf bash -c 'source /ros2_ws/install/setup.bash && ros2 run pfcbf pfcbf_node'

ARG ROS_DISTRO=humble
FROM ros:${ROS_DISTRO}-ros-base

ARG OSQP_VERSION=v0.6.3
ARG OSQP_EIGEN_VERSION=v0.8.1
ENV DEBIAN_FRONTEND=noninteractive \
    MAKEFLAGS=-j3

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git libeigen3-dev \
        ros-${ROS_DISTRO}-nav2-msgs ros-${ROS_DISTRO}-tf2-geometry-msgs \
        ros-${ROS_DISTRO}-visualization-msgs ros-${ROS_DISTRO}-std-srvs \
    && rm -rf /var/lib/apt/lists/*

# OSQP 0.6.x + osqp-eigen (the README's OsqpEigen dependency), installed to /usr/local.
# CMakeLists.txt hard-codes OsqpEigen_DIR=/home/matti/...; CMake ignores a *_DIR that has
# no config file and falls back to the normal search, which finds /usr/local.
RUN git clone --depth 1 --recursive -b ${OSQP_VERSION} https://github.com/osqp/osqp.git /tmp/osqp \
    && cmake -S /tmp/osqp -B /tmp/osqp/build -DCMAKE_BUILD_TYPE=Release \
    && cmake --build /tmp/osqp/build -j3 --target install \
    && git clone --depth 1 -b ${OSQP_EIGEN_VERSION} https://github.com/robotology/osqp-eigen.git /tmp/osqp-eigen \
    && cmake -S /tmp/osqp-eigen -B /tmp/osqp-eigen/build -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    && cmake --build /tmp/osqp-eigen/build -j3 --target install \
    && rm -rf /tmp/osqp /tmp/osqp-eigen && ldconfig

COPY . /ros2_ws/src/pfcbf_ros2
WORKDIR /ros2_ws
RUN source /opt/ros/${ROS_DISTRO}/setup.bash \
    && colcon build --parallel-workers 3 --cmake-args -DCMAKE_BUILD_TYPE=Release \
       --event-handlers console_direct+ \
    && rm -rf build log \
    && chmod +x /ros2_ws/src/pfcbf_ros2/docker/run_demo.sh

RUN useradd -m -s /bin/bash demo
USER demo
CMD ["/ros2_ws/src/pfcbf_ros2/docker/run_demo.sh"]
