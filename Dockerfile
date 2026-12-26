# Agile and Safe Trajectory Planning for Quadruped Navigation with Motion Anisotropy Awareness (IROS 2024)
# Planner only (ROS 1 Noetic, CPU, no display). Corridor of the paper's Table I with the authors' fake_robot node.
#
#   docker build -t agile_navigation:demo .
#   docker run --rm agile_navigation:demo          one run through the corridor (3 to 15 min)
#
# Options (-e): RUNS=1  VREF=1.5  WREF=1.0  START="17.73 0.06 -90"  GOAL="-17.61 0.10 173" (x y yaw_deg)
#   SIM_RATE=0.3 (simulated time over real time)  PLANNER=corridor_swift_planner.launch (settings of December 2023)
#   OUT_DIR=/out (writable by uid 1000)
# The Gazebo simulation with the authors' legged_control fork, the paper's experiment, is in docker/Dockerfile.gazebo.
FROM ros:noetic-ros-base-focal AS planner
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive
# The base image points at snapshots.ros.org, which no longer answers: use packages.ros.org and its current key.
RUN rm -f /etc/apt/sources.list.d/ros1* \
 && curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key | gpg --dearmor -o /usr/share/keyrings/ros.gpg \
 && echo "deb [signed-by=/usr/share/keyrings/ros.gpg] http://packages.ros.org/ros/ubuntu focal main" > /etc/apt/sources.list.d/ros.list \
 && apt-get update && apt-get install -y -o Acquire::Retries=5 --no-install-recommends \
      build-essential cmake git python3-catkin-tools python3-dev python3-matplotlib python3-numpy python3-opencv \
      libeigen3-dev libopencv-dev libpcl-dev libgtest-dev \
      ros-noetic-angles ros-noetic-cv-bridge ros-noetic-nav-msgs ros-noetic-pcl-conversions ros-noetic-tf \
      ros-noetic-visualization-msgs \
 && rm -rf /var/lib/apt/lists/*

# Versions of the README; osqp-eigen has none there, 0.8.0 is the release of that time for OSQP 0.6.
ARG JOBS=2
RUN git clone -q --recursive -b v0.6.3 https://github.com/osqp/osqp.git /tmp/osqp \
 && cmake -S /tmp/osqp -B /tmp/osqp/build -DCMAKE_BUILD_TYPE=Release && cmake --build /tmp/osqp/build -j${JOBS} --target install \
 && git clone -q -b v0.8.0 https://github.com/robotology/osqp-eigen.git /tmp/osqp-eigen \
 && cmake -S /tmp/osqp-eigen -B /tmp/osqp-eigen/build -DCMAKE_BUILD_TYPE=Release && cmake --build /tmp/osqp-eigen/build -j${JOBS} --target install \
 && git clone -q -b v2.7.1 https://github.com/stevengj/nlopt.git /tmp/nlopt \
 && cmake -S /tmp/nlopt -B /tmp/nlopt/build -DCMAKE_BUILD_TYPE=Release -DNLOPT_PYTHON=OFF -DNLOPT_OCTAVE=OFF -DNLOPT_MATLAB=OFF -DNLOPT_GUILE=OFF -DNLOPT_SWIG=OFF \
 && cmake --build /tmp/nlopt/build -j${JOBS} --target install \
 && ldconfig && rm -rf /tmp/osqp /tmp/osqp-eigen /tmp/nlopt
# matplotlibcpp.h is included by two test programs and is not mentioned in the README.
ADD --chmod=644 https://raw.githubusercontent.com/lava/matplotlib-cpp/ef0383f1315d32e0156335e10b82e90b334f6d9f/matplotlibcpp.h /usr/local/include/matplotlibcpp.h

WORKDIR /ws
COPY fast_navigation /ws/src/agile_navigation/fast_navigation
COPY grid_path_searcher /ws/src/agile_navigation/grid_path_searcher
COPY lazykinoprm /ws/src/agile_navigation/lazykinoprm
COPY nontrajopt /ws/src/agile_navigation/nontrajopt
# The corridor launch file of December 2023 is on the branches `master` and `develop`, not on `release` (only for PLANNER=).
ADD --chmod=644 https://raw.githubusercontent.com/ZWT006/agile_navigation/0f07bfc3786f04625ac199fa4d435c7fc11ae5fa/fast_navigation/launch/corridor_swift_planner.launch /ws/src/agile_navigation/fast_navigation/launch/corridor_swift_planner.launch
RUN mkdir -p src/agile_navigation/fast_navigation/datas \
 && source /opt/ros/noetic/setup.bash && catkin init && catkin config --extend /opt/ros/noetic \
 && NPY=$(python3 -c "import numpy; print(numpy.get_include())") \
 && CPLUS_INCLUDE_PATH=$NPY catkin build -j${JOBS} -p1 --no-status fast_navigation grid_path_searcher
RUN useradd -m -u 1000 demo && mkdir -p /out && chown -R demo /out /ws/src/agile_navigation/fast_navigation/datas
ENV OUT_DIR=/out ROSCONSOLE_STDOUT_LINE_BUFFERED=1

FROM planner
COPY docker /ws/src/agile_navigation/docker
USER demo
CMD ["bash", "/ws/src/agile_navigation/docker/run_demo.sh"]
