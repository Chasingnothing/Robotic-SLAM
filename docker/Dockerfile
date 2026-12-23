FROM osrf/ros:noetic-desktop-full

ARG HTTP_PROXY
ARG HTTPS_PROXY
ARG ALL_PROXY
ENV DEBIAN_FRONTEND=noninteractive

# Refresh ROS apt GPG key in case the base image key expired
RUN apt-get update --allow-insecure-repositories || true
RUN apt-get install -y --allow-unauthenticated curl gnupg2 lsb-release ca-certificates && \
    curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key | apt-key add - && \
    apt-get update && apt-get install -y --no-install-recommends \
    git cmake build-essential wget vim tmux \
    python3-pip python3-catkin-tools python3-tk \
    libeigen3-dev libpcl-dev libgoogle-glog-dev \
    ros-noetic-pcl-ros ros-noetic-eigen-conversions ros-noetic-tf2-eigen \
    ros-noetic-velodyne-simulator ros-noetic-velodyne-gazebo-plugins \
    ros-noetic-gazebo-ros-pkgs ros-noetic-gazebo-ros-control \
    ros-noetic-robot-state-publisher ros-noetic-teleop-twist-keyboard \
    xvfb mesa-utils && \
    rm -rf /var/lib/apt/lists/*

# Build and install Livox-SDK
RUN git clone --depth 1 https://github.com/Livox-SDK/Livox-SDK.git /tmp/Livox-SDK && \
    cd /tmp/Livox-SDK/build && \
    cmake .. && make -j$(nproc) && make install && \
    rm -rf /tmp/Livox-SDK

# Python tools for dataset download, evaluation (evo), and plotting
RUN pip3 install --no-cache-dir --upgrade pip && \
    pip3 install --no-cache-dir --ignore-installed "numpy>=1.21,<1.25" "matplotlib>=3.6,<3.8" && \
    pip3 install --no-cache-dir evo scipy gdown pyyaml

RUN echo 'source /opt/ros/noetic/setup.bash' >> /root/.bashrc && \
    echo 'if [ -f /workspace/catkin_ws/devel/setup.bash ]; then source /workspace/catkin_ws/devel/setup.bash; fi' >> /root/.bashrc

WORKDIR /workspace
