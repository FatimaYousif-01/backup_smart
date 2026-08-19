FROM ros:humble-ros-base

ENV DEBIAN_FRONTEND=noninteractive

# System tools
RUN apt-get update && apt-get install -y \
    build-essential \
    cmake \
    git \
    wget \
    curl \
    software-properties-common \
    gnupg \
    ca-certificates \
    lsb-release \
    tmux \
    tmuxinator \ 
    && rm -rf /var/lib/apt/lists/*


# ROS 2 packages
RUN apt-get update && apt-get install -y \
    ros-humble-vision-msgs \
    ros-humble-robot-localization \
    ros-humble-cv-bridge \
    ros-humble-image-geometry \
    ros-humble-pcl-conversions \
    ros-humble-pcl-ros \
    ros-humble-rviz-common \
    ros-humble-image-transport \
    ros-humble-pcl-msgs \
    ros-humble-tf2 \
    ros-humble-tf2-ros \
    ros-humble-geographic-msgs \
    ros-humble-rviz2 \
    ros-humble-rviz-common \
    ros-humble-rviz-rendering \
    ros-humble-rviz-default-plugins \
    && rm -rf /var/lib/apt/lists/*

# GeographicLib 
RUN mkdir -p /tmp/build_geographiclib && \
    cd /tmp/build_geographiclib && \
    git clone https://github.com/geographiclib/geographiclib.git && \
    cd geographiclib && \
    mkdir build && cd build && \
    cmake .. && \
    make -j$(nproc) && \
    make install && \
    ldconfig && \
    rm -rf /tmp/build_geographiclib

# Micro-XRCE-DDS-Agent
RUN git clone https://github.com/eProsima/Micro-XRCE-DDS-Agent.git \
    && cd Micro-XRCE-DDS-Agent \
    && mkdir build \
    && cd build \
    && cmake .. \
    && make -j$(nproc) \
    && make install \
    && ldconfig

# install zenoh bridge
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y \
    curl gnupg ca-certificates lsb-release \
    llvm-dev libclang-dev \
    && rm -rf /var/lib/apt/lists/*
# prevent service startup in Docker
RUN echo '#!/bin/sh\nexit 101' > /usr/sbin/policy-rc.d && chmod +x /usr/sbin/policy-rc.d
# Zenoh repo
RUN mkdir -p /etc/apt/keyrings && \
    curl -fsSL https://download.eclipse.org/zenoh/debian-repo/zenoh-public-key \
    | gpg --dearmor -o /etc/apt/keyrings/zenoh.gpg
RUN echo "deb [signed-by=/etc/apt/keyrings/zenoh.gpg] https://download.eclipse.org/zenoh/debian-repo/ /" \
    > /etc/apt/sources.list.d/zenoh.list
RUN apt-get update
RUN apt-get install -y zenoh-bridge-ros2dds || true
RUN echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc

# shell
SHELL ["/bin/bash", "-c"]

WORKDIR /workspace
