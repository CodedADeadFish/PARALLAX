FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
       ros-jazzy-rplidar-ros \
       ros-jazzy-slam-toolbox \
       ros-jazzy-rosbridge-suite \
       ros-jazzy-foxglove-bridge \
       ros-jazzy-rosbag2-py \
       ros-jazzy-rosbag2-storage-mcap \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace
