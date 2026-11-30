FROM docker.io/library/ros:jazzy-ros-base

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        python3-opencv \
        ros-jazzy-camera-calibration \
        ros-jazzy-cv-bridge \
        ros-jazzy-rqt-image-view \
        ros-jazzy-v4l2-camera \
        v4l-utils \
    && rm -rf /var/lib/apt/lists/*

ENV ROS_DOMAIN_ID=43
ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ENV ROS_HOME=/tmp/anda-ros
WORKDIR /workspace
