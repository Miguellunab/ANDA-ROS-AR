FROM docker.io/library/ros:jazzy-ros-base

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        python3-opencv \
        python3-pip \
        python3-psutil \
        ros-jazzy-camera-calibration \
        ros-jazzy-cv-bridge \
        ros-jazzy-rqt-image-view \
        ros-jazzy-v4l2-camera \
        v4l-utils \
    && rm -rf /var/lib/apt/lists/* \
    && pip3 install --no-cache-dir --break-system-packages --upgrade-strategy only-if-needed \
        onnxruntime==1.32.0 \
    && bash -ec "source /opt/ros/jazzy/setup.bash && python3 -c \"import numpy, cv2, cv_bridge, onnxruntime, psutil; assert numpy.__version__.startswith('1.26.'), f'Unexpected numpy {numpy.__version__}'\""

ENV ROS_DOMAIN_ID=43
ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ENV ROS_HOME=/tmp/anda-ros
WORKDIR /workspace
