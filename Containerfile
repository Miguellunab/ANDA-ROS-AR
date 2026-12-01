FROM docker.io/library/ros:jazzy-ros-base@sha256:5147d3ae250ce754afd399f6bfec15b33dd4e473ca357e30432a3182031bfad6

COPY requirements-container.txt /tmp/requirements-container.txt
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        python3-numpy \
        python3-opencv \
        python3-pip \
        python3-psutil \
        ros-jazzy-camera-calibration \
        ros-jazzy-cv-bridge \
        ros-jazzy-rqt-image-view \
        ros-jazzy-v4l2-camera \
        v4l-utils \
    && rm -rf /var/lib/apt/lists/* \
    && pip3 install --no-cache-dir --break-system-packages --only-binary=:all: \
        --no-deps --require-hashes -r /tmp/requirements-container.txt \
    && pip3 check \
    && bash -ec "source /opt/ros/jazzy/setup.bash && python3 -c \"import numpy, cv2, cv_bridge, onnxruntime, psutil; assert numpy.__version__ == '1.26.4', numpy.__version__; assert 'CPUExecutionProvider' in onnxruntime.get_available_providers(); cv_bridge.CvBridge().cv2_to_imgmsg(numpy.zeros((2, 2, 3), dtype=numpy.uint8), 'rgb8')\""

ENV ROS_DOMAIN_ID=43
ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ENV ROS_HOME=/tmp/anda-ros
WORKDIR /workspace
