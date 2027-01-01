# Tondo v3 — Microsoft Kinect v1 (Xbox NUI) image.
#
# tondo-base already contains the complete colcon workspace, including Kinect.
# This layer adds only libfreenect/PortAudio and inherits that workspace.
#
# Build context is the REPOSITORY ROOT:
#   docker build -f docker/kinect/Dockerfile -t tondo-kinect:jazzy .
ARG TONDO_IMAGE_TAG=jazzy
FROM tondo-base:${TONDO_IMAGE_TAG}

SHELL ["/bin/bash", "-c"]

ARG USER_UID=1000
ARG USER_GID=1000

USER root

# libfreenect-dev pulls the headers + libfreenect_sync used by the ctypes
# bindings; libportaudio2 backs sounddevice. python3-sounddevice is not in the
# Ubuntu 24.04 archive, so fall back to pip (PEP 668 needs --break-system-packages).
RUN apt-get update \
    && (apt-get install -y --no-install-recommends \
            libfreenect-dev \
            libusb-1.0-0 \
            libportaudio2 \
            alsa-utils \
            python3-numpy \
            python3-sounddevice \
        || apt-get install -y --no-install-recommends \
            libfreenect-dev \
            libusb-1.0-0 \
            libportaudio2 \
            alsa-utils \
            python3-numpy) \
    && rm -rf /var/lib/apt/lists/* \
    && (python3 -c "import sounddevice" 2>/dev/null \
        || pip3 install --no-cache-dir --break-system-packages sounddevice) \
    && python3 -c "import numpy, sounddevice"

RUN . /opt/ros/jazzy/setup.bash \
    && . /ros2_ws/install/setup.bash \
    && python3 -c "import tondo_kinect_v1.doa_math, tondo_kinect_v1.freenect_driver"

WORKDIR /ros2_ws
USER ${USER_UID}:${USER_GID}

CMD ["ros2", "launch", "tondo_kinect_v1", "kinect_v1.launch.py"]
