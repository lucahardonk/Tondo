# Tondo v3 — Microsoft Kinect v1 (Xbox NUI) image.
#
# The base image pre-builds every package except this one, so the Kinect layer
# adds libfreenect/PortAudio and colcon-builds tondo_kinect_v1 into the very
# same /ros2_ws install space.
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

COPY ros2_ws/src/tondo_kinect_v1 /ros2_ws/src/tondo_kinect_v1

RUN . /opt/ros/jazzy/setup.bash \
    && . /ros2_ws/install/setup.bash \
    && colcon build \
        --base-paths /ros2_ws/src \
        --build-base /ros2_ws/build \
        --install-base /ros2_ws/install \
        --packages-select tondo_kinect_v1 \
        --event-handlers console_direct- \
    && . /ros2_ws/install/setup.sh \
    && python3 -c "import tondo_kinect_v1.doa_math, tondo_kinect_v1.freenect_driver"

RUN chown -R "${USER_UID}:${USER_GID}" /ros2_ws

WORKDIR /ros2_ws
USER ${USER_UID}:${USER_GID}

CMD ["ros2", "launch", "tondo_kinect_v1", "kinect_v1.launch.py"]
