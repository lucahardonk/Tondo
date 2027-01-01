# Tondo v3 — RTAB-Map 3D mapping image (Kinect RGB-D + wheel odom + RPLidar scan).
#
# Build context is the REPOSITORY ROOT:
#   docker build -f docker/rtabmap/Dockerfile -t tondo-rtabmap:jazzy .
ARG TONDO_IMAGE_TAG=jazzy
FROM tondo-base:${TONDO_IMAGE_TAG}

SHELL ["/bin/bash", "-c"]

USER root

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        ros-jazzy-rtabmap-ros \
        ros-jazzy-rtabmap-launch \
    && rm -rf /var/lib/apt/lists/*

COPY docker/rtabmap/mapping3d.launch.py /opt/tondo_rtabmap/

RUN mkdir -p /home/tondo/.ros/rtabmap && chown -R 1000:1000 /home/tondo/.ros /opt/tondo_rtabmap

USER 1000:1000

CMD ["ros2", "launch", "/opt/tondo_rtabmap/mapping3d.launch.py"]
