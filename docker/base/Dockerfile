# Tondo robot v3 — ROS 2 Jazzy base image.
#
# Build context is the REPOSITORY ROOT:
#   docker build -f docker/base/Dockerfile -t tondo-base:jazzy .
# (docker/compose.yaml expresses this as context: .. / dockerfile: docker/base/Dockerfile)
FROM ros:jazzy-ros-base

SHELL ["/bin/bash", "-c"]

ARG USER_UID=1000
ARG USER_GID=1000
ARG USERNAME=tondo

ENV DEBIAN_FRONTEND=noninteractive

# Single apt layer: RMW, description/tooling, sensors, nav stack, USB access.
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-rmw-cyclonedds-cpp \
        ros-jazzy-xacro \
        ros-jazzy-robot-state-publisher \
        ros-jazzy-joint-state-publisher \
        ros-jazzy-joy \
        ros-jazzy-tf-transformations \
        ros-jazzy-rplidar-ros \
        ros-jazzy-slam-toolbox \
        ros-jazzy-navigation2 \
        ros-jazzy-nav2-bringup \
        ros-jazzy-rviz2 \
        python3-colcon-common-extensions \
        python3-pip \
        python3-transforms3d \
        python3-numpy \
        python3-usb \
        python3-yaml \
        libusb-1.0-0 \
        udev \
        usbutils \
    && rm -rf /var/lib/apt/lists/*

# odrive 0.5.4 bundles its own native libfibre (USB), matching ODrive v3 fw 0.5.x.
# The standalone pip "fibre" package is NOT installed: with odrive 0.5.1 it made
# find_any() hang forever (fibre called logger.debug on a function).
# --no-deps keeps the ROS-provided protobuf; runtime deps are listed explicitly.
RUN pip3 install --no-cache-dir --break-system-packages --no-deps odrive==0.5.4 \
    && pip3 install --no-cache-dir --break-system-packages \
        aenum monotonic IntelHex requests \
    && (python3 -c "import serial" 2>/dev/null \
        || pip3 install --no-cache-dir --break-system-packages pyserial) \
    && python3 -c "import odrive, odrive.enums; print('odrive', odrive.__version__)"

# Ubuntu 24.04 ships a user and group already claiming 1000 ("ubuntu").
# Release their login names and rename them to the Tondo identity instead of
# creating duplicates, so the build works with any USER_UID/USER_GID.
RUN set -eux; \
    if getent group 1000 >/dev/null; then \
        existing="$(getent group 1000 | cut -d: -f1)"; \
        if [ "$existing" != "${USERNAME}" ]; then groupmod -n "${USERNAME}" "$existing"; fi; \
    else \
        groupadd --gid "${USER_GID}" "${USERNAME}"; \
    fi; \
    if getent passwd 1000 >/dev/null; then \
        existing="$(getent passwd 1000 | cut -d: -f1)"; \
        usermod -l "${USERNAME}" -d "/home/${USERNAME}" -m "$existing"; \
    else \
        useradd --create-home --home-dir "/home/${USERNAME}" \
                --shell /bin/bash --uid "${USER_UID}" --gid "${USER_GID}" "${USERNAME}"; \
    fi; \
    usermod -aG dialout "${USERNAME}"

COPY docker/base/entrypoint.sh /entrypoint.sh
COPY docker/config/cyclonedds.xml /etc/cyclonedds.xml
RUN chmod 0755 /entrypoint.sh

# Bake the complete workspace into the image. Source changes invalidate only
# this COPY/build layer; system packages and pip dependencies stay cached.
# Kinect is included here so tondo-kinect only adds its native dependencies.
COPY ros2_ws/src /ros2_ws/src
RUN . /opt/ros/jazzy/setup.bash \
    && colcon build \
        --base-paths /ros2_ws/src \
        --build-base /ros2_ws/build \
        --install-base /ros2_ws/install \
        --parallel-workers 2 \
        --event-handlers console_direct- \
    && . /ros2_ws/install/setup.bash \
    && ros2 pkg prefix tondo_bringup >/dev/null \
    && ros2 pkg prefix tondo_kinect_v1 >/dev/null

RUN chown -R "${USER_UID}:${USER_GID}" /ros2_ws

ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    CYCLONEDDS_URI=file:///etc/cyclonedds.xml

WORKDIR /ros2_ws
USER ${USER_UID}:${USER_GID}

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
