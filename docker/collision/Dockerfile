# Collision detector shares the ROS 2 Jazzy base image and source workspace.
ARG TONDO_IMAGE_TAG=jazzy
FROM tondo-base:${TONDO_IMAGE_TAG}
ARG USER_UID=1000
ARG USER_GID=1000

# Build the message and Python packages in a separate install space.
# Compose bind-mounts the source tree so local edits are picked up on rebuild.
USER root
RUN mkdir -p /ros2_ws/collision_src/tondo_collision_interfaces /ros2_ws/collision_src/tondo_collision_detect
COPY ros2_ws/src/tondo_collision_interfaces/ /ros2_ws/collision_src/tondo_collision_interfaces/
COPY ros2_ws/src/tondo_collision_detect/ /ros2_ws/collision_src/tondo_collision_detect/
RUN . /opt/ros/jazzy/setup.bash \
    && colcon build \
        --base-paths /ros2_ws/collision_src \
        --build-base /ros2_ws/collision_build \
        --install-base /ros2_ws/collision_install \
        --packages-select tondo_collision_interfaces tondo_collision_detect \
        --event-handlers console_direct- \
    && chown -R "${USER_UID}:${USER_GID}" /ros2_ws/collision_build /ros2_ws/collision_install
USER ${USER_UID}:${USER_GID}

ENV AMENT_PREFIX_PATH=/ros2_ws/collision_install:/ros2_ws/install
ENV PYTHONPATH=/ros2_ws/collision_install/tondo_collision_detect/lib/python3.12/site-packages
RUN . /opt/ros/jazzy/setup.bash \
    && . /ros2_ws/collision_install/setup.bash \
    && ros2 pkg prefix tondo_collision_detect >/dev/null
CMD ["ros2", "run", "tondo_collision_detect", "collision_detect"]
