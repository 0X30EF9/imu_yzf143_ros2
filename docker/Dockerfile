ARG BASE_IMAGE=ros:humble-ros-base
FROM ${BASE_IMAGE}

ARG USER_ID=1000
ARG GROUP_ID=1000
ARG USERNAME=rosuser

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=humble \
    RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    cmake \
    git \
    python3-colcon-common-extensions \
    python3-pytest \
    ros-humble-ament-cmake-gtest \
    ros-humble-ament-cmake-pytest \
    ros-humble-launch \
    ros-humble-launch-ros \
    ros-humble-rclpy \
    ros-humble-rmw-cyclonedds-cpp \
    ros-humble-tf2 \
    sudo \
    && rm -rf /var/lib/apt/lists/*

# Pre-build ROS 2 serial dependency into /opt/serial_ws so imu_yzf143_ros2 builds out of the box.
RUN bash -lc 'set -eo pipefail; source /opt/ros/humble/setup.bash; \
    mkdir -p /opt/serial_ws/src; \
    git clone --depth 1 -b ros2 https://github.com/tylerjw/serial.git /opt/serial_ws/src/serial; \
    cd /opt/serial_ws; \
    colcon build --packages-select serial; \
    rm -rf /opt/serial_ws/build /opt/serial_ws/log'

RUN set -eux; \
    existing_user="$(getent passwd "${USER_ID}" | cut -d: -f1 || true)"; \
    if [ -n "${existing_user}" ] && [ "${existing_user}" != "${USERNAME}" ]; then \
      userdel -r "${existing_user}" 2>/dev/null || userdel "${existing_user}"; \
    fi; \
    existing_group="$(getent group "${GROUP_ID}" | cut -d: -f1 || true)"; \
    if [ -n "${existing_group}" ] && [ "${existing_group}" != "${USERNAME}" ]; then \
      groupdel "${existing_group}" 2>/dev/null || true; \
    fi; \
    if ! getent group "${USERNAME}" >/dev/null 2>&1; then \
      groupadd --gid "${GROUP_ID}" "${USERNAME}"; \
    fi; \
    if ! id -u "${USERNAME}" >/dev/null 2>&1; then \
      useradd --uid "${USER_ID}" --gid "${GROUP_ID}" -m -s /bin/bash "${USERNAME}"; \
    fi; \
    usermod -aG dialout "${USERNAME}" || true; \
    echo "${USERNAME} ALL=(ALL) NOPASSWD:ALL" > "/etc/sudoers.d/${USERNAME}"; \
    chmod 0440 "/etc/sudoers.d/${USERNAME}"

RUN mkdir -p /workspaces/ros2_ws/src/imu_yzf143_ros2 \
    && chown -R "${USER_ID}:${GROUP_ID}" /workspaces

WORKDIR /workspaces/ros2_ws

COPY docker/entrypoint.sh /ros_entrypoint_custom.sh
RUN sed -i 's/\r$//' /ros_entrypoint_custom.sh && chmod +x /ros_entrypoint_custom.sh

USER ${USERNAME}
ENTRYPOINT ["/ros_entrypoint_custom.sh"]
CMD ["/bin/bash"]
