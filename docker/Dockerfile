FROM cached_isaac_run_dev_image_local:latest
SHELL ["/bin/bash", "-c"]

# OpenCV with ArUco support
RUN apt-get update -y --allow-releaseinfo-change && apt-get install -y \
    libopencv-dev \
    libopencv-contrib-dev \
    python3-opencv \
    && rm -rf /var/lib/apt/lists/*


# Additional ROS stuff
RUN apt-get update -y && apt-get install -y \
    libboost-all-dev \
    v4l-utils \
    python3-pykdl \
    ros-lyrical-robot-localization \
    ros-lyrical-rclcpp \
    ros-lyrical-tf-transformations \
    tilix \
    nano \
    && rm -rf /var/lib/apt/lists/*


# Isaac ROS packages missing from the base image (built with keys zed+cuvslam only):
# nvblox (for hal_vslam nvblox.launch.py + mesh_to_pointcloud), launch utils, ZED launch fragments, foxglove.
# Deliberately NOT ros-lyrical-isaac-ros-nvblox / nvblox-examples-bringup: they pull detectnet/peoplenet/Triton (GBs).
RUN apt-get update -y && apt-get install -y \
    # ros-lyrical-nvblox-ros \
    # ros-lyrical-nvblox-msgs \
    # ros-lyrical-nvblox-ros-python-utils \
    # ros-lyrical-nvblox-rviz-plugin \
    # ros-lyrical-nvblox-nav2 \
    ros-lyrical-isaac-ros-launch-utils \
    ros-lyrical-isaac-ros-zed \
    ros-lyrical-foxglove-bridge \
    && rm -rf /var/lib/apt/lists/*


RUN apt-get update -y && apt-get install -y \
    ros-lyrical-ros-gz \
    ros-lyrical-sdformat-urdf \
    ros-lyrical-gz-ros2-control \
    ros-lyrical-ros2-control \
    ros-lyrical-ros2-controllers \
    ros-lyrical-xacro \
    ros-lyrical-robot-state-publisher \
    ros-lyrical-joint-state-publisher \
    ros-lyrical-joint-state-publisher-gui \
    ros-lyrical-teleop-twist-keyboard \
    && rm -rf /var/lib/apt/lists/*


ENV PATH="/opt/venv/bin:$PATH"
RUN python3 -m venv --system-site-packages /opt/venv \
    && pip3 install --no-cache-dir \
        ultralytics \
        pygame \
        pyproj \
        pyserial \
        pynmea2 \
        nicegui \
        scipy \
    && chmod -R a+rwX /opt/venv


# Workspace. Outside /root because the container runs as a non-root user ('hal062-admin')
# whose UID/GID match the host user - see entrypoint.sh / launch_docker.sh.
ENV HAL062_WS=/workspaces
WORKDIR ${HAL062_WS}
COPY ./workspace ${HAL062_WS}/src

RUN echo 'export RCUTILS_COLORIZED_OUTPUT=1' >> /etc/bash.bashrc \
    && echo '[ -f "${HAL062_WS}/install/setup.bash" ] && source "${HAL062_WS}/install/setup.bash"' >> /etc/bash.bashrc

RUN apt-get update -y && apt-get install -y \
    ros-lyrical-navigation2 \
    && rm -rf /var/lib/apt/lists/*

# Align all ros-lyrical-* packages to one buildfarm sync. The Isaac ROS base image has an older sync of the
# ROS core (std_msgs, builtin_interfaces, rosidl_*); packages installed above come from the current one and
# need symbols the old core lacks (e.g. "undefined symbol: has_buffer_fields_builtin_interfaces__msg__Duration").
RUN apt-get update -y \
    && ROS_UPGRADABLE="$(apt list --upgradable 2>/dev/null | grep -o '^ros-lyrical-[^/]*' || true)" \
    && if [ -n "${ROS_UPGRADABLE}" ]; then apt-get install -y --only-upgrade ${ROS_UPGRADABLE}; fi \
    && rm -rf /var/lib/apt/lists/*


WORKDIR /opt
RUN git clone -b humble https://github.com/BehaviorTree/BehaviorTree.ROS2.git
RUN cd BehaviorTree.ROS2 && source /opt/ros/${ROS_DISTRO}/setup.sh && colcon build
RUN echo 'source /opt/BehaviorTree.ROS2/install/setup.bash' >> /etc/bash.bashrc
    

WORKDIR ${HAL062_WS}c
COPY ./docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
