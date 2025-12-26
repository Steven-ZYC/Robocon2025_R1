FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        build-essential \
        libgpiod-dev \
        python3-colcon-common-extensions \
        python3-pip \
        python3-rosdep \
    && rm -rf /var/lib/apt/lists/*

RUN pip3 install --no-cache-dir pyserial==3.5 pyvesc==1.0.5

WORKDIR /opt/robocon_ws

COPY 2025R1_ws/src ./src

RUN rosdep init || true \
    && rosdep update \
    && rosdep install --from-paths src --ignore-src -r -y

RUN /bin/bash -c "source /opt/ros/jazzy/setup.bash && colcon build --symlink-install"

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "navigation", "robocon_bringup.launch.py"]
