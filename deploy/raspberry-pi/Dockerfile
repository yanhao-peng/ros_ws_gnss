FROM ubuntu:focal-local

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ARG DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential \
      ca-certificates \
      curl \
      gnupg2 \
      libeigen3-dev \
      python3-numpy \
      tzdata \
    && rm -rf /var/lib/apt/lists/*

RUN curl -fsSL \
      "https://keyserver.ubuntu.com/pks/lookup?op=get&search=0x4B63CF8FDE49746E98FA01DDAD19BAB3CBF125EA" \
      | gpg --dearmor -o /usr/share/keyrings/ros1-snapshots-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros1-snapshots-archive-keyring.gpg] http://snapshots.ros.org/noetic/final/ubuntu focal main" \
      > /etc/apt/sources.list.d/ros1-snapshots.list

ENV LANG=C.UTF-8
ENV LC_ALL=C.UTF-8
ENV ROS_DISTRO=noetic

RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-noetic-ros-base=1.5.0-1* \
      ros-noetic-image-transport \
      ros-noetic-message-generation \
      ros-noetic-message-runtime \
      ros-noetic-rosbag \
      ros-noetic-serial \
      ros-noetic-tf \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /opt/ros_ws_gnss
RUN mkdir -p src
COPY src/quadrotor_msgs src/quadrotor_msgs
COPY src/gnss_filter src/gnss_filter
COPY src/fcu_core_v2 src/fcu_core_v2

RUN source /opt/ros/noetic/setup.bash \
    && catkin_init_workspace src \
    && catkin_make -DCMAKE_BUILD_TYPE=Release

ARG ROS_UID=1000
ARG ROS_GID=1000
RUN groupadd --gid "${ROS_GID}" rosuser \
    && useradd --uid "${ROS_UID}" --gid "${ROS_GID}" --create-home --shell /bin/bash rosuser \
    && usermod -aG dialout rosuser \
    && mkdir -p /home/rosuser/.ros \
    && chown -R rosuser:rosuser /home/rosuser /opt/ros_ws_gnss

COPY deploy/raspberry-pi/ros_entrypoint.sh /ros_entrypoint.sh
RUN chmod 0755 /ros_entrypoint.sh

ENV ROS_HOME=/home/rosuser/.ros
USER rosuser
ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["roslaunch", "fcu_core", "fcu_pi_uart_ekf_ground.launch"]
