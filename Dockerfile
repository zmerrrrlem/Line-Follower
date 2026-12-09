ARG ROS_DISTRO=humble
FROM osrf/ros:${ROS_DISTRO}-desktop
ARG ROS_DISTRO=humble

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-${ROS_DISTRO}-ros-gz \
      ros-${ROS_DISTRO}-twist-mux \
      ros-${ROS_DISTRO}-rqt-image-view \
      ros-${ROS_DISTRO}-teleop-twist-keyboard \
      python3-numpy \
      python3-pil \
      python3-yaml \
    && rm -rf /var/lib/apt/lists/*

RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /root/.bashrc
WORKDIR Line-Follower
CMD ["bash"]
