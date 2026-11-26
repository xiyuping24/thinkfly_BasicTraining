FROM osrf/ros@sha256:3d87cf339919a85cff7743ec9ba5e7ec81ccc26c9f722f1c7a6af5008dfdc128
ARG UBUNTU_MIRROR
ARG ROS_MIRROR
RUN if [ -n "$UBUNTU_MIRROR" ]; then sed -i "s|http://archive.ubuntu.com/ubuntu|$UBUNTU_MIRROR|g;s|http://security.ubuntu.com/ubuntu|$UBUNTU_MIRROR|g" /etc/apt/sources.list; fi && \
    if [ -n "$ROS_MIRROR" ]; then sed -i --follow-symlinks -e "s|^Types: .*|Types: deb|" -e "s|http://packages.ros.org/ros2/ubuntu|$ROS_MIRROR|g" /etc/apt/sources.list.d/ros2.sources; fi && \
    apt-get update -o APT::Update::Error-Mode=any && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
      gazebo libgazebo-dev ros-humble-gazebo-ros-pkgs ros-humble-mavros ros-humble-mavros-extras \
      geographiclib-tools python3-scipy python3-pil python3-matplotlib \
      libeigen3-dev libpcl-dev ros-humble-pcl-conversions \
      libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev libtinyxml-dev libxml2-utils protobuf-compiler \
      && rm -rf /var/lib/apt/lists/*
WORKDIR /ws
