FROM osrf/ros:noetic-desktop-full

ARG KALIBR_REF=1f60227442d25e36365ef5f72cd80b9666d73467
ARG ALLAN_VARIANCE_REF=1d54b602ee7f2ba0427865d63afe4945d913ed24

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
      autoconf \
      automake \
      doxygen \
      git \
      ipython3 \
      libblas-dev \
      libboost-all-dev \
      libeigen3-dev \
      liblapack-dev \
      libopencv-dev \
      libpoco-dev \
      libsuitesparse-dev \
      libtbb-dev \
      libv4l-dev \
      libyaml-cpp-dev \
      python3-catkin-tools \
      python3-dev \
      python3-igraph \
      python3-matplotlib \
      python3-numpy \
      python3-osrf-pycommon \
      python3-pip \
      python3-pyx \
      python3-scipy \
      python3-tk \
      python3-wxgtk4.0 \
      python3-yaml \
      ros-noetic-cv-bridge \
      ros-noetic-image-transport \
      ros-noetic-rosbag \
      ros-noetic-tf2-ros \
      wget \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /catkin_ws/src
COPY docker/calibration/.sources/kalibr.tar.gz /tmp/kalibr.tar.gz
COPY docker/calibration/.sources/allan_variance_ros.tar.gz /tmp/allan_variance_ros.tar.gz
RUN mkdir kalibr allan_variance_ros \
    && tar --extract --gzip --strip-components=1 \
      --file /tmp/kalibr.tar.gz --directory kalibr \
    && tar --extract --gzip --strip-components=1 \
      --file /tmp/allan_variance_ros.tar.gz --directory allan_variance_ros \
    && rm /tmp/kalibr.tar.gz /tmp/allan_variance_ros.tar.gz

WORKDIR /catkin_ws
RUN source /opt/ros/noetic/setup.bash \
    && catkin init \
    && catkin config --extend /opt/ros/noetic --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && catkin build

COPY docker/calibration/entrypoint.sh /usr/local/bin/uav-calibration-entrypoint
RUN chmod +x /usr/local/bin/uav-calibration-entrypoint

ENTRYPOINT ["/usr/local/bin/uav-calibration-entrypoint"]
CMD ["bash"]
