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
RUN mkdir kalibr \
    && cd kalibr \
    && git init \
    && git remote add origin https://github.com/ethz-asl/kalibr.git \
    && for attempt in 1 2 3 4 5; do \
         git fetch --depth 1 origin "${KALIBR_REF}" \
           && git checkout --detach FETCH_HEAD \
           && break; \
         if [ "${attempt}" = 5 ]; then exit 1; fi; \
         sleep "$((attempt * 5))"; \
       done
RUN mkdir allan_variance_ros \
    && cd allan_variance_ros \
    && git init \
    && git remote add origin https://github.com/ori-drs/allan_variance_ros.git \
    && for attempt in 1 2 3 4 5; do \
         git fetch --depth 1 origin "${ALLAN_VARIANCE_REF}" \
           && git checkout --detach FETCH_HEAD \
           && break; \
         if [ "${attempt}" = 5 ]; then exit 1; fi; \
         sleep "$((attempt * 5))"; \
       done

WORKDIR /catkin_ws
RUN source /opt/ros/noetic/setup.bash \
    && catkin init \
    && catkin config --extend /opt/ros/noetic --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && catkin build

COPY docker/calibration/entrypoint.sh /usr/local/bin/uav-calibration-entrypoint
RUN chmod +x /usr/local/bin/uav-calibration-entrypoint

ENTRYPOINT ["/usr/local/bin/uav-calibration-entrypoint"]
CMD ["bash"]
