FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y \
    build-essential \
    cmake \
    git \
    libgtest-dev \
    libgmock-dev \
    libboost-dev \
    ros-jazzy-ament-cmake-gtest \
    ros-jazzy-ament-cmake-gmock \
    ros-jazzy-rtest \
    ros-jazzy-std-msgs \
    ros-jazzy-std-srvs \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ros2_ws
COPY entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
