FROM ros:jazzy-ros-base
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-serial python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /ros2_ws
