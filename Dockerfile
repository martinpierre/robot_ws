FROM ros:jazzy-ros-base

ENV BLINKA_FORCEBOARD=RASPBERRY_PI_4B
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-serial \
    python3-colcon-common-extensions \
    build-essential \
    python3-dev \
    python3-pip \
    i2c-tools \
    python3-smbus \
    ros-jazzy-teleop-twist-keyboard \
    && rm -rf /var/lib/apt/lists/*

RUN pip3 install --no-cache-dir --break-system-packages \
    adafruit-blinka \
    adafruit-circuitpython-pca9685 \
    "gpiod>=2.2.2,<3" \
    RPi.GPIO

WORKDIR /ros2_ws
