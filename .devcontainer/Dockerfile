FROM osrf/ros:humble-desktop

# Basic tools / quality-of-life
RUN apt-get update && apt-get install -y \
    python3-pip \
    vim \
    nano \
    && rm -rf /var/lib/apt/lists/*

# Python packages you actually need
RUN pip3 install --no-cache-dir \
    numpy \
    pyserial \
    matplotlib \
    pycrc

# Default workspace
WORKDIR /ros2_ws
