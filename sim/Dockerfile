FROM osrf/ros:humble-desktop-full

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

# Install base tools, Gazebo, and Python dependencies
RUN apt-get update && apt-get install -y --no-install-recommends \
    git \
    cmake \
    build-essential \
    python3-pip \
    python3-colcon-common-extensions \
    curl \
    wget \
    && rm -rf /var/lib/apt/lists/*

# Install Micro-XRCE-DDS-Agent
WORKDIR /opt
RUN git clone --depth 1 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git \
    && cd Micro-XRCE-DDS-Agent \
    && mkdir build && cd build \
    && cmake .. \
    && make -j$(nproc) \
    && make install \
    && ldconfig /usr/local/lib/

# Clone PX4-Autopilot (shallow) and build SITL
WORKDIR /opt
RUN git clone --depth 1 --branch v1.14.3 https://github.com/PX4/PX4-Autopilot.git --recursive \
    && bash /opt/PX4-Autopilot/Tools/setup/ubuntu.sh --no-nuttx \
    && cd /opt/PX4-Autopilot \
    && DONT_RUN=1 make px4_sitl_default

# Clone px4_msgs into ROS 2 workspace
WORKDIR /ros2_ws/src
RUN git clone --depth 1 --branch release/1.14 https://github.com/PX4/px4_msgs.git

# Python packages for ROS 2 bridge
RUN pip3 install --no-cache-dir websockets pydantic

COPY sim/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

WORKDIR /ros2_ws
ENTRYPOINT ["/entrypoint.sh"]
