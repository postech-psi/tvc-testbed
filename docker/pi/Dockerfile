# Vehicle images for the Raspberry Pi 5. No Gazebo; the development image is ../../Dockerfile.
#   target agent: Micro XRCE-DDS Agent, the serial <-> DDS bridge to PX4
#   target ros:   ROS 2 Jazzy + px4_msgs, runs the tvc_control nodes
# Versions are pinned to the PX4 release on the Pixhawk (v1.17.0).

FROM ubuntu:24.04 AS agent-build
ARG XRCE_AGENT_REF=v2.4.3
ARG BUILD_JOBS=2
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git ca-certificates \
    && rm -rf /var/lib/apt/lists/*
# The agent's own build fetches and builds its Fast DDS dependencies.
RUN git clone --depth 1 -b ${XRCE_AGENT_REF} \
        https://github.com/eProsima/Micro-XRCE-DDS-Agent.git /src \
    && cmake -S /src -B /src/build -DCMAKE_BUILD_TYPE=Release \
    && cmake --build /src/build -j${BUILD_JOBS} \
    && cmake --install /src/build

FROM ubuntu:24.04 AS agent
COPY --from=agent-build /usr/local /usr/local
RUN ldconfig
ENTRYPOINT ["MicroXRCEAgent"]
CMD ["serial", "--dev", "/dev/ttyAMA0", "-b", "921600"]

FROM ros:jazzy-ros-base AS ros
ARG PX4_MSGS_REF=release/1.17
ARG BUILD_JOBS=2
ENV DEBIAN_FRONTEND=noninteractive LANG=C.UTF-8
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git python3-colcon-common-extensions \
        python3-numpy python3-scipy python3-yaml python3-pytest \
        ros-jazzy-foxglove-bridge \
    && rm -rf /var/lib/apt/lists/*
# px4_msgs must carry the same message definitions as the firmware on the Pixhawk.
RUN git clone --depth 1 -b ${PX4_MSGS_REF} \
        https://github.com/PX4/px4_msgs.git /opt/px4_ws/src/px4_msgs \
    && cd /opt/px4_ws && . /opt/ros/jazzy/setup.sh \
    && MAKEFLAGS=-j${BUILD_JOBS} colcon build --parallel-workers 1 \
        --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && rm -rf build log
COPY entrypoint.sh /tvc_entrypoint.sh
RUN chmod +x /tvc_entrypoint.sh
WORKDIR /workspace
ENTRYPOINT ["/tvc_entrypoint.sh"]
CMD ["bash"]
