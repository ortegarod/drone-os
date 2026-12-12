# Micro XRCE-DDS Agent v2.4.2 built against ROS 2 Humble's system Fast DDS 2.6.x / fastcdr 1.0.x.
# - Submodule Micro-XRCE-DDS-Agent is pinned at upstream tag v2.4.2 (57d086216d01ec43121845d385894a25987f8a2c),
#   the version specified by PX4 v1.15 and v1.18 for ROS 2 Humble.
# - Base image ros:humble is digest-pinned (multi-arch manifest list covering amd64 and arm64) and
#   UAGENT_SUPERBUILD=OFF uses the preinstalled ros-humble-fastrtps / ros-humble-fastcdr packages with
#   zero network fetches at build time, so repeated builds on different days produce identical versions.
FROM ros:humble@sha256:d66b8a36f8c6cad03526188c8dcd2cb17096aff73a1af628990ab118794479ba

ENV DEBIAN_FRONTEND=noninteractive

COPY Micro-XRCE-DDS-Agent /tmp/Micro-XRCE-DDS-Agent
COPY docker/patches/agent-findtinyxml2.patch /tmp/agent-findtinyxml2.patch

RUN . /opt/ros/humble/setup.sh \
    && patch -d /tmp/Micro-XRCE-DDS-Agent -p1 < /tmp/agent-findtinyxml2.patch \
    && cmake -S /tmp/Micro-XRCE-DDS-Agent -B /tmp/Micro-XRCE-DDS-Agent/build \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_PREFIX_PATH=/opt/ros/humble \
        -DUAGENT_SUPERBUILD=OFF \
        -DUAGENT_ISOLATED_INSTALL=OFF \
        -DUAGENT_USE_SYSTEM_FASTDDS=ON \
        -DUAGENT_USE_SYSTEM_FASTCDR=ON \
        -DUAGENT_USE_SYSTEM_LOGGER=ON \
        -DUAGENT_P2P_PROFILE=OFF \
    && cmake --build /tmp/Micro-XRCE-DDS-Agent/build -j"$(nproc)" \
    && cmake --install /tmp/Micro-XRCE-DDS-Agent/build \
    && echo "/opt/ros/humble/lib" > /etc/ld.so.conf.d/ros-humble.conf \
    && ldconfig \
    && { \
        echo "microxrcedds_agent=2.4.2 (tag v2.4.2, commit 57d086216d01ec43121845d385894a25987f8a2c)"; \
        echo "ros-humble-fastrtps=$(dpkg-query -W -f='${Version}' ros-humble-fastrtps)"; \
        echo "ros-humble-fastcdr=$(dpkg-query -W -f='${Version}' ros-humble-fastcdr)"; \
        echo "libspdlog-dev=$(dpkg-query -W -f='${Version}' libspdlog-dev)"; \
        echo "libtinyxml2-dev=$(dpkg-query -W -f='${Version}' libtinyxml2-dev)"; \
    } | tee /etc/micro-xrce-dds-agent-versions.txt \
    && ldd /usr/local/bin/MicroXRCEAgent \
    && rm -rf /tmp/Micro-XRCE-DDS-Agent /tmp/agent-findtinyxml2.patch

EXPOSE 8888/udp

CMD ["MicroXRCEAgent", "udp4", "-p", "8888"]
