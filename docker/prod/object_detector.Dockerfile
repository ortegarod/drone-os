# === object_detector.Dockerfile (production camera object detector) ===
#
# Runs src/object_detector/camera_object_detector.py on the drone: /<drone>/camera -> /<drone>/detections,
# which lz_assessor (drone_core image) turns into /<drone>/lz_assessment for the landing check.
# Same runtime as docker/dev/object_detector.dev.Dockerfile (ROS 2 Humble, Python 3.10, tflite_runtime +
# libedgetpu from feranick's builds of the same TF version), but multi-arch (amd64 + arm64 for the Raspberry Pi),
# with the code, the models and drone_interfaces (DroneState, for the pose at frame time) built in: no mounts.
# CPU by default; the Edge TPU delegate is used automatically when a Coral USB is plugged in (see the compose file).
#
# Every download is pinned by SHA-256 so a re-published release can't change what flies.

# Stage 1: drone_interfaces (built at the same path it is used from, so the colcon setup files stay valid)
FROM ros:humble AS builder
SHELL ["/bin/bash", "-c"]
WORKDIR /root/ws_droneOS
COPY src/drone_interfaces /root/ws_droneOS/src/drone_interfaces
RUN . /opt/ros/humble/setup.bash && colcon build --packages-select drone_interfaces

# Stage 2: detector runtime
FROM ros:humble
SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

ARG TF_VER=2.17.1
ARG EDGETPU_TAG=16.0TF2.17.1-1
ARG EDGETPU_VER=16.0tf2.17.1-1
ARG EDGETPU_SHA256_AMD64=cf1c8e8463788a47d8a31d5f9e605417043373e45a4fcaca10c36df50f12f870
ARG EDGETPU_SHA256_ARM64=053672bda6da70a3d30b09df1d00920a0b71618eb4bbe116af9148e14c98b80d
ARG TFLITE_SHA256_AMD64=83c28a5781fbb2de365331280eb106d165c4de684a5c5198fea510f148ff0586
ARG TFLITE_SHA256_ARM64=ff351908e48d76f8296f374f2f45cbd49ce6bfd7e36bbf1e393e122fdd9942c9

RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-pip curl ca-certificates libusb-1.0-0 ros-humble-rmw-fastrtps-cpp \
    && rm -rf /var/lib/apt/lists/*

# libedgetpu (std clock) + tflite_runtime of the same TF version, for this image's architecture.
# numpy < 2: Humble's rclpy/sensor_msgs_py are built against numpy 1.x.
RUN set -euo pipefail; \
    arch="$(dpkg --print-architecture)"; \
    case "$arch" in \
      amd64) whl_arch=x86_64;  deb_sha="$EDGETPU_SHA256_AMD64"; whl_sha="$TFLITE_SHA256_AMD64" ;; \
      arm64) whl_arch=aarch64; deb_sha="$EDGETPU_SHA256_ARM64"; whl_sha="$TFLITE_SHA256_ARM64" ;; \
      *) echo "unsupported architecture $arch" >&2; exit 1 ;; \
    esac; \
    deb="libedgetpu1-std_${EDGETPU_VER}.ubuntu22.04_${arch}.deb"; \
    whl="tflite_runtime-${TF_VER}-cp310-cp310-linux_${whl_arch}.whl"; \
    cd /tmp; \
    curl -fsSL -o "$deb" "https://github.com/feranick/libedgetpu/releases/download/${EDGETPU_TAG}/${deb}"; \
    curl -fsSL -o "$whl" "https://github.com/feranick/TFlite-builds/releases/download/v${TF_VER}/${whl}"; \
    echo "$deb_sha  $deb" | sha256sum -c -; \
    echo "$whl_sha  $whl" | sha256sum -c -; \
    apt-get update; \
    apt-get install -y --no-install-recommends "/tmp/$deb" || dpkg -i --force-depends "/tmp/$deb"; \
    ldconfig -p | grep -E 'libedgetpu\.so\.1' >/dev/null; \
    python3 -m pip install --no-cache-dir "numpy<2" "/tmp/$whl"; \
    python3 -c 'from tflite_runtime.interpreter import Interpreter, load_delegate'; \
    rm -rf /tmp/*.deb /tmp/*.whl /var/lib/apt/lists/*

# Models at the node's default paths (/workspace/models). The CPU model isn't in git (the Edge TPU one is): fetched
# by URL and pinned SHA-256 from models/models.lock; a mismatch fails the build.
COPY models/coco_labels.txt models/ssd_mobilenet_v2_coco_quant_postprocess_edgetpu.tflite /workspace/models/
COPY scripts/fetch_models.sh /tmp/fetch/scripts/
COPY models/models.lock /tmp/fetch/models/
RUN /tmp/fetch/scripts/fetch_models.sh /workspace/models && rm -rf /tmp/fetch

COPY --from=builder /root/ws_droneOS/install /root/ws_droneOS/install
COPY src/object_detector/camera_object_detector.py /root/ws_droneOS/object_detector/
WORKDIR /root/ws_droneOS

COPY docker/prod/ros_entrypoint.sh /ros_entrypoint.sh
RUN chmod +x /ros_entrypoint.sh
ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["python3", "/root/ws_droneOS/object_detector/camera_object_detector.py"]
