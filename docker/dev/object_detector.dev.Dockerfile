# DroneOS object detector: ROS 2 Humble, Python 3.10, tflite-runtime + Coral Edge TPU runtime.
# Edge TPU via the libedgetpu delegate when a Coral is plugged in, CPU otherwise (same image).
# PyCoral is not used: its last release (2.0.0) ships Linux wheels for Python <= 3.9 only, Humble needs 3.10.
#
# libedgetpu: the official Coral apt repo (packages.cloud.google.com/apt coral-edgetpu-stable) returned
# 403 Forbidden on 2026-10-29. We use feranick's maintained builds of google-coral/libedgetpu instead
# (https://github.com/feranick/libedgetpu/releases), paired with tflite_runtime from the SAME TensorFlow
# version (https://github.com/feranick/TFlite-builds/releases): libedgetpu is built against one TF version.
# Build from the repo root (for the model fetch):
#   docker build -t dev-object_detector:humble-coral -f docker/dev/object_detector.dev.Dockerfile .
FROM ros:humble

ARG TF_VER=2.17.1
ARG EDGETPU_TAG=16.0TF2.17.1-1
ARG EDGETPU_DEB=libedgetpu1-std_16.0tf2.17.1-1.ubuntu22.04_amd64.deb
# Same files and hashes as docker/prod/object_detector.Dockerfile (amd64): a re-published release fails the build.
ARG EDGETPU_SHA256=cf1c8e8463788a47d8a31d5f9e605417043373e45a4fcaca10c36df50f12f870
ARG TFLITE_SHA256=83c28a5781fbb2de365331280eb106d165c4de684a5c5198fea510f148ff0586

RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-pip curl ca-certificates usbutils libusb-1.0-0 \
    && rm -rf /var/lib/apt/lists/*

# Coral runtime (std clock). Installs /usr/lib/x86_64-linux-gnu/libedgetpu.so.1 (+ a udev rule that only matters on the host).
RUN curl -fsSL -o /tmp/edgetpu.deb "https://github.com/feranick/libedgetpu/releases/download/${EDGETPU_TAG}/${EDGETPU_DEB}" \
    && echo "${EDGETPU_SHA256}  /tmp/edgetpu.deb" | sha256sum -c - \
    && apt-get update && (apt-get install -y --no-install-recommends /tmp/edgetpu.deb || dpkg -i --force-depends /tmp/edgetpu.deb) \
    && rm -rf /tmp/edgetpu.deb /var/lib/apt/lists/* \
    && ls -l /usr/lib/x86_64-linux-gnu/libedgetpu.so.1

# numpy < 2: Humble's rclpy/sensor_msgs_py are built against numpy 1.x
RUN whl="tflite_runtime-${TF_VER}-cp310-cp310-linux_x86_64.whl" \
    && curl -fsSL -o "/tmp/$whl" "https://github.com/feranick/TFlite-builds/releases/download/v${TF_VER}/$whl" \
    && echo "${TFLITE_SHA256}  /tmp/$whl" | sha256sum -c - \
    && python3 -m pip install --no-cache-dir "numpy<2" "/tmp/$whl" \
    && rm -f "/tmp/$whl"

# CPU model (not in git), pinned by SHA-256 in models/models.lock; a mismatch fails the build. In the image rather than
# the bind-mounted models/, so the dev detectors don't depend on a file someone downloaded by hand.
COPY scripts/fetch_models.sh /tmp/fetch/scripts/
COPY models/models.lock /tmp/fetch/models/
RUN /tmp/fetch/scripts/fetch_models.sh /opt/droneos/models && rm -rf /tmp/fetch

WORKDIR /workspace
CMD ["bash"]
