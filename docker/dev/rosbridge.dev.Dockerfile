# Dev rosbridge (docker-compose.dev.yml, port 9090): rosbridge-suite is installed here, so the container starts with
# no network and no apt run (it used to apt-get install on every start).
# - Base image digest-pinned, the same as docker/prod/micro_agent.Dockerfile.
# - Installs ros-humble-rosbridge-suite without exact Jammy build-timestamp pins (matching docker/prod/drone_core.Dockerfile),
#   because the ROS apt repository keeps only the latest build per package; installed versions are recorded in
#   /etc/droneos-rosbridge-versions.txt.
# Build: docker compose -p dev -f docker-compose.dev.yml build rosbridge   (image dev-rosbridge)
FROM ros:humble@sha256:d66b8a36f8c6cad03526188c8dcd2cb17096aff73a1af628990ab118794479ba

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y \
        ros-humble-rosbridge-suite \
    && rm -rf /var/lib/apt/lists/* \
    && dpkg-query -W 'ros-humble-rosbridge-*' 'ros-humble-rosapi*' | tee /etc/droneos-rosbridge-versions.txt
