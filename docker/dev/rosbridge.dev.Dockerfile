# Dev rosbridge (docker-compose.dev.yml, port 9090): rosbridge_suite is installed here, so the container starts with
# no network and no apt run (it used to apt-get install on every start).
# - Base image digest-pinned, the same as docker/prod/micro_agent.Dockerfile.
# - The rosbridge packages are pinned to the versions tested with the sim. The ROS apt repo keeps only its newest
#   build, so a rebuild fails on a pin once it is replaced: take the new versions from
#   `apt-get install -s ros-humble-rosbridge-suite` in this base, update the ARGs and test again.
# Build: docker compose -p dev -f docker-compose.dev.yml build rosbridge   (image dev-rosbridge)
FROM ros:humble@sha256:d66b8a36f8c6cad03526188c8dcd2cb17096aff73a1af628990ab118794479ba

ENV DEBIAN_FRONTEND=noninteractive

ARG ROSBRIDGE_SUITE=2.0.8-1jammy.20261105.231603
ARG ROSBRIDGE_SERVER=2.0.8-1jammy.20261105.230624
ARG ROSBRIDGE_LIBRARY=2.0.8-1jammy.20261105.224117
ARG ROSBRIDGE_MSGS=2.0.8-1jammy.20261105.195947
ARG ROSAPI=2.0.8-1jammy.20261105.230239
ARG ROSAPI_MSGS=2.0.8-1jammy.20261105.195842

RUN apt-get update && apt-get install -y \
        ros-humble-rosbridge-suite=${ROSBRIDGE_SUITE} \
        ros-humble-rosbridge-server=${ROSBRIDGE_SERVER} \
        ros-humble-rosbridge-library=${ROSBRIDGE_LIBRARY} \
        ros-humble-rosbridge-msgs=${ROSBRIDGE_MSGS} \
        ros-humble-rosapi=${ROSAPI} \
        ros-humble-rosapi-msgs=${ROSAPI_MSGS} \
    && rm -rf /var/lib/apt/lists/* \
    && dpkg-query -W 'ros-humble-rosbridge-*' 'ros-humble-rosapi*' | tee /etc/droneos-rosbridge-versions.txt
