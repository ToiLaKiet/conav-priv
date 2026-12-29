# syntax=docker/dockerfile:1
FROM ros:humble-ros-base-jammy AS manifests

WORKDIR /opt/vtr
COPY src/ src/
RUN mkdir /manifests \
    && find src -type f \( -name package.xml -o -name COLCON_IGNORE \
        -o -name AMENT_IGNORE -o -name CATKIN_IGNORE \) \
        -exec cp --parents -t /manifests -- {} +

FROM ros:humble-ros-base-jammy AS build

SHELL ["/bin/bash", "-c"]
WORKDIR /opt/vtr
ARG TARGETARCH

RUN rm -f /etc/apt/apt.conf.d/docker-clean \
    && printf '%s\n' 'Binary::apt::APT::Keep-Downloaded-Packages "true";' \
        > /etc/apt/apt.conf.d/keep-cache
RUN --mount=type=cache,id=vtr-jammy-apt-${TARGETARCH},target=/var/cache/apt,sharing=locked \
    --mount=type=cache,id=vtr-jammy-lists-${TARGETARCH},target=/var/lib/apt/lists,sharing=locked \
    apt-get update \
    && apt-get install -y --no-install-recommends \
        build-essential cmake python3-colcon-common-extensions python3-rosdep \
    && if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then rosdep init; fi \
    && rosdep update --rosdistro humble

# Dependency installation depends on package metadata rather than source edits.
COPY --from=manifests /manifests/ ./
RUN --mount=type=cache,id=vtr-jammy-apt-${TARGETARCH},target=/var/cache/apt,sharing=locked \
    --mount=type=cache,id=vtr-jammy-lists-${TARGETARCH},target=/var/lib/apt/lists,sharing=locked \
    apt-get update \
    && source /opt/ros/humble/setup.bash \
    && rosdep install --from-paths src --ignore-src --rosdistro humble -y

COPY src/ src/
RUN source /opt/ros/humble/setup.bash \
    && colcon build --merge-install --event-handlers console_direct+

RUN source /opt/ros/humble/setup.bash \
    && mv /opt/vtr/install /tmp/vtr-install \
    && source /tmp/vtr-install/local_setup.bash \
    && python3 -c 'from rclpy.type_support import check_for_type_support; from vtr_interfaces.srv import StartTeach; check_for_type_support(StartTeach.Request)' \
    && ros2 launch vtr_bringup teach.launch.py --show-args

FROM scratch AS artifacts
COPY --from=build /tmp/vtr-install/ /install/
