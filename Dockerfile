FROM ros:humble-ros-base-jammy AS build

SHELL ["/bin/bash", "-c"]
WORKDIR /opt/vtr

COPY src/ src/
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        build-essential cmake python3-colcon-common-extensions python3-rosdep \
    && if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then rosdep init; fi \
    && rosdep update --rosdistro humble \
    && source /opt/ros/humble/setup.bash \
    && rosdep install --from-paths src --ignore-src --rosdistro humble -y \
    && colcon build --merge-install --event-handlers console_direct+ \
    && mv /opt/vtr/install /tmp/vtr-install \
    && source /tmp/vtr-install/local_setup.bash \
    && python3 -c 'from rclpy.type_support import check_for_type_support; from vtr_interfaces.srv import StartTeach; check_for_type_support(StartTeach.Request)' \
    && ros2 launch vtr_bringup teach.launch.py --show-args

FROM scratch AS artifacts
COPY --from=build /tmp/vtr-install/ /install/
