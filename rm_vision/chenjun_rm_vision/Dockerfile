FROM ros:humble-ros-base
WORKDIR /ros_ws
# Clone this repository with --recurse-submodules before building.
# Local pinned sources and maintained patch replace moving-main network clones.
COPY . /ros_ws/src/rm_vision
RUN apt-get update && apt-get install -y --no-install-recommends git python3-colcon-common-extensions && \
    python3 src/rm_vision/scripts/prepare_dependencies.py && \
    rosdep update && rosdep install --from-paths src --ignore-src -r -y && \
    rm -rf /var/lib/apt/lists/*
RUN . /opt/ros/humble/setup.sh && \
    colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
RUN sed --in-place --expression '$isource "/ros_ws/install/setup.bash"' /ros_entrypoint.sh
