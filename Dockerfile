FROM ros:rolling-ros-base
ARG NAV2_REVISION=cff4049df5eeb005e036c0504b74f5d2668aeb27
SHELL ["/bin/bash","-ec"]
WORKDIR /bench
RUN apt-get update && apt-get install -y --no-install-recommends curl python3-colcon-common-extensions build-essential cmake \
    && mkdir -p src/navigation2 \
    && curl --fail --location --retry 3 "https://codeload.github.com/ros-navigation/navigation2/tar.gz/${NAV2_REVISION}" -o /tmp/nav2.tar.gz \
    && tar -xzf /tmp/nav2.tar.gz --strip-components=1 -C src/navigation2 \
    && source /opt/ros/rolling/setup.bash && rosdep update \
    && rosdep install -y --ignore-src --from-paths $(colcon list --packages-up-to nav2_mppi_controller --paths-only)
ENV CMAKE_BUILD_PARALLEL_LEVEL=3 MAKEFLAGS=-j3
RUN source /opt/ros/rolling/setup.bash && colcon build --packages-up-to nav2_mppi_controller --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
ENV BUILD_DIR=/tmp/build RESULT_DIR=/results NAV2_SRC=/bench/src/navigation2
ENTRYPOINT ["bash","-ec","source /bench/install/setup.bash; exec bash /suite/run.sh \"$@\"","benchmark"]
