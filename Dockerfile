# Builds the package and runs its tests. RViz is left out, because a container has no screen.
FROM ros:jazzy
SHELL ["/bin/bash", "-c"]
WORKDIR /workspace
COPY package.xml .
RUN apt-get update \
    && rosdep update \
    && rosdep install --from-paths . --ignore-src -y --skip-keys rviz2 \
    && rm -rf /var/lib/apt/lists/*
COPY . .
RUN source /opt/ros/jazzy/setup.bash \
    && colcon build \
    && colcon test --return-code-on-test-failure --event-handlers console_direct+ \
    && python3 -m unittest discover tests
CMD ["bash", "-c", "source install/setup.bash && ros2 launch lidar_object_detection demo.launch.py drive:=/drive rviz:=false"]
