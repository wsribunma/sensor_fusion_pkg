FROM ros:jazzy-ros-base
SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-colcon-common-extensions \
    python3-pytest \
    ros-jazzy-sensor-msgs \
    ros-jazzy-std-msgs \
 && rm -rf /var/lib/apt/lists/*

 # Create workspace
ENV WS=/root/ros2_ws
WORKDIR ${WS}
RUN mkdir -p src

# Copy package into workspace
COPY . src/sensor_fusion_pkg

RUN source /opt/ros/jazzy/setup.bash && \
    colcon build --packages-select sensor_fusion_pkg

RUN echo "source /opt/ros/jazzy/setup.bash" >> /etc/profile && \
    echo "source /root/ros2_ws/install/setup.bash" >> /etc/profile

ENTRYPOINT ["/bin/bash", "-lc"]
CMD ["bash"]
