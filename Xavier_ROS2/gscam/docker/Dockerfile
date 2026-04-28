# =============================================================================
# Dockerfile for gscam ROS2 - RTSP Camera Driver
# Jetson Xavier (L4T R35.6, CUDA 11.4, ROS2 Humble)
# =============================================================================
# Builds gscam inside the container so other containers can subscribe
# to the published image topics via ROS2 DDS (host network).
# =============================================================================

FROM bulldog01_ros2:latest

# Prevent interactive prompts
ENV DEBIAN_FRONTEND=noninteractive
ENV TZ=Asia/Ho_Chi_Minh

# ---------- GStreamer + NVIDIA HW accel ----------
RUN apt-get update && apt-get install -y \
    libgstreamer1.0-dev \
    libgstreamer-plugins-base1.0-dev \
    gstreamer1.0-plugins-base \
    gstreamer1.0-plugins-good \
    gstreamer1.0-plugins-bad \
    gstreamer1.0-plugins-ugly \
    gstreamer1.0-libav \
    gstreamer1.0-tools \
    gstreamer1.0-x \
    gstreamer1.0-gl \
    # ROS2 build deps for gscam
    ros-humble-image-transport \
    ros-humble-image-transport-plugins \
    ros-humble-camera-calibration-parsers \
    ros-humble-camera-info-manager \
    && rm -rf /var/lib/apt/lists/*

# ---------- Build gscam ----------
WORKDIR /gscam_ws
COPY . src/gscam/

RUN /bin/bash -c "\
    source /opt/ros/humble/setup.bash && \
    cd /gscam_ws && \
    colcon build --packages-select gscam --symlink-install \
"

# ---------- Environment ----------
ENV ROS_DOMAIN_ID=0
ENV RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ENV GST_DEBUG=2

RUN echo "source /opt/ros/humble/setup.bash"        >> /root/.bashrc && \
    echo "source /gscam_ws/install/setup.bash"       >> /root/.bashrc && \
    echo "export ROS_DOMAIN_ID=0"                    >> /root/.bashrc && \
    echo "export RMW_IMPLEMENTATION=rmw_fastrtps_cpp" >> /root/.bashrc

# ---------- Default: launch front camera ----------
CMD ["/bin/bash", "-c", "source /gscam_ws/install/setup.bash && ros2 launch gscam front_camera.launch.py"]
