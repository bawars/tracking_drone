# pinned so every machine builds on the same base image
FROM ros:humble-ros-base@sha256:a18afd4a42ad603579d03b9012385dfeaf2e848423f0a6c41699766e7849c86c

SHELL ["/bin/bash", "-c"]

# match the host user so the mounted ros2_ws stays writable: --build-arg USER_UID=$(id -u)
ARG USER_UID=1000
RUN useradd -u ${USER_UID} -d /home/bawars -m bawars

RUN apt-get update \
	&& apt-get install -y sudo wget git neovim \
	&& echo bawars ALL=\(root\) NOPASSWD:ALL > /etc/sudoers.d/bawars \
	&& chmod 0440 /etc/sudoers.d/bawars \
	&& rm -rf /var/lib/apt/lists/*


RUN apt-get update \
    && apt-get install -y curl lsb-release gnupg ca-certificates \
    && curl -fsSL https://packages.osrfoundation.org/gazebo.gpg \
        -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
        > /etc/apt/sources.list.d/gazebo-stable.list \
    && apt-get update \
    && apt-get install -y ros-humble-ros-gzharmonic \
    && apt-get install -y ros-humble-rqt-image-view \
    && rm -rf /var/lib/apt/lists/*



RUN git clone -b v2.4.3 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git /tmp/micro-xrce \
	&& cd /tmp/micro-xrce \
	&& mkdir build \
	&& cd build \
	&& cmake .. \
	&& make \
	&& sudo make install \
	&& sudo ldconfig /usr/local/lib \
	&& cd / \
	&& rm -rf /tmp/micro-xrce

RUN mkdir -p /ros2_ws/src && chown -R bawars:bawars /ros2_ws

RUN mkdir -p /opt/ros2_deps/src && chown -R bawars:bawars /opt/

USER bawars
ENV USER=bawars
ENV HOME=/home/bawars

RUN git clone -b v1.17.0 https://github.com/PX4/PX4-Autopilot.git --recursive /home/bawars/PX4-Autopilot \
        && DEBIAN_FRONTEND=noninteractive bash /home/bawars/PX4-Autopilot/Tools/setup/ubuntu.sh --no-nuttx
        
        
COPY docker/patches/px4-oakd-optical-frame.patch /tmp/px4-oakd-optical-frame.patch

RUN git -C /home/bawars/PX4-Autopilot apply \
    /tmp/px4-oakd-optical-frame.patch
        

RUN echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc \
    && echo "[ -f /opt/ros2_deps/install/setup.bash ] && source /opt/ros2_deps/install/setup.bash" >> ~/.bashrc \
    && echo "[ -f /ros2_ws/install/setup.bash ] && source /ros2_ws/install/setup.bash" >> ~/.bashrc \
    && echo "alias cb='cd /ros2_ws && colcon build && source /ros2_ws/install/setup.bash'" >> ~/.bashrc

# release/1.17 moves, so pin the commit
RUN git clone -b release/1.17 https://github.com/PX4/px4_msgs.git --recursive /opt/ros2_deps/src/px4_msgs \
    && git -C /opt/ros2_deps/src/px4_msgs checkout 86d8239e962f6939e05c3737784f60c02fa884db

WORKDIR /opt/ros2_deps

RUN . /opt/ros/humble/setup.bash && colcon build


RUN pip uninstall -y numpy


# person detector: torch built for CUDA 12.1 (driver 535 supports up to 12.2);
# numpy below 2 because ROS Humble's cv_bridge was built against numpy 1.x
RUN python3 -m pip install --user --no-cache-dir \
        torch==2.5.1 torchvision==0.20.1 "numpy<2" \
        --index-url https://download.pytorch.org/whl/cu121 \
    && python3 -m pip install --user --no-cache-dir \
        "numpy<2" "opencv-python<4.12" ultralytics==8.4.193 \
    && python3 -c "from ultralytics import settings; settings.update(sync=False)"

# pretrained person model, kept in the image
RUN mkdir -p /opt/models \
    && wget -q -O /opt/models/yolo11n.pt \
        https://github.com/ultralytics/assets/releases/download/v8.3.0/yolo11n.pt


# tilt camera 30deg down for higher altitude runs
COPY docker/patches/px4-x500-camera-tilt.patch /tmp/px4-x500-camera-tilt.patch
RUN git -C /home/bawars/PX4-Autopilot apply /tmp/px4-x500-camera-tilt.patch

# gz magnetometer in the body frame and in tesla (gz-sim #2460), so pitch no longer turns the heading
COPY docker/patches/px4-gz-magnetometer.patch /tmp/px4-gz-magnetometer.patch
RUN git -C /home/bawars/PX4-Autopilot apply /tmp/px4-gz-magnetometer.patch
