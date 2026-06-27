FROM ros:humble-ros-base

RUN useradd -u 1000 -d /home/bawars -m bawars

RUN apt-get update \
	&& apt-get install -y sudo wget git neovim \
	&& echo bawars ALL=\(root\) NOPASSWD:ALL > /etc/sudoers.d/bawars \
	&& chmod 0440 /etc/sudoers.d/bawars \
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


USER bawars
ENV USER=bawars
ENV HOME=/home/bawars

RUN git clone -b v1.17.0 https://github.com/PX4/PX4-Autopilot.git --recursive /home/bawars/PX4-Autopilot \
        && DEBIAN_FRONTEND=noninteractive bash /home/bawars/PX4-Autopilot/Tools/setup/ubuntu.sh --no-nuttx

RUN echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
RUN echo "[ -f /ros2_ws/install/setup.bash ] && source /ros2_ws/install/setup.bash" >> ~/.bashrc
