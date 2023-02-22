FROM osrf/ros:noetic-desktop-full
SHELL ["/bin/bash", "-c"]
RUN apt-get update && apt-get install -y \
    python3-tk \
    python3-pip \
    python3-catkin-tools \
    python3-catkin-pkg \
    python3-rosdep \
    python3-wstool \
    ros-noetic-rqt-py-trees \
    ros-noetic-ddynamic-reconfigure-python \
    ros-noetic-py-trees-ros \
    git \
    ros-noetic-cv-bridge \
    ros-noetic-tf \
    libgl1 \
    libgomp1 \
    && rm -rf /var/lib/apt/lists/* # Cleanup apt cache & reduce image size \
RUN mkdir -p /robokudo_ws/src
WORKDIR /robokudo_ws/src
RUN git clone --recurse-submodules https://gitlab.informatik.uni-bremen.de/robokudo/robokudo.git
WORKDIR /robokudo_ws
RUN catkin config --extend /opt/ros/noetic
RUN catkin build
RUN python3 -m pip install --upgrade pip
RUN pip install --requirement /robokudo_ws/src/robokudo/requirements.txt --user
RUN echo "source /robokudo_ws/devel/setup.bash" >> ~/.bashrc
