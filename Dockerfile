FROM osrf/ros:jazzy-desktop-full-noble

SHELL ["/bin/bash", "-c"]

RUN apt update && apt install -y \
    git \
    ros-jazzy-py-trees \
    ros-jazzy-py-trees-ros \
    ros-jazzy-py-trees-ros-viewer \
    ros-dev-tools \
    python3-pip \
    python3-venv \
    python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*

COPY requirements.txt /robokudo_ws/src/

WORKDIR /robokudo_ws

RUN source /opt/ros/jazzy/setup.bash \
    && python3 -m venv --system-site-packages /venv \
    && source /venv/bin/activate \
    && python3 -m pip install --no-cache-dir -r /robokudo_ws/src/requirements.txt \
    && rm /robokudo_ws/src/requirements.txt

RUN git clone --recurse-submodules -b ros2_jazzy https://gitlab.informatik.uni-bremen.de/robokudo/robokudo.git /robokudo_ws/src/robokudo

RUN source /opt/ros/jazzy/setup.bash \
    && source /venv/bin/activate \
    && python3 -m colcon build --symlink-install \
    && echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc \
    && echo "source /robokudo_ws/install/setup.bash" >> ~/.bashrc \
    && echo "source /venv/bin/activate" >> ~/.bashrc
