# Not ready for production yet

FROM ros:noetic
RUN apt update && apt upgrade -y
RUN apt install -y python3-catkin-tools python3-catkin-pkg python3-rosdep python3-wstool ros-noetic-rqt-py-trees apt-utils curl python3-pip
CMD source /opt/ros/noetic/setup.bash
RUN mkdir -p /home/catkin_ws/python_src
WORKDIR /robokudo_ws/
CMD catkin build
CMD source ~/robokudo_ws/devel/setup.bash
WORKDIR /robokudo_ws/src/
RUN ln -s /builds/robokudo/robokudo
RUN rosdep install -y --from-path . --ignore-src
WORKDIR /robokudo_ws/src/robokudo
COPY requirements.txt /tmp/requirements.txt
RUN python3 -m pip install --upgrade pip -r /tmp/requirements.txt  #issue: open3d=0.15.2 makes error; works with 0.13.0
CMD source ~/robokudo_ws/devel/setup.bash
RUN echo "source ~/rk_venv/bin/activate"
CMD rosrun robokudo main.py
CMD roscd robokudo/test
CMD python -m pytest
CMD ["echo", "ros-image running perfectly"]
