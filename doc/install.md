Installation guide for RoboKudo Development

- Install Ubuntu 20.04
- Upgrade after install
- Reboot
- Install ROS Noetic. You can follow the whole first chapter from the official docs: http://wiki.ros.org/noetic/Installation/Ubuntu . Please install ros-noetic-desktop-full .
- In addition, install the following package to get `catkin build` functionality: `sudo apt-get install python3-catkin-tools`
- Create a ROS workspace called ``robokudo_ws`` for RK development:
```
source /opt/ros/noetic/setup.bash
mkdir -p ~/robokudo_ws/src
cd ~/robokudo_ws/
catkin build
source ~/robokudo_ws/devel/setup.bash
```
- Clone the RoboKudo repo to your workspace:
```
cd ~/robokudo_ws/src/
git clone git@gitlab.informatik.uni-bremen.de:pmania/robokudo.git
```
- Install the dependencies of RoboKudo:
```
cd ~/robokudo_ws/src/robokudo/
rosdep install --from-path . --ignore-src
```
- Build the Workspace again to get RK components compiled
and source workspace:
```
catkin build
source ~/robokudo_ws/devel/setup.bash
```
