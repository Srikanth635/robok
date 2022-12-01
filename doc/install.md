Installation guide for RoboKudo Development

- Install Ubuntu 20.04
- Upgrade after install
- Reboot
- Install ROS Noetic. You can follow the whole first chapter from the official docs: http://wiki.ros.org/noetic/Installation/Ubuntu . Please install ros-noetic-desktop-full .
- In addition, install the following package to get `catkin build` functionality: `sudo apt-get install python3-catkin-tools`
- Install the following package for later: `sudo apt-get install ros-noetic-rqt-py-trees`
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
git clone --recurse-submodules git@gitlab.informatik.uni-bremen.de:robokudo/robokudo.git
```
If the git clone command does not work, please make sure that you have added SSH keys to your gitlab account: https://docs.gitlab.com/ee/user/ssh.html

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

IDE Setup
====
- Go to https://www.jetbrains.com/pycharm/download/#section=linux . Download the Professional Edition and extract it. Put the pycharm folder in your home directory. It should be in a path like /home/YOURUSERNAME/pycharm-2021.3.2/ (depending on the downloaded version)
- Create a symlink to the pycharm executable in your home (~/pycharm.sh) to start Pycharm. **Make sure to adjust the path to your pycharm folder**. The following is **just an example path**:
```
cd ~
ln -s ~/pycharm-professional-2021.2.3/pycharm-2021.2.3/bin/pycharm.sh
```
- Start Pycharm from a terminal with `~/pycharm.sh` where you have sourced your ROS workspace. This ensures that all the ROS paths are loaded properly.
```
source ~/robokudo_ws/devel/setup.bash
~/pycharm.sh
```

- The next step follow basically this tutorial from giskard: http://giskard.de/wiki:tutorials:pycharm
- Don't creata new project, but rather 'Open' the complete RoboKudo Workspace. i.e. /home/YOURUSERNAME/robokudo_ws/
- Go to File → Settings → Project: <folder you selected earlier> → Python interpreter
- Click on the little cog icon next to the Project Interpreter and select 'Add'. Create a new 'Virtualenv Environment' in /home/YOURUSERNAME/rk_venv . The BaseInterpreter can be left on the default (It should be the system python under /usr/bin/python3.X). **Activate 'Inherit global site-packages'.**
- Close the settings and go to 'Python Console' in the lower part of the Pycharm GUI. `import rospy` Should work there now. 
- In the project file explorer on the left, go to devel → lib → python3 → dist-packages. It should contain 'robokudo_msgs'. Rightclick the **dist-packages folder** → 'Mark directory as' → Sources Root . Check out the giskard tutorial above to see a screenshot of that. If the python3 folder doesn't exist, please make sure that you called  `catkin build` in the previous step after cloning RoboKudo.
- Mark the 'src' directory of robokudo also as 'Source'. Analogous to the previous step. The path should be robokudo_ws/src/robokudo/robokudo/src
- Install/update the pip dependencies for your virtual environment. In PyCharm, go to File → Settings → Project: <folder you selected earlier> → Project interpreter, and install the following packages:
```
pytest
open3d
numpy # atleast version 1.22.2 must be installed for numpy.typing
numba 
pymongo
```
- Note: The current list of dependencies is the requirements.txt file in the root folder of this repo.


Get data for development
===
Currently, we are working with the standard RoboSherlock tutorial bag file.
You can download it like this:
```
cd ~/Downloads/
wget http://robosherlock.org/_downloads/6cd3bff02fd0d7a3933348060faa42fc/test.bag
```

Start development
===
- Start PyCharm as explained above: Source your RoboKudo Workspace and start PyCharm with the shell script from the terminal:
```
source ~/robokudo_ws/devel/setup.bash # if you don't source it automatically in your .bashrc
~/pycharm.sh
```
- Open a new terminal and execute:
```
roscore
```
- Open a new terminal and execute:
```
rosbag play ~/Downloads/test.bag --loop
```
- Open a new terminal and execute (behaviour tree visualization):
```
rosrun rqt_py_trees rqt_py_trees
```
- In PyCharm, go to robokudo/robokudo/scripts/ and either 'run' or 'debug' main.py.
If you would like to specify a specific Analysis Engine you want to run, supply the _ae parameter to the run configuration. Example: `_ae=mydemo`

PyCharm Plugins
===
Just a list of PyCharm plugins that might be useful for development:
- Grep Console
- IdeaVim (for all the vim lovers)
- Line Profiler


Troubleshooting
===
- If you get an error like 'Import Error: No module named rospy' when you try to verify your installation, using the `import rospy` command in PyCharm's Python console, make sure that you have installed a supported PyCharm version, as version 2022.2.3 might not work properly. Download and use version 2021.1.4 from the [JetBrains website](https://www.jetbrains.com/pycharm/download/other.html) instead.
