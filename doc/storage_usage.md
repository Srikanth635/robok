How to use the Storage Interface
====

Instead of reading data directly from the robot or from bag files, it's also possible to retrieve them from a database.
This is usually faster for development.
We use MongoDB as our database system.

Prerequisites
====
Make sure to install MongoDB on your machine.
On Ubuntu, this can be done with:
```bash
  sudo apt install mongodb
```

Storing data
====
The idea is as follows:
- Start RK with the storage AE
- Wait until it fully initialized
- Run the bag file you want to store in the DB. Or get data from a real robot.
- Close RK

```bash
roscore
rosrun robokudo main.py _ae=storage # wait until initialized
# Get some sensor data. In this example, from a ros bag
rosbag play test.bag
```
When the data is captured, close RK.

Reading data from the database
====
Simply use any Analysis Engine (robokudo/descriptors/analysis_engines) and set it to use a Storage Interface in the Collection Reader.

Example:
```bash
rosrun robokudo main.py _ae=demo_from_storage
```
