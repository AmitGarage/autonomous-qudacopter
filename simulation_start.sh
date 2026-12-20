#!/bin/bash

# Simulation startup script for the ROS 2 + PX4 offboard workflow.
# This script prepares the simulation environment and launches the ROS 2
# nodes needed for mapping, localization, and autonomous control.
#
# High-level operations:
# 1. Clear previous startup logs.
# 2. Source the ROS 2 environment and move to the repository root.
# 3. Ensure the mission coordinate JSON file exists and initialize it.
# 4. Update ROS 2 node parameter files from the central simulation config.
# 5. Bridge LiDAR scan data from Gazebo into ROS 2.
# 6. Launch the traversal coordinate publisher, SLAM Toolbox, odometry
#    transformer, and offboard control stack.

# cd /home/amit-singh/Downloads/qudacopter/jMAVSim/PX4-Autopilot
# export PX4_GZ_MODEL_POSE="x,y,z,roll,pitch,yaw"
# export PX4_GZ_MODEL_POSE="0,0,0,0,0,-3.14"
# make px4_sitl gz_x500_lidar_2d_home > log/start_sim_script.log &

# sleep 5


rm -f /home/amit-singh/Downloads/qudacopter/autonomous-qudacopter/log/start_script.log

# Source the ROS 2 setup file
source /opt/ros/jazzy/setup.bash

# Go to required path
cd /home/amit-singh/Downloads/qudacopter/autonomous-qudacopter

# JSON file path
JSON_FILE="config/start_time_offboard_control.json"

# Ensure the mission coordinate file exists. If it does not, create an empty JSON object.
if [ ! -f "$JSON_FILE" ]; then
    echo "{}" > "$JSON_FILE"
fi

# Write the startup traversal coordinates into the JSON file.
# These values define the initial mission/waypoint data used by the offboard controller.
NEW_CONTENT='[
    [-6,8,-5]
]'

echo "$NEW_CONTENT" > "$JSON_FILE"

echo "JSON file updated successfully!"

# Update the ROS 2 package parameter YAML files using the central simulation settings.
python utils/update_yaml.py config/simulation_central.yaml

sleep 1

cd ros2_ws

# Start a bridge that forwards LaserScan messages from Gazebo into ROS 2.
# This enables the SLAM and perception nodes to consume LiDAR data.
ros2 run ros_gz_bridge parameter_bridge /scan@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan &
# ros2 run ros_gz_bridge parameter_bridge /world/home/model/x500_lidar_2d_0/link/link/sensor/lidar_2d_v2/scan@sensor_msg/msg/LaserScan@gz.msgs.LaserScan &

sleep 1

# For parallel processing
# export MAKEFLAGS=-j2
# echo $MAKEFLAGS

# colcon build --packages-select custom_msgs --symlink-install --parallel-workers 2
# colcon build --packages-select px4_msgs --symlink-install --parallel-workers 2
# colcon build --packages-select px4_ros_com --symlink-install --parallel-workers 2
# colcon build --packages-select sllidar_ros2 --symlink-install --parallel-workers 2
# colcon build --packages-select slam_toolbox --symlink-install --parallel-workers 2
# colcon build --packages-select offboard traverse_coordinates --symlink-install --parallel-workers 2
# colcon build --packages-select odometry_transformer --symlink-install --parallel-workers 2
# source install/local_setup.bash

# ros2 launch odometry_transformer odometry_transform.launch.py

# ros2 launch sllidar_ros2 sllidar_c1_launch.py

# ros2 launch slam_toolbox online_async_launch.py use_sim_time:=True

# Second ROS 2 Python command

# ros2 launch rf2o_laser_odometry rf2o_laser_odometry.launch.py > ../log/start_script.log &

# sleep 2

ros2 launch traverse_coordinates coordinates_publisher.launch.py >> ../log/start_script.log &

sleep 5

ros2 launch slam_toolbox online_async_launch.py >> ../log/start_script.log &

sleep 5

ros2 launch odometry_transformer odometry_transform.launch.py >> ../log/start_script.log &

# ros2 run rviz2 rviz2 &

sleep 5

# ros2 launch offboard offboard_control_traverse.launch.py &
ros2 launch offboard offboard_control.launch.py &