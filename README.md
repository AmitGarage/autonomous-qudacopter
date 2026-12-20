# Autonomous Quadcopter

This repository contains the software setup for running an autonomous quadcopter stack using ROS 2 and PX4. The main goal is to start a PX4 simulation or hardware runtime, connect it to ROS 2 nodes, and launch the offboard control and mapping pipeline required for autonomous navigation.

## Project purpose

The system is designed to:
- start a PX4 flight simulator or hardware interface,
- bridge PX4 messages into ROS 2,
- run localization and mapping components,
- publish traversal coordinates and offboard commands,
- and log the generated data for later analysis.

## Main entry point

The startup flow begins in [local_start_up.sh](local_start_up.sh).

This script is the top-level launcher for the local simulation workflow. It opens multiple terminals and starts the system in stages:

1. It launches the PX4 simulator in Terminal 1.
2. It waits until PX4 reports that startup completed successfully.
3. It starts the Micro XRCE agent in Terminal 2 to connect PX4 and ROS 2.
4. It waits for the DDS client connection to appear.
5. It starts the ROS 2 side of the system by calling [simulation_start.sh](simulation_start.sh) from Terminal 3.

## What the main script does

The file [local_start_up.sh](local_start_up.sh) performs the following tasks:
- defines a helper function named launch_terminal to open new terminal sessions,
- clears old log files in the log folder,
- launches the PX4 simulation,
- waits for key startup messages before moving to the next step,
- launches the ROS 2 bridge and mission-related nodes,
- and provides a simple way to stop all started processes.

### Important function in the script

The function launch_terminal is the core helper used throughout the script. It:
- runs a shell command in a new terminal,
- starts a new process group,
- and stores the process group ID so the script can stop everything later.

## Script-by-script overview

### [local_start_up.sh](local_start_up.sh)
This is the main launcher for the local simulation workflow.

Why it exists:
- it orchestrates the full startup sequence,
- it reduces the need to manually open several terminals,
- and it ensures the simulator, middleware, and ROS 2 nodes start in the correct order.

### [simulation_start.sh](simulation_start.sh)
This script prepares and launches the ROS 2 side of the system for simulation.

What it does:
- clears the previous start log,
- updates the mission coordinate file,
- updates ROS 2 node parameters from the simulation config,
- starts a Gazebo bridge for LiDAR scans,
- launches the traversal coordinate publisher,
- launches SLAM Toolbox,
- launches the odometry transformer,
- and starts the offboard control node.

Why it exists:
- it makes the ROS 2 stack ready for the PX4 simulation and offboard control logic.

### [raspberrypi_start.sh](raspberrypi_start.sh)
This script is the hardware-oriented version of the startup flow for a Raspberry Pi deployment.

What it does:
- updates the mission coordinate file,
- updates parameters from the Raspberry Pi config,
- starts the LiDAR driver,
- launches the traversal coordinate publisher,
- launches the odometry transformer,
- launches SLAM Toolbox,
- and starts the offboard control launch file.

Why it exists:
- it provides the same startup logic for the real hardware target instead of simulation.

## Configuration files

### [config/simulation_central.yaml](config/simulation_central.yaml)
This file holds the central parameter values for the simulation setup.

It controls settings such as:
- frame IDs,
- scan topics,
- odometry topics,
- and offboard control parameters.

### [config/raspberrypi_central.yaml](config/raspberrypi_central.yaml)
This file contains the hardware-specific parameter set used by the Raspberry Pi version of the startup flow.

### [config/start_time_offboard_control.json](config/start_time_offboard_control.json)
This JSON file stores the coordinates or mission points that the offboard controller uses at startup.

It is important because it defines where the vehicle should begin its planned traversal or offboard movement.

## Helper script

### [utils/update_yaml.py](utils/update_yaml.py)
This Python script updates the parameter YAML files inside the ROS 2 workspace based on the central configuration files.

Why it exists:
- it avoids manually editing many configuration files,
- and it keeps the runtime parameters synchronized with the central config.

## Runtime flow summary

When the system is started through [local_start_up.sh](local_start_up.sh), the overall operation is:

1. Start PX4 simulation.
2. Connect PX4 to ROS 2 through the Micro XRCE agent.
3. Load the mission coordinates.
4. Update the ROS 2 node parameters.
5. Start the LiDAR bridge and perception stack.
6. Start the localization and mapping pipeline.
7. Start offboard control for autonomous flight behavior.

## What each launch call does

Below is a brief explanation of the main commands started by the startup scripts:

- [local_start_up.sh](local_start_up.sh): the main entry script that opens terminals, starts the PX4 simulator, starts the Micro XRCE agent, and then launches the ROS 2 side of the system.
- [simulation_start.sh](simulation_start.sh): prepares the simulation environment, writes mission coordinates, updates parameter files, bridges LiDAR data into ROS 2, and launches the mapping and offboard control nodes.
- [raspberrypi_start.sh](raspberrypi_start.sh): performs the same preparation steps for a Raspberry Pi hardware setup, including launching the LiDAR driver and the ROS 2 autonomy stack.
- ros2 run ros_gz_bridge parameter_bridge ...: connects Gazebo/LiDAR messages into ROS 2 so the perception and mapping nodes can use the scan data.
- ros2 launch traverse_coordinates coordinates_publisher.launch.py: starts the node that publishes traversal or waypoint coordinates for the mission.
- ros2 launch slam_toolbox online_async_launch.py: starts the SLAM node that builds or updates the map from incoming scan data.
- ros2 launch odometry_transformer odometry_transform.launch.py: starts the node that transforms and republishes odometry data into the frame convention expected by the stack.
- ros2 launch offboard offboard_control.launch.py: starts the autonomous offboard control logic that drives the vehicle behavior.

## How to run it

From the repository root, run:

```bash
chmod +x local_start_up.sh
./local_start_up.sh
```

When the script is running, type e at the prompt if you want to stop all spawned processes.

## Notes

- The scripts use absolute paths, so they are best used in the current workspace layout.
- The startup sequence depends on ROS 2, PX4, and the relevant workspace packages being installed and built correctly.
- Logs are written under the log folder so you can inspect startup behavior if something fails.
