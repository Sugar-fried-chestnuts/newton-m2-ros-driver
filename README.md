# newton-m2-ros-driver

Serial driver and ROS package for the Integrated Navigation GNSS/IMU output (GPFPD/GTIMU).

## Overview

This repository contains a ROS (catkin) package `integrated_navigation` that parses GPFPD/GTIMU ASCII sentences from a serial device and publishes them as ROS topics.

Contents:
- src/integrated_navigation: package source
- launch/: launch files
- config/: runtime configuration
- scripts/integrated_navigation_node.py: main Python node

## Requirements

- ROS (tested with ROS Noetic)
- catkin build tools (catkin_make or catkin build)
- Python 3

## Build

From the workspace root:

```bash
catkin_make
source devel/setup.bash
```

## Run

Start the provided launch file (adjust serial device in config if necessary):

```bash
roslaunch integrated_navigation integrated_navigation.launch
```

Or run the node directly (after sourcing the workspace):

```bash
rosrun integrated_navigation integrated_navigation_node.py
```

## Messages

Custom messages are defined in `msg/`:
- GPFPD.msg
- GTIMU.msg

## License

The package declares an MIT license in `package.xml`.

## Contributing

Feel free to open issues or pull requests. For changes to message definitions, remember to re-run `catkin_make` so generated code is updated.

---
Automated README created by assistant.
