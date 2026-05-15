# ROS2 FR3 Robot Control - Essential Commands

## Setup & Environment
```bash
# Source ROS2 Humble
source /opt/ros/humble/setup.bash

# Source workspace
source /home/abhirami/pp_ws/install/setup.bash

# Combined (typical starting point)
source /opt/ros/humble/setup.bash && source /home/abhirami/pp_ws/install/setup.bash
```

## Build Commands
```bash
# Build all packages
cd /home/abhirami/pp_ws && colcon build --symlink-install

# Build only robot_control_app
cd /home/abhirami/pp_ws && colcon build --packages-select robot_control_app --symlink-install

# Build with verbose output
cd /home/abhirami/pp_ws && colcon build --packages-select robot_control_app --symlink-install --event-handlers console_direct+

# Clean build (remove build/install artifacts)
cd /home/abhirami/pp_ws && rm -rf build install && colcon build --symlink-install
```

## Process Management
```bash
# Kill all ROS processes (clean slate)
pkill -f 'move_group|ros2_control_node|keyboard_control_node|rviz2|ros2'

# Kill specific processes
pkill -f keyboard_control_node
pkill -f ros2_control_node
pkill -f rviz2

# List all ROS processes
ps aux | grep ros2
```

## Launch & Runtime
```bash
# Launch MoveIt demo (controllers + move_group + RViz)
source /opt/ros/humble/setup.bash && source /home/abhirami/pp_ws/install/setup.bash && \
ros2 launch moveit_config demo.launch.py

# Run keyboard teleop node
source /opt/ros/humble/setup.bash && source /home/abhirami/pp_ws/install/setup.bash && \
ros2 run robot_control_app keyboard_control_node

# Run keyboard teleop in another terminal (after demo.launch.py is running)
source /opt/ros/humble/setup.bash && source /home/abhirami/pp_ws/install/setup.bash && \
ros2 run robot_control_app keyboard_control_node
```

## Diagnostic & Inspection Commands
```bash
# List all ROS nodes
ros2 node list

# List all ROS topics
ros2 topic list

# List all ROS services
ros2 service list

# List all ROS actions
ros2 action list

# Show details about a topic
ros2 topic info /joint_states
ros2 topic info /arm_controller/follow_joint_trajectory

# Echo joint states (one snapshot)
ros2 topic echo /joint_states --once

# Echo joint states (continuous, 10 messages)
ros2 topic echo /joint_states --rate 10

# Echo controller state
ros2 topic echo /arm_controller/state --once

# Check controller status
ros2 control list_controllers

# Check controller types
ros2 control list_controller_types

# Get node info
ros2 node info /move_group
ros2 node info /keyboard_teleop
```

## Debugging & Verification
```bash
# Check combined diagnostics (all in one)
source /opt/ros/humble/setup.bash && source /home/abhirami/pp_ws/install/setup.bash && (
  echo '--- ROS Nodes ---' && ros2 node list && 
  echo -e '\n--- ROS Actions ---' && ros2 action list && 
  echo -e '\n--- ROS Topics ---' && ros2 topic list && 
  echo -e '\n--- Joint States ---' && ros2 topic echo /joint_states --once && 
  echo -e '\n--- Controllers ---' && ros2 control list_controllers
)

# Check if arm_controller is active
ros2 control list_controllers | grep arm_controller

# Verify FollowJointTrajectory action server exists
ros2 action list | grep follow_joint_trajectory

# Check ROS graph (visual node/topic connections)
ros2 run rqt_graph rqt_graph

# Monitor logs in real-time
ros2 topic echo /rosout
```

## Build & Run Combined (Quick Start)
```bash
# Build + Run MoveIt demo (terminal 1)
cd /home/abhirami/pp_ws && \
source /opt/ros/humble/setup.bash && \
colcon build --packages-select robot_control_app --symlink-install && \
source install/setup.bash && \
ros2 launch moveit_config demo.launch.py

# Run teleop (terminal 2, after demo is ready)
source /opt/ros/humble/setup.bash && \
source /home/abhirami/pp_ws/install/setup.bash && \
ros2 run robot_control_app keyboard_control_node
```

## Common Workflows

### Full System Restart
```bash
# Terminal 1: Kill everything
pkill -f 'move_group|ros2_control_node|keyboard_control_node|rviz2'
sleep 2

# Terminal 1: Build + Launch
cd /home/abhirami/pp_ws && \
source /opt/ros/humble/setup.bash && \
colcon build --packages-select robot_control_app --symlink-install && \
source install/setup.bash && \
ros2 launch moveit_config demo.launch.py

# Terminal 2: Run teleop (wait 5 sec for demo to fully initialize)
sleep 5 && \
source /opt/ros/humble/setup.bash && \
source /home/abhirami/pp_ws/install/setup.bash && \
ros2 run robot_control_app keyboard_control_node
```

### Verify Motion After Keypress
```bash
# Terminal 1: Run teleop
source /opt/ros/humble/setup.bash && source /home/abhirami/pp_ws/install/setup.bash && \
ros2 run robot_control_app keyboard_control_node

# Terminal 2: Monitor joint states in real-time
source /opt/ros/humble/setup.bash && source /home/abhirami/pp_ws/install/setup.bash && \
ros2 topic echo /joint_states --rate 10
```

## File Paths
```
Workspace root:     /home/abhirami/pp_ws
Source code:        /home/abhirami/pp_ws/src/robot_control_app
Teleop node:        /home/abhirami/pp_ws/src/robot_control_app/robot_control_app/keyboard_control_node.py
MoveIt config:      /home/abhirami/pp_ws/src/moveit_config
Install dir:        /home/abhirami/pp_ws/install
Build dir:          /home/abhirami/pp_ws/build
Logs dir:           /home/abhirami/pp_ws/log
```
