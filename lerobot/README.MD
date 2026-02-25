# ROS 2 Package for LeRobot SO-ARM101

LeRobot SO-ARM101 simulation and control package integrated into ROS 2 Humble.

## Prerequisites

Install required dependencies:

```bash
sudo apt-get install ros-humble-ros-gz
sudo apt install ros-humble-gz-ros2-control
sudo apt install ros-humble-ros2-controllers
sudo apt install ros-humble-moveit
```

If installation fails, try updating package sources:

```bash
wget http://fishros.com/install -O fishros && . fishros
```

## Quick Start

Choose one of the scenarios below to get started:

### 1. RViz Visualization Only

Visualize the LeRobot SO-ARM101 in RViz without simulation.

```bash
ros2 launch lerobot_description so101_display.launch.py
```

### 2. Gazebo Simulation with ROS 2 Control

Launch Gazebo simulation and control the gripper with ROS 2 Control.

**Terminal 1 - Gazebo:**
```bash
ros2 launch lerobot_description so101_gazebo.launch.py
```

**Terminal 2 - Controller:**
```bash
ros2 launch lerobot_controller so101_controller.launch.py
```

### 3. Full Stack: Gazebo + ROS 2 Control + MoveIt

Complete simulation with arm motion planning and gripper control.

**Terminal 1 - Gazebo:**
```bash
ros2 launch lerobot_description so101_gazebo.launch.py
```

**Terminal 2 - Controller:**
```bash
ros2 launch lerobot_controller so101_controller.launch.py
```

**Terminal 3 - MoveIt Planner:**
```bash
ros2 launch lerobot_moveit so101_moveit.launch.py
```

### 4. Joint Motion Demo (move_demo)

Control the robot arm joints via command line or launch file.

**Start first**

```bash
ros2 launch lerobot_controller so101_move_gazebo.launch.py
```

**Method 1: Run the node directly**

```bash
ros2 run lerobot_controller move_demo 0.2 0.3 1.0 0.5 0.8
```
The arguments correspond to joint 1~5 in order. Unspecified joints will use default values.

**Method 2: Use launch file with arguments**

```bash
ros2 launch lerobot_controller move_demo.launch.py joint1:=0.2 joint2:=0.3 joint3:=1.0 joint4:=0.5 joint5:=0.8
```
You can specify only some joints; unspecified joints will use the default values from the launch file.

