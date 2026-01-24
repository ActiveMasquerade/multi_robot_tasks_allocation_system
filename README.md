# Multi-Robot Task Allocation and Execution System

This project implements a ROS 2–based multi-robot task allocation and execution framework, designed to coordinate multiple mobile robots performing navigation tasks in a shared environment.

The system enables robots to receive high-level, abstract tasks (e.g. navigating from one terminal to another), autonomously execute them using Nav2, and return to predefined idle locations upon completion.

---
## System Overview

The system follows a centralized task allocation and distributed execution architecture:

- A single **Task Manager** node handles task validation, allocation, and global state tracking.
- Each robot runs its own **Task Executor** node (namespaced) responsible for resolving abstract tasks into navigation goals and interfacing with Nav2.
- A shared **Location Registry** node provides consistent spatial information about terminals and idle locations.

This separation allows the system to scale to multiple robots while keeping task logic centralized and execution robot-specific.

---
## Installation and  Use

while in your ros2 workspace
```
mkdir -p src && cd src
git clone
cd ..
colcon build
source install/setup.bash

```

Usage:
first run the simulation and ready the robots
```
ros2 launch fleet_launch gazebo_multi_nav2_world.launch.py
```
then in a separate terninal 
```
ros2 launch fleet_launch task_manager.launch.py
```
then in terminal 3-6 (this node provides a lot or logging and thus is helpful to have as standalone run)
```
ros2 run fleet_management task_executor --ros-args -r __ns:=robotx
```
replace x with 1,2,3,4



## Nodes

### 1. Task Manager

**Role:**  
Central authority responsible for handling incoming tasks and coordinating robots.

**Responsibilities:**
- Validate incoming task requests
- Track robot availability and state
- Track terminal occupancy and usage
- Allocate tasks to appropriate robots
- Dispatch tasks to robot-specific executors

The Task Manager does **not** handle navigation directly.



### 2. Task Executor (per robot)

**Role:**  
Robot-local node responsible for executing assigned tasks.

**Responsibilities:**
- Receive abstract task assignments (e.g. `terminal_1 → terminal_4`)
- Query the Location Registry to resolve terminal and idle coordinates
- Send navigation goals to Nav2
- Monitor task execution status
- Automatically send the robot to its idle location after task completion

Each robot runs its own Task Executor in a separate ROS 2 namespace.



### 3. Location Registry

**Role:**  
Centralized source of truth for spatial locations used by the system.

**Responsibilities:**
- Store terminal locations
- Store idle locations
- Serve location data to Task Manager and Task Executors

This prevents hardcoding coordinates across multiple nodes and ensures consistency.



## Task Flow

1. A task request is sent to the Task Manager (e.g. move from `terminal_1` to `terminal_4`)
2. The Task Manager:
   - Validates the task
   - Selects an available robot
   - Assigns the task to the robot’s Task Executor
3. The Task Executor:
   - Resolves terminal names into coordinates using the Location Registry
   - Sends navigation goals to Nav2
4. Upon completion:
   - The robot automatically navigates to its designated idle location
   - The Task Manager updates robot and terminal states



## Features

- Centralized task allocation with distributed execution
- Namespaced multi-robot support
- Abstract task representation (terminal-to-terminal)
- Automatic idle behavior after task completion
- Scalable architecture for adding more robots
- Designed for simulation-based validation with Gazebo



## Simulation Environment

The system is designed and tested using:
- **Gazebo** for simulation
- **Nav2** for autonomous navigation
- Custom environments with terminals, idle spots, and navigation constraints



## Requirements

- ROS 2 (tested with Humble)
- Nav2
- Gazebo (Classic)
- TurtleBot3 (or equivalent mobile robot model)



## TODOS

- [] Add simulation video to README.md
- [] Support for task prioritization
- [] Improved robot selection strategies
- [] Failure recovery and task reassignment
- [] Integration with perception-based task triggering
- [] Real-world deployment on physical robots



## Notes

This project was built as a learning-focused exploration of multi-robot system design and task coordination in ROS 2. Emphasis was placed on system architecture, modularity, and scalability rather than hardware-specific optimizations.

---
