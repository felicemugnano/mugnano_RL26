# Robotics Lab 2026 - Exam Project: Humanoid G1 of Unitree
### Overview

This repository contains the scripts and packages required to control the **Unitree G1 humanoid robot**. The robot model is available at the following link:

https://www.urdfhub.com/robots/unitree-g1

In particular, this repository includes three self-developed ROS 2 packages:

1. `g1_description`
2. `pinocchio_controller`
3. `g1_msgs_for_walk`

Together, these packages implement the robot's control architecture, ranging from low-level control to high-level planning and decision-making. The overall system enables the robot to navigate a given environment and perform object-grasping tasks.

To support the proposed architecture, several additional dependencies have been included in the Dockerfile compared to the standard ROS 2 configuration.

Among these dependencies, **ProxSuite** is used to solve the Quadratic Programming (QP) and Model Predictive Control (MPC) optimization problems involved in the high-level controller, while **Pinocchio** is used as the robot modelling and kinematics library, instead of the more traditional `KDL` implementation.

The choice of Pinocchio is motivated by the robot's kinematic structure, which includes multiple kinematic chains originating from the pelvis, together with a floating base. Pinocchio provides efficient tools for modelling and computing the kinematic and dynamic quantities required to implement the whole-body control architecture.

**For this reason, it is strongly recommended to rebuild the Docker container** if an existing container image was created using an older version of the repository or does not include the required dependencies. This ensures that all packages and libraries specified in the Dockerfile are correctly installed and available.

### Prerequisites
To download and set up the Docker scripts, follow these three steps:

1) Clone the repository:
```sh
git clone https://github.com/felicemugnano/mugnano_RL26
```

2) Navigate into the repository folder and make the script files executable:
```sh
cd mugnano_RL26/docker_scripts
chmod +x *.sh
```

3) Create the Docker image:
```sh
./docker_build_image.sh <IMAGE_NAME>
```
*Replace `<IMAGE_NAME>` with the name you want to assign to your Docker image.*




### Running the Container
Once the build is successful, you can run the container. Depending on your current folder structure, execute the script from the main directory:

```sh
./docker_scripts/docker_run_container.sh
```
Or, if you are already inside the folder containing the script:
```sh
./docker_run_container.sh
```

The script will prompt you for three inputs:
1. **Image Name**: Select the Docker image you created during the build process.
2. **Container Name**: Choose any name you prefer for your new container.
3. **Shared Folder Path**: Specify the path to the src directory containing the developed ROS 2 packages.
   * *Necessary path:* `<path to the folder where repository was downloaded>/mugnano_RL26/src`

### Testing the Installation
After running the container, you can verify that the environment is working correctly by checking the ROS 2 distribution:

```sh
echo $ROS_DISTRO
```
If the output is `humble`, the image has been built successfully.

To further verify the installation, you can list the available ROS 2 packages:
```sh
ros2 pkg list
```

### BEFORE STARTING
```diff
-Since the simulation is computationally intensive, closing a complete simulation run may take some time.

-Please make sure that all nodes and topics are properly terminated before starting a new simulation.

-If something goes wrong when launching another simulation, close all running processes in the various terminals and then execute the following commands:
```

```sh
pkill -9 -f "ign gazebo"
ros2 daemon stop
```



### The First Run: Keyboard Teleoperation

Once the packages have been placed in the `src` directory of the ROS 2 workspace (i.e. `~/ros2_ws/src`), we need to build the packages and source the workspace environment in the current terminal:

```sh
colcon build
source install/setup.bash
```

At this point, we are ready to run the robot control nodes for the first time.

**Important: From now on, always start the controller node first and then launch the simulation.**

Let's open the first terminal and start the controller node:

```sh
ros2 run pinocchio_controller pinocchio_controller_node
```

Then, open a second terminal and launch the Gazebo simulation, including all the required nodes (bridges, spawners, etc.):

```sh
ros2 launch g1_description gazebo_launchfile.py
```

At this point, the robot will be spawned in Gazebo, and the effort controller will take control of the robot to keep it standing.

We can also command the robot's motion by publishing velocity commands on the `cmd_vel` topic.

To do so, we can use the `teleop_twist_keyboard` package, included in the standard ROS 2 packages. Open a third terminal and run:

```sh
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.2
```

This allows us to control the robot's movement directly from the keyboard.






### Autonomous Navigation: Mapping the Environment with SLAM

At this point, we have seen how the robot can move around the map using keyboard teleoperation. However, our ultimate goal is to enable the robot to navigate autonomously within the environment.

The first step towards autonomous navigation is to build a map of the environment. To achieve this, we use the **SLAM Toolbox** package, which allows the robot to simultaneously localize itself and create a map of its surroundings.

To run the SLAM algorithm, we need to start the SLAM node, the controller, and all the nodes required for the simulation, as we did in the previous section.

This time, instead of starting the controller node directly, we use a dedicated launch file that starts the controller and the SLAM-related nodes.

In particular, open the first terminal and run:

```sh
ros2 launch pinocchio_controller g1_slam.launch.py
```

Then, open a second terminal and start the Gazebo simulation, as before:

```sh
ros2 launch g1_description gazebo_launchfile.py
```

Finally, open a third terminal to control the robot manually and explore the environment using the `teleop_twist_keyboard` package:

```sh
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.2
```

Once the environment has been completely explored and the map is ready, we can save it using the following command:

```sh
ros2 run nav2_map_server map_saver_cli -f ~/<path>/<map_name>
```

The resulting map will be saved at the specified path and can then be used for autonomous navigation with Nav2.






## Autonomous Navigation: Mapping the Environment with SLAM and Nav2

Everything we have seen so far has been performed using the `teleop_twist_keyboard` package rather than Nav2's autonomous navigation capabilities.

At this stage, instead of manually controlling the robot to explore the environment, we want to be able to send navigation goals and let Nav2 autonomously move the robot towards them.

In this configuration, navigation does not rely on a previously generated static map. Instead, **SLAM provides Nav2 with an updated map at runtime**, allowing the robot to navigate while the environment is progressively explored and the map is being built.

To launch the SLAM and Nav2 nodes, open the first terminal and run:

```sh
ros2 launch pinocchio_controller g1_nav_slam.launch.py
```

Then, open a second terminal and start the Gazebo simulation, as before:

```sh
ros2 launch g1_description gazebo_launchfile.py
```

Once both systems are running, open RViz. It is now possible to send navigation goals using either the **Nav2 Goal** plugin or the **2D Goal Pose** tool.

The robot will then autonomously navigate towards the selected goals, progressively exploring the environment and building the map, without requiring manual velocity commands through `teleop_twist_keyboard`.





### Autonomous Exploration

The next step is to make the exploration process completely autonomous, eliminating the need to manually select navigation goals.

To achieve this, we use the **Explore** package, which has been cloned into the repository's `src` directory. This package implements an exploration algorithm that allows the robot to autonomously identify and navigate towards unexplored regions of the environment. By repeatedly selecting new exploration goals, the robot progressively builds a complete map.

To start the autonomous exploration process, open the first terminal and run:

```sh
ros2 launch pinocchio_controller g1_explore.launch.py
```

Then, open a second terminal and start the Gazebo simulation:

```sh
ros2 launch g1_description gazebo_launchfile.py
```

Once the exploration process is complete and the environment has been mapped, the resulting map can be saved using the following command:

```sh
ros2 run nav2_map_server map_saver_cli -f ~/<path>/<map_name>
```

The saved map can subsequently be loaded and used for autonomous navigation with Nav2, without having to run SLAM again.




### AMCL: Localization with a Static Map

Once the environment has been completely explored using one of the three methods described above, we can verify the correct operation of **AMCL (Adaptive Monte Carlo Localization)** using a previously saved map.

Unlike SLAM, which progressively builds and updates the map while the robot explores the environment, AMCL performs localization using a **pre-existing static map**. Its purpose is to estimate the robot's position and orientation within the known environment.

A map has already been saved and is available for this purpose.

To start the AMCL localization system, open the first terminal and run:

```sh
ros2 launch pinocchio_controller g1_amcl.launch.py
```

**Alternatively, it is possible to launch AMCL together with the Nav2 navigation stack by running:**

```sh
ros2 launch pinocchio_controller g1_navigation.launch.py
```

The second option also enables autonomous navigation, allowing us to select a navigation goal directly in RViz using the **2D Goal Pose** tool.

To verify that localization is working correctly, we can inspect the robot's estimated position relative to the map in RViz. In particular, the alignment between the **LaserScan measurements and the obstacles represented in the static map** provides a visual indication of localization accuracy.

Finally, as in the previous configurations, we must start the Gazebo simulation by opening another terminal and running:

```sh
ros2 launch g1_description gazebo_launchfile.py
```

Once both systems are running, we can observe the robot's localization within the previously generated map and test autonomous navigation using Nav2.




### The Delivery Task

Ultimately, the goal of this project is to perform a complete autonomous delivery task using the Unitree G1 humanoid robot.

The idea is to make the robot autonomously move from its initial spawn position to a predefined package location, detect and grasp the package, and finally transport it to another designated location.

To achieve this, a custom **ROS 2 Action Server** has been implemented. It allows us to trigger the entire delivery task through a single action goal, once Nav2 has been activated and the navigation system is ready.

There are two possible ways to run this task:

- **Using a previously built map:** if the environment has already been explored and the map has been saved, it is possible to launch the delivery system directly using the static map.
- **Using an already running SLAM and Nav2 configuration:** alternatively, the delivery action can be triggered after the environment has been completely explored using the previous SLAM and Nav2 setup.

For the first approach, open the first terminal and run:

```sh
ros2 launch pinocchio_controller g1_navigation.launch.py
```

Then, open a second terminal and start the Gazebo simulation, as before:

```sh
ros2 launch g1_description gazebo_launchfile.py
```

Finally, open a third terminal and send a goal to the `/deliver_package` action server:

```sh
ros2 action send_goal /deliver_package g1_msgs_for_walk/action/DeliverPackage "{destination: RIGHT, return_home: false}" --feedback
```

The action goal specifies the delivery destination (`BOTTOM or RIGHT`) and whether the robot should return to its initial position after completing the delivery (`return_home: true or fals`). The `--feedback` option allows us to monitor the execution progress of the action.

**Note:** The initial position of the box is parametrically defined and can be modified to test different scenarios. This makes it possible to verify that the first navigation phase, from the robot's spawn position to the package, uses a dynamically computed navigation goal rather than a fixed one.

In particular, the robot uses its onboard camera to detect an **ArUco marker** attached to the box. The detected marker provides the information needed to estimate the package position and consequently determine the navigation goal at runtime.

To change de default position of the box use instead of the previus command with only `gazebo_launchfile.py`

```sh
ros2 launch g1_description gazebo_launchfile.py box_x:=<X> -p box_y:=<Y>
```
Notice that anyway the position of the box has to be a safe position (i.e. reachble from the robot and viewed by the camera)

For example a safe position one is :
```sh
ros2 launch g1_description gazebo_launchfile.py box_x:=-8.12 box_y:=4.1
```

