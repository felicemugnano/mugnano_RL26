# Robotics Lab 2026 - Exam Project: Humanoid G1 of Unitree
### Overview

This repository contains the scripts required to control the Unitree G1 humanoid robot, whose model can be found at the following link:

```sh
https://www.urdfhub.com/robots/unitree-g1
```

In particular, this repository contains two self-developed ROS 2 packages:

1. `g1_description`
2. `pinocchio_controller`

These packages implement the control architecture, from low-level to high-level control, enabling the robot to navigate a given map and perform object-grasping tasks.

To achieve this, several additional packages have been included in the Dockerfile compared to the standard configuration. Among these are **ProxSuite**, used to solve the QP and MPC optimization problems employed by the high-level controller, and **Pinocchio**, which is used instead of the more traditional `ros2_kdl`.

The choice of Pinocchio is motivated by the robot's kinematic structure, which consists of multiple open kinematic chains originating from the pelvis. Pinocchio is particularly well suited to handling this type of robotic structure and provides the tools required for its modelling and control.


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



The script will prompt you for three inputs:
1. **Image Name**: Select the Docker image you created during the build process.
2. **Container Name**: Choose any name you prefer for your new container.
3. **Shared Folder Path**: Specify the path to the src directory containing the developed ROS 2 packages.
   * *Necessary path:* `<path to the folder where repository was downloaded>/mugnano_RL26/src`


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



