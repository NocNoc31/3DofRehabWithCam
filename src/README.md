
# 3 DOF Rehabilitation Arm Robot

This repository contains all the essential resources for controlling a 3 DOF rehabilitation robotic arm using ROS 2 and MoveIt 2. It includes robot description files (URDF/Xacro), meshes, and configuration files required for motion planning and control.

---

## 🛠️ Setup Instructions

### 1. Create the ROS 2 Workspace

```bash
mkdir -p ~/Workspace/src
cd ~/Workspace
colcon build
```

### 2. Export URDF from SolidWorks

Use the [SolidWorks to URDF Exporter](https://github.com/ros/solidworks_urdf_exporter) plugin to export your robot model. Make sure the exported folder includes:

- `URDF` files
    
- `meshes/` directory with STL or DAE files
    

Place the exported folder inside `~/Workspace/src/`.

### 3. Convert URDF to Xacro

Rewrite your URDF into a Xacro format to make it modular and maintainable. Use existing Xacro files in this repository as a reference for structure and syntax.

### 4. Modify CMakeLists.txt and package.xml

Ensure the following are added to make your package ROS 2 compatible:

- In `CMakeLists.txt`:
    
    ```cmake
    find_package(ament_cmake REQUIRED)
    find_package(xacro REQUIRED)
    install(DIRECTORY launch urdf meshes
      DESTINATION share/${PROJECT_NAME}/
    )
    ament_package()
    ```
    
- In `package.xml`:
    
    ```xml
    <buildtool_depend>ament_cmake</buildtool_depend>
    <exec_depend>xacro</exec_depend>
    ```
    

### 5. Build the Package

```bash
cd ~/Workspace/
colcon build
source install/setup.bash
```

### 6. Launch MoveIt Setup Assistant

Use the MoveIt 2 Setup Assistant to generate the MoveIt configuration:

```bash
cd ~/Workspace/
source install/setup.bash
ros2 launch moveit_setup_assistant setup_assistant.launch.py
```

### 7. Export Configuration to MoveIt Package

Export the generated configuration to a new package, ideally named:

```
<your_robot_name>_moveit_config
```

Place it inside the `src` folder and build the workspace again.

```bash
colcon build
source install/setup.bash
```

### 8. Add Controllers and Launch Files

Modify the MoveIt config package:

- Add appropriate controllers (e.g., `ros2_control`)
    
- Include a launch file (e.g., `demo.launch.py`) to spawn the robot and start the MoveIt planning pipeline
    

Example launch command:

```bash
ros2 launch <your_robot_name>_moveit_config demo.launch.py
```

---

## ✅ Running the Demo

After everything is set up, simply run:

```bash
cd ~/Workspace/
source install/setup.bash
ros2 launch <your_robot_name>_moveit_config demo.launch.py
```

You should see your robot model appear in RViz and be ready for motion planning using MoveIt 2.

---

This node subscribes to /joint_states and outputs the current positions and velocities of the robot's joints.

# CAN Communication Canable
ls /dev/ttyACM*
sudo slcan_attach -f -s6 -o /dev/ttyACM0
sudo slcand ttyACM0 can0
sudo ip link set can0 up
candump can0

# CAN Communication yoo-hoo
sudo ip link set can0 up type can bitrate 500000

# debug
ros2 control list_controllers
ros2 topic echo /joint_states
ros2 action list
ros2 topic list | grep follow


<!-- 
 <hardware>
                <!-- By default, set up controllers for simulation. This won't work on real hardware. -->
                <plugin>odrive_hardware_interface/ODriveSystemHardware</plugin>
                <param name="joint_number">2</param>
                <!-- <param name="joint0_name">base_joint</param> -->
                <param name="joint1_name">shoulder_joint</param>
                <param name="joint2_name">elbow_joint</param>
                <!-- <param name="joint3_name">wrist_joint</param> -->
                <!-- <param name="joint0_id">0</param> -->
                <param name="joint1_id">0</param>
                <param name="joint2_id">1</param>
                <!-- <param name="joint3_id">3</param> -->
                <param name="active_joints">shoulder_joint,elbow_joint</param>
                <!-- <param name="loop_rate">30</param> -->
                <param name="can_bus_name">can0</param>
                <param name="can_bus_baudrate">500000</param>
                <param name="control_mode">position</param>
                <!-- <param name="device">/dev/serial/by-path/platform-fd500000.pcie-pci-0000:01:00.0-usb-0:1.3:1.0-port0</param>
                <param name="baud_rate">57600</param>
                <param name="timeout_ms">1000</param>
                <param name="enc_counts_per_rev">3436</param>
                <param name="pid_p">20</param>
                <param name="pid_d">12</param>
                <param name="pid_i">0</param>
                <param name="pid_o">50</param> -->
            </hardware> -->