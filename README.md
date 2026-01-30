# Sensor Fusion Package

ROS 2 Python package to perform basic sensor fusion between IMU and depth sensor data.

This package provides a basic 1D Kalman Filter in ROS 2 Python to perform sensor fusion between IMU and depth sensor data and estimates the **vertical velocity**.
* **Prediction:** vertical velocity using IMU z-direction acceleration
* **Updates:** corrrects the estimate using depth-data-derived velocity measurement based on change in depth over time.

## Topics
**Subsribers:**
* IMU: (`/imu/data` (sensor_msgs/Imu))
* Depth Sensor: (`/depth` (std_msgs/Float32))

**Publishers:**
* Estimated vertical velocity: `/vertical_velocity` (std_msgs/Float32)
## Conventions
* `/depth` : **positive down**
* `/vertical_velocity`: **positive up**

## Build and Run

### Create a ROS 2 workspace
Create a ROS 2 workspace root:

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone git@github.com:wsribunma/sensor_fusion_pkg.git
cd ~/ros2_ws
```
### Building this workspace
```bash
cd ~/ros2_ws
colcon build --packages-select sensor_fusion_pkg
source install/setup.bash
```

### Running this `fused_data` Node
Using ROS 2 Run:
```bash
cd ~/ros2_ws
source install/setup.bash
ros2 run sensor_fusion_pkg fused_data 
```

Using ROS 2 Launch file:
```bash
cd ~/ros2_ws
source install/setup.bash
ros2 launch sensor_fusion_pkg fused_data_test.launch.py 
```

## Docker
### Building the Docker image
From the `sensor_fusion_pkg` repository root:

```bash
docker build -t sensor-fusion-jazzy:latest
```

### Running an interactive shell in the container
Run an interactive shell in the container
```bash
docker run -it --rm sensor-fusion-jazzy:latest
```

Once you are in the shell, source the workspace and run the ROS 2 node within the container:
```bash
source /install/setup.bash
ros2 run sensor_fusion_pkg fused_data
```
or by using the launch script:

```bash
source /install/setup.bash
ros2 launch sensor_fusion_pkg fused_data.launch.py
```

