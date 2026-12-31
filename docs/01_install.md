# Install: build the packages on Ubuntu 24.04

You need an Ubuntu 24.04 machine with ROS 2 Jazzy installed.

```bash
sudo apt install ros-jazzy-rtabmap-ros ros-jazzy-navigation2 ros-jazzy-rviz2 \
  ros-jazzy-teleop-twist-keyboard ros-jazzy-pointcloud-to-laserscan ros-jazzy-ament-cmake-gtest \
  python3-colcon-common-extensions build-essential cmake python3-numpy python3-matplotlib
mkdir -p ~/ws/src && cd ~/ws/src
git clone --depth 1 https://github.com/evr-consulting/simulated-robot-real-compute.git
cd ~/ws && colcon build --packages-select evr_safety evr_navigation evr_bringup   # the safety gate is C++: a few minutes the first time
source install/setup.bash
```

The repository is now in `~/ws/src/simulated-robot-real-compute`: the launch scripts of the next steps (`gate_nova_carter.sh`, `nav_nova_carter.sh`, `scan_nova_carter.sh`) are run from that folder.

Every terminal needs `source /opt/ros/jazzy/setup.bash` and `source ~/ws/install/setup.bash`. Use the same ROS 2 middleware (`RMW_IMPLEMENTATION`) in every terminal and on the simulator side; the default one is fine on a single machine.

Use the system Python that ROS 2 Jazzy brings with Ubuntu 24.04 (Python 3.12). Do not build or run from a conda or virtual-environment Python: `rclpy` is built for the system one and will not import from another.

Check: `ros2 pkg list | grep evr_` shows the three packages. Then go to [02_build_a_map.md](02_build_a_map.md).

## What is not covered here

The set-up behind the demo (the Jetson, the simulator on a workstation and the Wi-Fi link between them) is not published: I set it up together with you on a call. The README says how to reach me.
