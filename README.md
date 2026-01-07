# OAK-D Lite + VINS-Fusion for ROS 2 Jazzy (Ubuntu 24.04)

This project provides a functional Stereo-Visual Odometry stack for the **OAK-D Lite** camera running on **ROS 2 Jazzy (Ubuntu 24.04)**. It integrates a Python-based driver with VINS-Fusion to provide real-time odometry and semantic segmentation.

### Compatibility Fixes for ROS Jazzy
To make this stack work on Ubuntu 24.04, we have:
1.  **Patched Ceres Solver:** Included a local build of Ceres 2.0.0 to support legacy parameterizations removed in newer system versions.
2.  **Resolved Header Conflicts:** Fixed OpenCV and `cv_bridge` header/version mismatches (NumPy 2.x vs 1.x).
3.  **API Migration:** Updated the OAK-D driver to remain compatible with DepthAI < 3.0 API changes and ROS 2 Jazzy's Python environment.

---

## Credits & Sources
This repository is a patched integration of the following works:
*   **Original OAK-D Driver:** [laitathei/oakd_development](https://github.com/laitathei/oakd_development.git)
*   **VINS-Fusion ROS 2 Port:** [zinuok/VINS-Fusion-ROS2](https://github.com/zinuok/VINS-Fusion-ROS2.git)

---

## Installation Guide

### 1. Prerequisites
```bash
sudo apt update && sudo apt install ros-jazzy-desktop python3-pip cmake build-essential
```

### 2. Install System Dependencies (Rosdep)
Run this to ensure all ROS package dependencies are installed.
```bash
sudo apt install python3-rosdep
sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

### 3. Setup USB Permissions (Udev Rules)
**Crucial:** Without this, the OAK-D camera will fail to connect.
```bash
echo 'SUBSYSTEM=="usb", ATTRS{idVendor}=="03e7", MODE="0666"' | sudo tee /etc/udev/rules.d/80-movidius.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
```

### 4. Python Environment
**Important:** Use these specific versions to ensure compatibility with ROS 2 Jazzy's `cv_bridge`.
```bash
python3 -m venv ~/oakd_venv
source ~/oakd_venv/bin/activate
pip install "numpy<2" "depthai<3" catkin_pkg
```

### 5. Build Ceres Solver (Custom)
```bash
mkdir -p src/ceres-solver/build
cd src/ceres-solver/build
cmake -DCMAKE_INSTALL_PREFIX=../../../../install/ceres_custom -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF -DCXX11=ON ..
make -j4 && make install
cd ../../../..
```

### 6. Build the Workspace
```bash
colcon build --packages-select oakd_node vins camera_models global_fusion loop_fusion \n  --cmake-args -DCeres_DIR=$(pwd)/install/ceres_custom/lib/cmake/Ceres
```

## Usage
```bash
source ~/oakd_venv/bin/activate
source install/setup.bash
ros2 launch oakd_node collect_all_data.launch.py
```
