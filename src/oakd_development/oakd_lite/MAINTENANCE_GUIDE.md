# OAK-D Lite + VINS-Fusion Data Collection System (ROS 2 Jazzy)

## 1. System Overview
This project integrates an **OAK-D Lite** camera (Color + Stereo Depth) with **VINS-Fusion (ROS 2 Port)** to generate visual-inertial odometry (in stereo-only mode) and semantic segmentation maps.

### Architecture
*   **Platform:** ROS 2 Jazzy (Linux)
*   **Camera Driver (`oakd_node`):**
    *   Python-based (ported from ROS 1).
    *   Handles Sensor interfacing (DepthAI), hardware depth alignment, and on-chip Semantic Inference (DeepLabV3+).
*   **Odometry (`vins_node`):**
    *   C++ based (VINS-Fusion-ROS2).
    *   Configured for **Stereo-Only** mode (No IMU on OAK-D Lite).
    *   Subscribes to synced left/right rectified images.
    *   Publishes global odometry to `/odometry`.

---

## 2. Critical Technical Details & Build Instructions

### Dependencies (Manual Installation Required)
Due to API breaking changes in newer libraries and ROS 2 Jazzy's strictness, specific versions are required.

1.  **Python Libraries:**
    ```bash
    pip3 install "numpy<2"        # Required for cv_bridge in ROS 2 Jazzy
    pip3 install "depthai<3"      # Required for XLinkOut API compatibility
    pip3 install catkin_pkg       # Required for VINS build scripts
    ```

    **CRITICAL PATH SETUP:**
    On this machine, `depthai` is installed in a non-standard location. You must export the following path before running or building:
    ```bash
    export PYTHONPATH=$PYTHONPATH:/home/kuan2/temp/lib/python3.12/site-packages:$(pwd)/install/oakd_node/lib/python3.12/site-packages
    ```

2.  **Ceres Solver (Version 2.0.0):**
    *   **Issue:** System `libceres-dev` (usually v2.2+) removed `LocalParameterization`, breaking VINS.
    *   **Fix:** We compile Ceres 2.0.0 from source into `install/ceres_custom`.
    *   **Location:** `src/ceres-solver` (git submodule or clone).

### Build Command
You **MUST** specify the custom Ceres path when building.

```bash
# 1. Clean previous builds if necessary
rm -rf build/ install/

# 2. Build Ceres 2.0.0 (Only needs to be done once)
# Ensure src/ceres-solver exists and is v2.0.0
mkdir -p src/ceres-solver/build
cd src/ceres-solver/build
cmake -DCMAKE_INSTALL_PREFIX=../../../../install/ceres_custom -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF -DCXX11=ON ..
make -j4 && make install
cd ../../../..

# 3. Build Workspace
colcon build --packages-select oakd_node vins camera_models global_fusion loop_fusion \
  --cmake-args -DCeres_DIR=$(pwd)/install/ceres_custom/lib/cmake/Ceres
```

---

## 3. Important Fails & Fixes Log (The "Memory" Section)
*This section documents valid technical hurdles overcome. If starting fresh, ensure these fixes are present.*

### A. Python Dependency Hell
*   **Fail:** `ModuleNotFoundError: No module named 'numpy.core.multiarray'` inside `cv_bridge`.
    *   **Cause:** ROS 2 Jazzy's `cv_bridge` is built against NumPy 1.x, but `pip` installs NumPy 2.x by default.
    *   **Fix:** Forced `pip3 install "numpy<2"`.
*   **Fail:** `AttributeError: module 'depthai.node' has no attribute 'XLinkOut'`.
    *   **Cause:** Luxonis refactored the API in DepthAI 3.0+, removing direct node access used by the legacy OAK-D driver.
    *   **Fix:** Forced `pip3 install "depthai<3"`.

### B. VINS-Fusion Compilation Errors
*   **Fail:** `error: ‘LocalParameterization’ is not a member of ‘ceres’`.
    *   **Cause:** VINS relies on deprecated Ceres features removed in version 2.2.
    *   **Fix:** Integrated local build of Ceres 2.0.0.
*   **Fail:** `fatal error: opencv2/cudaoptflow.hpp: No such file`.
    *   **Cause:** VINS defaults to GPU mode, looking for CUDA headers which are missing or incompatible.
    *   **Fix:** Patched `src/VINS-Fusion-ROS2/vins/src/featureTracker/feature_tracker.h` to force `#define GPU_MODE 0` (Disabled CUDA).
*   **Fail:** `error: ‘CUDA’ is not a member of ‘ceres’`.
    *   **Fix:** Commented out `options.dense_linear_algebra_library_type = ceres::CUDA;` in `src/VINS-Fusion-ROS2/vins/src/estimator/estimator.cpp`.

### C. ROS 2 Porting Issues
*   **Fail:** `fatal error: cv_bridge/cv_bridge.h: No such file`.
    *   **Cause:** ROS 2 changed the header extension to `.hpp`.
    *   **Fix:** Ran sed script to replace all `<cv_bridge/cv_bridge.h>` with `<cv_bridge/cv_bridge.hpp>`.
*   **Fail:** `error: no matching function for call to ‘rclcpp::Duration::Duration(int)’`.
    *   **Fix:** Changed `rclcpp::Duration(0)` to `rclcpp::Duration(0, 0)` in `visualization.cpp`.
*   **Fail:** Node crashes immediately on launch with exit code -6 (SIGABRT) or argument errors.
    *   **Fix:** Modified `rosNodeTest.cpp` to relax argument checking (`argc < 2` instead of `!= 2`) to handle internal ROS 2 arguments.
*   **Fail:** `libexec directory ... does not exist` for Python node.
    *   **Fix:** Created `src/oakd_development/oakd_lite/oakd_node/setup.cfg` to correctly map installation paths:
        ```ini
        [develop]
        script_dir=$base/lib/oakd_node
        [install]
        install_scripts=$base/lib/oakd_node
        ```

---

## 4. Node Interconnection & Config
*   **Master Launch:** `src/oakd_development/oakd_lite/oakd_node/launch/collect_all_data.launch.py`.
*   **Config Copy:** The build process (via `setup.py`) copies VINS config files to `install/oakd_node/share/oakd_node/config/vins/`.
*   **Tuning:** To tune VINS, edit `src/oakd_development/oakd_lite/visual_inertial_odometry/oakd_vins_fusion/config/stereo/oakd_lite_stereo.yaml` and rebuild.

## 5. Verification Tools
Scripts are located in the project root:
*   `./run_recording_test.sh`: Automated 15s test run.
*   `python3 verify_odometry.py`: Checks if the robot actually "moved" in the recorded bag.
*   `python3 verify_bag_content.py`: Deep scan for corrupted frames/data.