# Quick Start: OAK-D Data Collection

## 1. Setup Environment & Dependencies
**Crucial:** You must use the virtual environment where `depthai` is installed.

```bash
# 1. Activate your virtual environment
source ~/hydra/bin/activate
# (OR source ~/temp/bin/activate)

# 2. Source the ROS 2 workspace
source install/setup.bash
```

*Note: The system has been configured to automatically detect your active venv.*


## 2. Build the Workspace
You cannot just run `colcon build`. You must point to the custom Ceres installation.

```bash
colcon build --packages-select oakd_node vins camera_models global_fusion loop_fusion \
  --cmake-args -DCeres_DIR=$(pwd)/install/ceres_custom/lib/cmake/Ceres
```

## 3. Run the System
Once built successfully, source the environment and launch.

```bash
# 1. Source the workspace
source install/setup.bash

# 2. Launch the Driver, AI, and Odometry
ros2 launch oakd_node collect_all_data.launch.py
```
*Rviz2 will open automatically to visualize the data.*

## 4. Verify & Record
### Check Active Topics
| Topic | Content | Hz |
| :--- | :--- | :--- |
| `/oakd_lite/rgb/image` | Color Video | 30 |
| `/oakd_lite/depth/image` | Depth Map (16-bit) | 30 |
| `/oakd_lite/semantic/image_raw` | Semantic Mask | 30 |
| `/odometry` | **Real VINS Odometry** | 10+ |
| `/path` | Trajectory History | - |

### Record Data (Manual)
```bash
ros2 bag record -o my_data_bag \
    /oakd_lite/rgb/image \
    /oakd_lite/depth/image \
    /oakd_lite/semantic/image_raw \
    /odometry \
    /tf /tf_static
```

### Automated Test
Run the included script to record a 15-second diagnostic bag:
```bash
./run_recording_test.sh
```

## 5. Troubleshooting
*   **"No module named depthai":** Re-run `pip3 install "depthai<3"`.
*   **"numpy.core.multiarray failed":** Re-run `pip3 install "numpy<2"`.
*   **VINS Node crashing:** Ensure you built with the custom Ceres path as shown in Step 2.