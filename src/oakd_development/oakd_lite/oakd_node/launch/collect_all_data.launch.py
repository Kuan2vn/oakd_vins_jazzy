import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    oakd_node_share = get_package_share_directory('oakd_node')
    
    # Path to the VINS config file we copied into oakd_node/config/vins
    vins_config_path = os.path.join(oakd_node_share, 'config', 'vins', 'oakd_lite_stereo.yaml')
    
    return LaunchDescription([
        # 1. OAK-D Node (Driver + Semantic)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(oakd_node_share, 'launch', 'oakd_node.launch.py')
            )
        ),
        
        # 2. VINS-Fusion (Real Node)
        Node(
            package='vins',
            executable='vins_node',
            name='vins_estimator',
            output='screen',
            # Arguments: path to config file
            arguments=[vins_config_path]
        ),
        
        # 3. Visualization (Rviz2)
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz_collection',
            output='log'
        )
    ])