import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # 1. Bringup del robot real (drivers de motores, sensores, etc.)
    bringup_dir = get_package_share_directory('yahboom_rosmaster_bringup')
    bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_dir, 'launch', 'yahboom_rosmaster_bringup_launch.py')
        )
    )

    # 2. Filtro LiDAR (recorta el FOV a 110 grados)
    filtro_lidar_node = Node(
        package='mi_proyecto_sim',
        executable='filtro_lidar.py',
        name='filtro_lidar',
        output='screen'
    )

    return LaunchDescription([
        bringup_launch,
        filtro_lidar_node,
    ])
