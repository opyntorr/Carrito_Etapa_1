import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, AppendEnvironmentVariable
from launch_ros.actions import Node
from launch.substitutions import Command
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    # Rutas de los paquetes
    pkg_sim = get_package_share_directory('mi_proyecto_sim')
    pkg_description = get_package_share_directory('yahboom_rosmaster_description')
    
    # Archivo Xacro del robot oficial [cite: 1]
    xacro_file = os.path.join(pkg_description, 'urdf', 'robots', 'rosmaster_x3.urdf.xacro')

    world_file = os.path.join(pkg_sim, 'worlds', 'laberinto.sdf')
    models_dir = os.path.join(pkg_sim, 'models')

    # 1. Variables de entorno para Gazebo
    set_env = AppendEnvironmentVariable(
        name='IGN_GAZEBO_RESOURCE_PATH',
        value=models_dir
    )
    plugin_env = AppendEnvironmentVariable(
        name='IGN_GAZEBO_SYSTEM_PLUGIN_PATH',
        value='/opt/ros/humble/lib'
    )

    # 2. Lanzar Gazebo (Mundo Laberinto)
    gazebo = ExecuteProcess(
        cmd=['ign', 'gazebo', '-r', world_file],
        output='screen'
    )

    # 3. Puente de ROS 2 a Gazebo
    puente = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
            '/model/rosmaster_x3/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
            '/model/rosmaster_x3/tf@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V',
            '/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan'
        ],
        remappings=[
            ('/model/rosmaster_x3/odometry', '/odom'),
            ('/model/rosmaster_x3/tf', '/tf')
        ],
        output='screen'
    )

    # 3.5 Filtro LiDAR automático
    filtro_lidar_node = Node(
        package='mi_proyecto_sim',
        executable='filtro_lidar.py',
        name='filtro_lidar',
        output='screen'
    )

    # 4. Robot State Publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'use_sim_time': True,
            'robot_description': ParameterValue(Command(['xacro ', xacro_file, ' use_gazebo:=true']), value_type=str)
        }]
    )

    # 5. Spawner de Gazebo
    spawner = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'rosmaster_x3',
            '-topic', 'robot_description',
            '-x', '1.8',   # Posición X deseada
            '-y', '-4',  # Posición Y deseada
            '-z', '0.1',   # Altura
            '-Y', '1.57'   # Orientación inicial (en radianes, 1.57 = 90 grados)
        ],
        output='screen'
    )

    return LaunchDescription([
        set_env,
        plugin_env,
        gazebo,
        puente,
        filtro_lidar_node,
        robot_state_publisher,
        spawner,
    ])
