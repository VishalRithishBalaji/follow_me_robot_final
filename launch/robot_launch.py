import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    pkg_path = get_package_share_directory('follow_me_robot')

    # Process Xacro files into URDF strings
    robot_xacro_file = os.path.join(pkg_path, 'urdf', 'robot.urdf.xacro')
    robot_description_xml = xacro.process_file(robot_xacro_file).toxml()

    cylinder_xacro_file = os.path.join(pkg_path, 'urdf', 'cylinder.urdf.xacro')
    cylinder_description_xml = xacro.process_file(cylinder_xacro_file).toxml()

    # 1. Start Gazebo with your world file
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')]),
        launch_arguments={'gz_args': f'-r {os.path.join(pkg_path, "worlds", "follow_me.sdf")}'}.items(),
    )

    # 2. Spawn Robot using the XML string
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-name', 'follower_bot', '-string', robot_description_xml, '-z', '0.1'],
        output='screen'
    )

    # 3. Spawn Cylinder using the XML string
    spawn_cylinder = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-name', 'blue_cylinder', '-string', cylinder_description_xml, '-x', '2.0', '-z', '0.3'],
        output='screen'
    )

    # 4. Bridge (Mappings for Jazzy and Harmonic)
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
            '/camera@sensor_msgs/msg/Image@gz.msgs.Image'
        ],
        output='screen'
    )

    return LaunchDescription([gazebo, spawn_robot, spawn_cylinder, bridge])

