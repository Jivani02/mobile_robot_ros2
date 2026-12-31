import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node

# Path to your URDF
urdf_path = os.path.join(
    get_package_share_directory('mobile_robot'),
    'urdf',
    'mobile_robot.urdf'
)

# Path to Gazebo Sim's own launch file
gz_launch_path = os.path.join(
    get_package_share_directory('ros_gz_sim'),
    'launch',
    'gz_sim.launch.py'
)

#path to Stereo_proc
stereo_launch_path = os.path.join(
    get_package_share_directory('stereo_image_proc'),
    'launch',
    'stereo_image_proc.launch.py'
)


def generate_launch_description():
    return LaunchDescription([

        # Start Gazebo Sim itself, with an empty world
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gz_launch_path),
            launch_arguments={'gz_args': '-r /opt/ros/jazzy/share/turtlebot3_gazebo/worlds/turtlebot3_house.world'}.items()
        ),

        # Publish robot_description and TF, same as your RViz2 launch file
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{
                'robot_description': Command(['xacro ', urdf_path]),
                'use_sim_time': True,
            }]
        ),

    

        # Spawn the robot into Gazebo Sim, reading from the /robot_description topic
        Node(
            package='ros_gz_sim',
            executable='create',
            arguments=[
                '-topic', 'robot_description',
                '-name', 'mobile_robot',
                '-x', '-1.0',
                '-y', '1.0',
                '-z', '0.5'
            ],
            output='screen'
        ),

        # static transform
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['0', '0', '0', '0', '0', '0', 'lidar_link', 'mobile_robot/lidar_link/lidar_sensor']
        ),
            
        # Cmd_vel bridge from gazebo to ros2
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=[
                '/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
                '/scan@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan',
                '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
                '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                '/stereo/left/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
                '/stereo/left/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
                '/stereo/right/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
                '/stereo/right/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
                '/world/default/model/mobile_robot/joint_state@sensor_msgs/msg/JointState@gz.msgs.Model'
            ],

         
            remappings=[
            ('/world/default/model/mobile_robot/joint_state', '/joint_states')
            ],
            
            output='screen'
        ),

        # Stereo processing: rectified images, disparity, point cloud
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(stereo_launch_path),
            launch_arguments={
                'left_namespace': 'stereo/left',
                'right_namespace': 'stereo/right',
                'use_sim_time': 'true',
            }.items()
        ),
    ])
