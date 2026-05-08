from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable, IncludeLaunchDescription
import os
from os import pathsep
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch.launch_description_sources import PythonLaunchDescriptionSource



def generate_launch_description():


    ros_distro = os.environ["ROS_DISTRO"]
    is_ignition = "True" if ros_distro == "humble"  else "False"

    navixbot_description = get_package_share_directory("navixbot_description")

    model_arg = DeclareLaunchArgument(
        name="model",
        default_value=os.path.join(os.path.join(navixbot_description), "urdf", "navixbot.urdf.xacro"),
        description="Absolute path to robot URDF file"
    )

    #argument to select the world
    world_name_arg = DeclareLaunchArgument(name="world_name", default_value="empty")

    #find the full path to the required world from the runtime value
    world_path = PathJoinSubstitution([
        navixbot_description, 
        "worlds", 
        PythonExpression(expression=["'", LaunchConfiguration("world_name"), "'", " + '.world'"])
    ])

    robot_description = ParameterValue(Command([
        "xacro ", 
        LaunchConfiguration("model"),
        " is_ignition:=",
        is_ignition
        ]), 
        value_type=str)

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[
            {"robot_description": robot_description},
            {"use_sim_time": True}
        ]
    )

    model_path = str(Path(navixbot_description).parent.resolve())
    model_path += pathsep + os.path.join(navixbot_description, "models")

    gazebo_resource_path = SetEnvironmentVariable(
        "GZ_SIM_RESOURCE_PATH", model_path
    )

    gazebo = IncludeLaunchDescription(
                PythonLaunchDescriptionSource([os.path.join(
                    get_package_share_directory("ros_gz_sim"), "launch"), "/gz_sim.launch.py"]),
                launch_arguments={
                      "gz_args": PythonExpression(["'", world_path, " -v 4 -r'"]) #create a python expression
                }.items()
                  
                      
            )
    
    gz_spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-topic", "robot_description",
            "-name", "navixbot", 
            "-z", "0.1"
        ]
    )

    #Gazebo ros2 bridge to convert from Gazebo Transport Protocol to ROS2 Message Interface
    gz_ros2_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/imu@sensor_msgs/msg/Imu[gz.msgs.IMU",
            "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan"
        ],
        remappings=[
            ("/imu", "/imu/out"),

        ]
    )   
    

    return LaunchDescription([
        model_arg, 
        world_name_arg,
        robot_state_publisher_node,
        gazebo_resource_path,
        gazebo,
        gz_spawn_entity,
        gz_ros2_bridge
     
    ])