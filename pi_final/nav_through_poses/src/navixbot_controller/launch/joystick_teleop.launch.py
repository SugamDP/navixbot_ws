import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration



def generate_launch_description():

    navixbot_controller_pkg = get_package_share_directory("navixbot_controller")


    #declare arg to use sim_time
    use_sim_time_arg = DeclareLaunchArgument(name="use_sim_time", default_value="True",
                                      description="Use simulated time"
    )

    #driver for controller
    joy_node = Node(
        package="joy",
        executable="joy_node",
        name="joystick",
        parameters=[os.path.join(get_package_share_directory("navixbot_controller"), "config", "joy_config.yaml"),
                    {"use_sim_time": LaunchConfiguration("use_sim_time")}],
    )

    #subscribe to where joy_node is publishing and then publish the velocity message in the desired topic with desired interface
    joy_teleop = Node(
        package="joy_teleop",
        executable="joy_teleop",
        parameters=[os.path.join(get_package_share_directory("navixbot_controller"), "config", "joy_teleop.yaml"),
                    {"use_sim_time": LaunchConfiguration("use_sim_time")}]
    )

    twist_mux_launch = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("twist_mux"), 
            "launch", 
            "twist_mux_launch.py"
        ), 
        launch_arguments={
            "cmd_vel_out": "navixbot_controller/cmd_vel_unstamped",
            "config_locks": os.path.join(navixbot_controller_pkg, "config", "twist_mux_locks.yaml"),
            "config_topics": os.path.join(navixbot_controller_pkg, "config", "twist_mux_topics.yaml"),          
            "config_joy": os.path.join(navixbot_controller_pkg, "config", "twist_mux_joy.yaml"),
            "use_sim_time": LaunchConfiguration("use_sim_time") 
        }.items()
    )

    twist_relay_node = Node(
        package="navixbot_controller", 
        executable="twist_relay", 
        name="twist_relay", 
        parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}]
    )

    
    return LaunchDescription([
        use_sim_time_arg,
        joy_teleop,
        joy_node,
        twist_mux_launch, 
        twist_relay_node
    ])