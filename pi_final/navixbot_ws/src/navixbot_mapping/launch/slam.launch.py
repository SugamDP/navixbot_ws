import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    #list of lifecycle nodes to be managed by nav2_lifecycle_manager
    lifecycle_nodes = ["map_saver_server"]

    #in ros2 jazzy, slam_toolbox is also a lifecycle node but not in humble 
    ros_distro = os.environ["ROS_DISTRO"]
    if ros_distro != "humble":
        lifecycle_nodes.append("slam_toolbox")

    #define the arguments of the launch file

    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time", 
        default_value="true"
    )

    slam_config_arg = DeclareLaunchArgument(
        "slam_config", 
        default_value=os.path.join(
            get_package_share_directory("navixbot_mapping"), 
            "config", 
            "slam_toolbox.yaml"
        )
    )

    #fetch the runtime values
    slam_config = LaunchConfiguration("slam_config")
    use_sim_time = LaunchConfiguration("use_sim_time")

    slam_toolbox = Node(
        package="slam_toolbox", 
        executable="sync_slam_toolbox_node", 
        name="slam_toolbox", 
        output="screen", 
        parameters=[
            slam_config, 
            {"use_sim_time": use_sim_time}
        ]
    )

    nav2_map_saver = Node(
        package="nav2_map_server", 
        executable="map_saver_server", 
        name="map_saver_server", 
        output="screen", 
        parameters=[
            {"save_map_timeout": 5.0}, 
            {"use_sim_time": use_sim_time},
            {"free_thresh_default": 0.196}, 
            {"occupied_thresh_default": 0.65}
        ]
    )

    nav2_lifecycle_manager = Node(
        package="nav2_lifecycle_manager", 
        executable="lifecycle_manager", 
        name="lifecycle_manager", 
        output="screen", 
        parameters=[
            {"node_names": lifecycle_nodes}, #pass the list of lifecycle nodes
            {"use_sim_time": use_sim_time}, 
            {"autostart": True}, 
            {"bond_timeout": 10.0}
        ]

    )


    return LaunchDescription([
        use_sim_time_arg, 
        slam_config_arg, 
        slam_toolbox, 
        nav2_map_saver, 
        nav2_lifecycle_manager
    ])