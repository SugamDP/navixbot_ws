import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory 

def generate_launch_description():

    #declare launch arguments
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time", 
        default_value="true"
    )

    map_name_arg = DeclareLaunchArgument(
        "map_name", 
        default_value="small_house"
    )

    amcl_config_arg = DeclareLaunchArgument(
        "amcl_config", 
        default_value=os.path.join(
            get_package_share_directory("navixbot_localization"), 
            "config", 
            "amcl.yaml"
        )
    )

    #fetch the runtime values of the arguments
    map_name = LaunchConfiguration("map_name")
    use_sim_time = LaunchConfiguration("use_sim_time")
    amcl_config = LaunchConfiguration("amcl_config")

    #list to store the lifecycle nodes
    lifecycle_nodes = ["map_server", "amcl"]

    map_path = PathJoinSubstitution([
        get_package_share_directory("navixbot_mapping"),  #to get the full path to the package
        "maps", 
        map_name, 
        "map.yaml"
    ])

    nav2_map_server = Node(
        package="nav2_map_server",
        executable="map_server", 
        name="map_server",
        output="screen", 
        parameters=[
            {"yaml_filename": map_path}, 
            {"use_sim_time": use_sim_time}
        ]
    )

    nav2_amcl = Node(
        package="nav2_amcl",
        executable="amcl", 
        name="amcl", 
        output="screen",
        emulate_tty=True,
        parameters=[
            amcl_config,
            {"use_sim_time": use_sim_time}
        ]
    )

    nav2_lifecycle_manager = Node(
        package="nav2_lifecycle_manager", 
        executable="lifecycle_manager", 
        name="lifecycle_manager_localization", 
        output="screen",
        parameters=[
            {"node_names": lifecycle_nodes}, 
            {"use_sim_time": use_sim_time}, 
            {"autostart": True} #autostart automatically performs configure and activate transition of all nodes given
        ]
    )


    return LaunchDescription([
        map_name_arg, 
        use_sim_time_arg, 
        amcl_config_arg,
        nav2_map_server, 
        nav2_amcl,
        nav2_lifecycle_manager
    ])