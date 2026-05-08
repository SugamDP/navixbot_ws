import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.conditions import UnlessCondition, IfCondition
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():

    #define the arguments
    use_slam_arg = DeclareLaunchArgument(
        "use_slam", 
        default_value="false"
    )

    #fetch the runtime values of the arguments
    use_slam = LaunchConfiguration("use_slam")


    gazebo = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("navixbot_description"),
            "launch",
            "gazebo.launch.py"
        )
    )

    controller = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("navixbot_controller"),
            "launch",
            "controller.launch.py",
        ),
        launch_arguments={
            "use_simple_controller": "False", 
            "use_python": "False"
        }.items()
        #pass parameters as a dictionary
    )

    joystick = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("navixbot_controller"),
            "launch",
            "joystick_teleop.launch.py"
        ),
        launch_arguments={
            "use_sim_time": "True"
        }.items()
    )

    localization = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("navixbot_localization"), 
            "launch", 
            "global_localization.launch.py"
        ), 
        condition=UnlessCondition(use_slam) #start global localization unless use_slam is set to true
    )

    slam = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("navixbot_mapping"), 
            "launch", 
            "slam.launch.py"
        ), 
        condition=IfCondition(use_slam) #start slam if use_slam is set to true
    )

    navigation = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("navixbot_navigation"), 
            "launch", 
            "navigation.launch.py"
        )
    )

    safety_stop = Node(
        package="navixbot_utils", 
        executable="safety_stop", #cpp implementations, 
        output="screen", 
        parameters=[{"use_sim_time": True}]
    )

    rviz_localization = Node(
        package="rviz2", 
        executable="rviz2",
        arguments=["-d", os.path.join(
            get_package_share_directory("navixbot_localization"), 
            "rviz", 
            "global_localization.rviz"
        )], 
        output="screen", 
        parameters=[{"use_sim_time": True}], #simulation launch
        condition=UnlessCondition(use_slam) #only if use_slam is set to false i.e. not slam mode
    )

    rviz_slam = Node(
        package="rviz2", 
        executable="rviz2",
        arguments=["-d", os.path.join(
            get_package_share_directory("navixbot_mapping"), 
            "rviz", 
            "slam.rviz"
        )], 
        output="screen", 
        parameters=[{"use_sim_time": True}], #simulation launch
        condition=IfCondition(use_slam) #only if use_slam is set to true i.e. slam mode
    )

    rviz = Node(
        package="rviz2", 
        executable="rviz2",
        arguments=["-d", os.path.join(
            get_package_share_directory("nav2_bringup"), 
            "rviz", 
            "nav2_default_view.rviz"
        )], 
        output="screen", 
        parameters=[{"use_sim_time": True}], #simulation launch
    )

        

    return LaunchDescription([
        use_slam_arg,
        gazebo, 
        controller, 
        joystick,
        #safety_stop, 
        localization, 
        slam, 
        navigation,
        #rviz_localization, 
        #rviz_slam, 
        rviz
    ])