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


    hardware_interface = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("navixbot_firmware"),
            "launch",
            "hardware_interface.launch.py"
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
            "use_python": "False", 
            "use_sim_time": "False"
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
            "use_sim_time": "False"
        }.items()
    )

    imu_driver_node = Node(
        package="navixbot_firmware", 
        executable="mpu6050_driver.py"
    )

    localization = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("navixbot_localization"), 
            "launch", 
            "global_localization.launch.py"
        ), 
        launch_arguments={
            "use_sim_time": "False"
        }.items(),
        condition=UnlessCondition(use_slam) #start global localization unless use_slam is set to true
    )

    slam = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("navixbot_mapping"), 
            "launch", 
            "slam.launch.py"
        ), 
        launch_arguments={
            "use_sim_time": "False"
        }.items(),
        condition=IfCondition(use_slam) #start slam if use_slam is set to true
    )

    safety_stop = Node(
        package="navixbot_utils", 
        executable="safety_stop", #cpp implementations, 
        output="screen"
    )

    laser_driver = IncludeLaunchDescription(
         os.path.join(
            get_package_share_directory("sllidar_ros2"), 
            "launch", 
            "sllidar_a1_launch.py"
        ), 
        launch_arguments={
            "serial_port": "/dev/rplidar", 
            "frame_id": "laser_link"
        }.items()
    )

    navigation = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("navixbot_navigation"), 
            "launch", 
            "navigation.launch.py"
        ), 
        launch_arguments={
            "use_sim_time": "False"
        }.items()
    )



    return LaunchDescription([
        use_slam_arg,
        hardware_interface, 
        laser_driver, 
        controller, 
        joystick,
        #imu_driver_node,
        #safety_stop, 
        localization, 
        slam, 
        navigation
    ])
