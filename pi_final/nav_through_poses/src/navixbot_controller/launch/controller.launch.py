from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition, UnlessCondition
 

#function for opaque function, to pass the real time values to the noisy_controller
def noisy_controller(context, *args, **kwargs):
    use_sim_time = LaunchConfiguration("use_sim_time")
    wheel_radius = float(LaunchConfiguration("wheel_radius").perform(context))
    wheel_separation = float(LaunchConfiguration("wheel_separation").perform(context))
    wheel_radius_error = float(LaunchConfiguration("wheel_radius_error").perform(context))
    wheel_separation_error = float(LaunchConfiguration("wheel_separation_error").perform(context))
    use_python = LaunchConfiguration("use_python")
    
    noisy_controller_py = Node(
        package="navixbot_controller",
        executable="noisy_controller.py",
        parameters=[
            {"wheel_radius": wheel_radius + wheel_radius_error,
             "wheel_separation": wheel_separation + wheel_separation_error, 
             "use_sim_time":use_sim_time}],
        condition=IfCondition(use_python)
    )
    noisy_controller_cpp = Node(
        package="navixbot_controller",
        executable="noisy_controller",
        parameters=[
            {"wheel_radius": wheel_radius + wheel_radius_error,
             "wheel_separation": wheel_separation + wheel_separation_error, 
             "use_sim_time": use_sim_time}],
        condition=UnlessCondition(use_python)
    )

    return[
        noisy_controller_py,
        noisy_controller_cpp
    ]



def generate_launch_description():

    #arg for using sim time

    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="True",
    )


    #arg to decide whether to use the python simple_controller node or not
    use_python_arg = DeclareLaunchArgument(
        "use_python", 
        default_value="False"
    )

    #arg to set the wheel_radius parameter value of simple_controller
    wheel_radius_arg = DeclareLaunchArgument(
        "wheel_radius",
        default_value="0.033"
    )

    #arg to set the wheel_separation parameter value of simple_controller
    wheel_separation_arg = DeclareLaunchArgument(
        "wheel_separation",
        default_value="0.17"
    )

    #arg to decide whether to use custom simple controller created or diff drive controller under ros2 controllers package
    use_simple_controller_arg = DeclareLaunchArgument(
        "use_simple_controller",
        default_value="True"
    )

    #arg to introduce wheel radius error
    wheel_radius_error_arg = DeclareLaunchArgument(
        "wheel_radius_error",
        default_value="0.005"
    )

    #arg to introduce wheel separation error
    wheel_separation_error_arg = DeclareLaunchArgument(
        "wheel_separation_error",
        default_value="0.02"
    )


    #fetch these values while launching 
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_python = LaunchConfiguration("use_python")
    wheel_radius = LaunchConfiguration("wheel_radius")
    wheel_separation = LaunchConfiguration("wheel_separation")
    use_simple_controller = LaunchConfiguration("use_simple_controller")



    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager", 
            "/controller_manager"
        ],
        parameters=[{"use_sim_time": use_sim_time}], 
    )

    #diff drive controller provided by package
    wheel_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "navixbot_controller",
            "--controller-manager", 
            "/controller_manager"
        ],
        condition=UnlessCondition(use_simple_controller), #launch diff drive template controller if not use_simple_controller i.e. it is false
        parameters=[{"use_sim_time": use_sim_time}], 
    )


    #custom made simple controller

    simple_controller = GroupAction(
        condition=IfCondition(use_simple_controller),
        actions=[
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=[
                    "simple_velocity_controller",
                    "--controller-manager", 
                    "/controller_manager"
                ],
            ),
            Node(
                package="navixbot_controller",
                executable="simple_controller.py",
                parameters=[{"wheel_radius": wheel_radius,
                            "wheel_separation": wheel_separation, 
                            "use_sim_time": use_sim_time}],
                condition=IfCondition(use_python)#launch python simple_controller if use_python is true 
            ),

            Node(
                package="navixbot_controller",
                executable="simple_controller",
                parameters=[{"wheel_radius": wheel_radius,
                            "wheel_separation": wheel_separation, 
                            "use_sim_time":use_sim_time}],
                condition=UnlessCondition(use_python)#launch cpp simple_controller unless use_python is true 
            )
        ]
    )

    #Opaque Function Class Object that takes  a function as arg
    noisy_controller_launch = OpaqueFunction(function=noisy_controller)


    

    return LaunchDescription(
        [
            use_sim_time_arg,
            use_python_arg,
            wheel_radius_arg,
            wheel_separation_arg,
            use_simple_controller_arg,
            wheel_radius_error_arg,
            wheel_separation_error_arg,
            joint_state_broadcaster_spawner,
            wheel_controller_spawner,
            simple_controller,
            #noisy_controller_launch,
        ]
    )
