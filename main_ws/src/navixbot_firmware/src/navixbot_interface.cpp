#include "navixbot_firmware/navixbot_interface.hpp"
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>


namespace navixbot_firmware
{
navixbotInterface::navixbotInterface()
{
}

navixbotInterface::~navixbotInterface()
{
    if(arduino_.IsOpen())
    {
        try
        {
            arduino_.Close();
        }
        catch(...)
        {
            RCLCPP_FATAL_STREAM(rclcpp::get_logger("navixbotInterface"), "Something went wrong while closing the connection with the port" << port_);
        }
    }

}


CallbackReturn navixbotInterface::on_init(const hardware_interface::HardwareInfo & hardware_info)
{
    CallbackReturn result = hardware_interface::SystemInterface::on_init(hardware_info);
    if(result != CallbackReturn::SUCCESS) //return if result is other than true 
    {
        return result;
    }


    //try to get the parameter port
    try
    { 
        port_ = info_.hardware_parameters.at("port"); 
    }
    catch(const std::out_of_range &e)
    {
        RCLCPP_FATAL(rclcpp::get_logger("navixbotInterface"), "No Serial Port Provided! Aborting");
        return CallbackReturn::FAILURE;
    }


    //initialize the command and state vectors to the size of the joints(reserve memory)
    velocity_commands_.reserve(info_.joints.size());
    position_states_.reserve(info_.joints.size());
    velocity_states_.reserve(info_.joints.size());


    last_run_ = rclcpp::Clock().now(); //initialize to the current time

    return CallbackReturn::SUCCESS;


}

//define the state inferface
std::vector<hardware_interface::StateInterface> navixbotInterface::export_state_interfaces()
{
    std::vector<hardware_interface::StateInterface> state_interfaces;
    for(size_t i = 0; i< info_.joints.size(); i++)
    {
        state_interfaces.emplace_back(hardware_interface::StateInterface(info_.joints[i].name,
            hardware_interface::HW_IF_POSITION, &position_states_[i]));
        state_interfaces.emplace_back(hardware_interface::StateInterface(info_.joints[i].name,
            hardware_interface::HW_IF_VELOCITY, &velocity_states_[i]));        
    }

    return state_interfaces;
}


//define the command interface
std::vector<hardware_interface::CommandInterface> navixbotInterface::export_command_interfaces ()
{
    std::vector<hardware_interface::CommandInterface> command_interfaces;
    for(size_t i = 0; i< info_.joints.size(); i++)
    {
        command_interfaces.emplace_back(hardware_interface::CommandInterface(info_.joints[i].name, 
            hardware_interface::HW_IF_VELOCITY, &velocity_commands_[i]));


    }
    return command_interfaces;
}

//lifecycle node on_activate transition
CallbackReturn navixbotInterface::on_activate(const rclcpp_lifecycle::State &)
{
    RCLCPP_INFO(rclcpp::get_logger("navixbotInterface"), "Starting robot hardware...");
    velocity_commands_ = {0.0, 0.0}; //initialize to 0
    position_states_ = {0.0, 0.0}; //initalize to 0
    velocity_states_ = {0.0, 0.0}; //initialize to 0
    
    try
    {
        arduino_.Open(port_);
        arduino_.SetBaudRate(LibSerial::BaudRate::BAUD_115200);
    }
    catch(...)
    {
        RCLCPP_FATAL_STREAM(rclcpp::get_logger("navixbotInterface"), "Something went wrong while interacting with port" << port_);
        return CallbackReturn::FAILURE;
    }

    RCLCPP_INFO(rclcpp::get_logger("navixbotInterface"), "Hardware started, ready to take commands");
    return CallbackReturn::SUCCESS;
}

//lifecycle node on_deactivate transition
CallbackReturn navixbotInterface::on_deactivate(const rclcpp_lifecycle::State &)
{
    RCLCPP_INFO(rclcpp::get_logger("navixbotInterface"), "Stopping robot hardware...");
    if(arduino_.IsOpen())
    {
        try
        {
            arduino_.Close();
        }
        catch(...)
        {
            RCLCPP_FATAL_STREAM(rclcpp::get_logger("navixbotInterface"), "Something went wrong while closing the port" << port_);
            //return CallbackReturn::FAILURE;
        }
    }
    RCLCPP_INFO(rclcpp::get_logger("navixbotInterface"), "Hardware stopped");
    return CallbackReturn::SUCCESS;
}

//Main logic for the command and state interfaces
hardware_interface::return_type navixbotInterface::read(const rclcpp::Time &, const rclcpp::Duration &)
{
    if(arduino_.IsDataAvailable()) //if data is available from the arduino
    {
        auto dt = (rclcpp::Clock().now() - last_run_).seconds(); //calculate delta time in seconds (current time - last run time)
        std::string message;
        arduino_.ReadLine(message);
        std::stringstream ss(message);
        std::string res;
        int multiplier = 1; //positive(clockwise), negative(anticlockwise)
        while(std::getline(ss, res, ',')) //separation by comma
        {
            multiplier = res.at(1) == 'p' ? 1 : -1; //set the multiplier accordingly
            if(res.at(0) == 'r')
            {
                velocity_states_.at(1) = multiplier * std::stod(res.substr(2, res.size())); //convert string to double and assign

                //calculate the position as deltheta = angular velocity * deltime, accumulate it
                position_states_.at(1) += velocity_states_.at(1) * dt; //
            }
            else if(res.at(0) == 'l')
            {
                velocity_states_.at(0) = multiplier * std::stod(res.substr(2, res.size())); //convert string to double and assign

                //calculate the position as deltheta = angular velocity * deltime, accumulate it
                position_states_.at(0) += velocity_states_.at(0) * dt; //
            }
        }

        last_run_ = rclcpp::Clock().now(); //update the last_run_ support variable for position calculation

    }
    return hardware_interface::return_type::OK;
}

hardware_interface::return_type navixbotInterface::write(const rclcpp::Time &, const rclcpp::Duration &)
{
    std::stringstream message_stream;
    char right_wheel_sign = velocity_commands_.at(1) >=0 ? 'p' : 'n';  //if velocity command for right wheel is >0 then positive rotation/cw
    char left_wheel_sign = velocity_commands_.at(0) >=0 ? 'p' : 'n';  //if velocity command for left wheel is >0 then positive rotation/cw

    //to make all the strings that will be sent to the arduino of uniform size
    std::string compensate_zeros_right = "";
    std::string compensate_zeros_left = "";

    if(std::abs(velocity_commands_.at(1)) <10.0)
    {
        compensate_zeros_right = "0"; // add one Zero(0) if <10
    }
    else
    {
        compensate_zeros_right = ""; //add nothing
    }

    if(std::abs(velocity_commands_.at(0)) <10.0)
    {
        compensate_zeros_left = "0";
    }
    else
    {
        compensate_zeros_left = "";
    }

    // concatenate it in the desired form to be sent to the arduino
    message_stream << std::fixed <<std::setprecision(2) << 
        "r" << right_wheel_sign << compensate_zeros_right << std::abs(velocity_commands_.at(1)) <<
        ",l" << left_wheel_sign << compensate_zeros_left << std::abs(velocity_commands_.at(0)) << ",";


    //try to send the message to the arduino
    try
    {
        arduino_.Write(message_stream.str());
    }
    catch(...)
    {
        RCLCPP_ERROR_STREAM(rclcpp::get_logger("navixbotInterface"), "Something went wrong while sending the message " << 
            message_stream.str() << "on the port " << port_);

        return hardware_interface::return_type::ERROR;

    }

    return hardware_interface::return_type::OK;
}

};



//export as a plugin for the ROS2 control plugin
PLUGINLIB_EXPORT_CLASS(navixbot_firmware::navixbotInterface, hardware_interface::SystemInterface)
