#ifndef navixbot_INTERFACE_HPP     //header guards
#define navixbot_INTERFACE_HPP


#include <rclcpp/rclcpp.hpp>
#include <hardware_interface/system_interface.hpp> 
#include <rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp> 
#include <rclcpp_lifecycle/state.hpp>
#include <libserial/SerialPort.h>

#include <vector>
#include <string>

namespace navixbot_firmware //define a namespace
{
    
//create an alias for the return type so that it becomes easy to declare later on
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class navixbotInterface : public hardware_interface::SystemInterface
{
public:

    navixbotInterface();
    virtual ~navixbotInterface();

    // lifecycle node transition functions override
    virtual CallbackReturn on_activate(const rclcpp_lifecycle::State &previous_state) override;

    virtual CallbackReturn on_deactivate(const rclcpp_lifecycle::State &previous_state) override;


    virtual CallbackReturn on_init(const hardware_interface::HardwareInfo & hardware_info) override;

    virtual std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

    virtual std::vector<hardware_interface::CommandInterface> export_command_interfaces () override;

    virtual hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;

    virtual hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:

    LibSerial::SerialPort arduino_;

    std::string port_;

    std::vector<double> velocity_commands_; //vector to store the velocity commands sent to the motors
    std::vector<double> position_states_;   //vector to store position state feedback from the motors
    std::vector<double> velocity_states_;   //vector to store velocity state feedback from the motors

    rclcpp::Time last_run_; //support to calculate the position


};



    
};





#endif