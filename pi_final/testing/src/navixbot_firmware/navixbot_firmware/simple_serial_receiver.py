#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import serial

class SimpleSerialReceiver(Node):
    def __init__(self):
        super().__init__("simple_serial_receiver")

        self.pub_ = self.create_publisher(String, "serial_receiver", 10)
        self.frequency_ = 0.01
        self.get_logger().info("Publishing at %d Hz" % (1/self.frequency_))

        #parameters to configure the port where the arduino is connected and the baud rate
        self.declare_parameter("port", "/dev/ttyUSB0")
        self.declare_parameter("baud_rate", 115200)

        #fetch the values of the parameters
        self.port_ = self.get_parameter("port").value 
        self.baudrate_ = self.get_parameter("baud_rate").value

        self.arduino_ = serial.Serial(port=self.port_, baudrate=self.baudrate_)

        self.timer_ = self.create_timer(self.frequency_, self.timerCallback) #timer callback function

    def timerCallback(self):
        if rclpy.ok() and self.arduino_.is_open:  #check if the node is alive and the connection still exists to the arduino
            data = self.arduino_.readline()
            #try to decode the message
            try:
                data.decode("utf-8")
            except:
                return #return if unsuccessful
            
            msg = String()
            msg.data = str(data)
            self.pub_.publish(msg) #publish the received message

def main():
    rclpy.init()
    simple_serial_receiver = SimpleSerialReceiver()
    rclpy.spin(simple_serial_receiver)
    simple_serial_receiver.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()