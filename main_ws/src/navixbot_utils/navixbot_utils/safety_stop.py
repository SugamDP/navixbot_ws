#!/usr/bin/env python3
import math
from enum import Enum
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from twist_mux_msgs.action import JoyTurbo
from visualization_msgs.msg import Marker, MarkerArray

#define an enum
class State(Enum):
    FREE = 0
    WARNING = 1
    DANGER = 2


class SafetyStop(Node):
    def __init__(self):
        super().__init__("safety_stop")

        #define the parameters for this node
        self.declare_parameter("danger_distance", 0.2)#the danger distance
        self.declare_parameter("warning_distance", 0.6)#the warning distance
        self.declare_parameter("scan_topic", "scan")#the topic of the scan
        self.declare_parameter("safety_stop_topic", "safety_stop")#the lock topic of twist-mux

        #fetch the runtime values of the parameters
        self.danger_distance = self.get_parameter("danger_distance").get_parameter_value().double_value
        self.warning_distance = self.get_parameter("warning_distance").get_parameter_value().double_value
        self.scan_topic = self.get_parameter("scan_topic").get_parameter_value().string_value
        self.safety_stop_topic = self.get_parameter("safety_stop_topic").get_parameter_value().string_value

        #define the subscribers to the laser readings and the publisher to safety stop
        self.laser_sub = self.create_subscription(LaserScan, self.scan_topic, self.laser_callback, 10)
        self.safety_stop_pub = self.create_publisher(Bool, self.safety_stop_topic, 10)

        #define a publisher to publish the MarkerArray to mark the zones
        self.zones_pub = self.create_publisher(MarkerArray, "zones", 10)

        #define the clients to the Turbo Interfaces of twist-mux
        self.decrease_speed_client = ActionClient(self, JoyTurbo, "joy_turbo_decrease")
        self.increase_speed_client = ActionClient(self, JoyTurbo, "joy_turbo_increase")


        #wait for the servers to be up and runninng , ready to serve for goals
        while not self.decrease_speed_client.wait_for_server(timeout_sec=1.0) and rclpy.ok():
            self.get_logger().warn("Action /joy_turbo_decrease not available! Waiting..")
        while not self.increase_speed_client.wait_for_server(timeout_sec=1.0) and rclpy.ok():
            self.get_logger().warn("Action /joy_turbo_increase not available! Waiting..")


        #initialize current state to FREE
        self.state = State.FREE
        #support variable to keep track of the previous State
        self.prev_state = State.FREE

        #support variable to check if it is the first scan message
        self.is_first_msg = True

        #define an instance of MarkerArray
        self.zones = MarkerArray()

        #define an instance of Marker 
        warning_zone = Marker()
        warning_zone.id = 0
        warning_zone.action = Marker.ADD #add to visualization
        warning_zone.type = Marker.CYLINDER #define as cylinder
        warning_zone.scale.z = 0.001 #scale along z to reduce the thickness, make it identical to a circle
        warning_zone.scale.x = self.warning_distance * 2 #scale on x to twice the warning distance (diameter)
        warning_zone.scale.y = self.warning_distance * 2
        warning_zone.color.r = 1.0
        warning_zone.color.g = 0.984
        warning_zone.color.b = 0.0
        warning_zone.color.a = 0.5

        danger_zone = Marker()
        danger_zone.id = 1
        danger_zone.action = Marker.ADD
        danger_zone.type = Marker.CYLINDER 
        danger_zone.scale.z = 0.001 
        danger_zone.scale.x = self.danger_distance * 2 
        danger_zone.scale.y = self.danger_distance * 2
        danger_zone.color.r = 1.0
        danger_zone.color.g = 0.0
        danger_zone.color.b = 0.0
        danger_zone.color.a = 0.5
        danger_zone.pose.position.z = 0.01 # introduce 1 cm distance along z to prevent overlapping of two markers
        self.zones.markers = [warning_zone, danger_zone]



    def laser_callback(self, msg: LaserScan):
        self.state = State.FREE

        for range_value in msg.ranges:
            #check if range_value is not infinite and range_value is inside the warning_distance 
            if not math.isinf(range_value) and range_value <= self.warning_distance:
                self.state = State.WARNING
                if range_value <= self.danger_distance: #if the distance is also inside the danger_distance
                    #set the state to DANGER
                    self.state = State.DANGER
                    break

        if self.state!=self.prev_state:
            #create a Bool object to store the value to be published on the lock topic
            is_safety_stop = Bool()

            #if the robot is inside the warning_distance then call the decrease turbo of twist-mux
            if self.state == State.WARNING:
                is_safety_stop.data = False
                self.zones.markers[0].color.a = 1.0 #position zero of self.zones is warning_zone marker
                self.zones.markers[1].color.a = 0.5
                self.decrease_speed_client.send_goal_async(JoyTurbo.Goal())

            #if the robot is inside of the danger_distance, lock the twist-mux
            elif self.state == State.DANGER:
                self.zones.markers[0].color.a = 1.0
                self.zones.markers[1].color.a = 1.0
                is_safety_stop.data = True #lock the twist-mux

            #if the state is free then unlock the lock and also call the increase turbo of twist-mux
            elif self.state == State.FREE:
                self.zones.markers[0].color.a = 0.5
                self.zones.markers[1].color.a = 0.5
                is_safety_stop.data = False #unlock the twist-mux
                self.increase_speed_client.send_goal_async(JoyTurbo.Goal())

            #update the support variable
            self.prev_state = self.state

            self.safety_stop_pub.publish(is_safety_stop)

        #if it is the first scan from laser scanner then update the frame id of markers to the frame id of the scan message received
        if self.is_first_msg:
            for zone in self.zones.markers:
                zone.header.frame_id = msg.header.frame_id
            
            self.is_first_msg = False #set to false after the first scan message is obtained
        

        #Publish the MarkerArray Message
        self.zones_pub.publish(self.zones) 

def main():
    rclpy.init()
    node = SafetyStop()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()  
