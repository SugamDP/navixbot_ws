#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path
from geometry_msgs.msg import Twist, PoseStamped, Pose
from tf2_ros import Buffer, TransformListener
import rclpy.time
from tf_transformations import quaternion_matrix, concatenate_matrices, quaternion_from_matrix, translation_from_matrix, inverse_matrix

class PurePursuit(Node):
    def __init__(self):
        super().__init__("pure_pursuit_motion_planner")
        
        #define the parameters for pure pursuit motion planning
        self.declare_parameter("look_ahead_distance", 0.5)
        self.declare_parameter("max_linear_velocity", 0.3)
        self.declare_parameter("max_angular_velocity", 1.0)

        #read the runtime values of the parameters
        self.look_ahead_distance = self.get_parameter("look_ahead_distance").value
        self.max_linear_velocity = self.get_parameter("max_linear_velocity").value
        self.max_angular_velocity = self.get_parameter("max_angular_velocity").value

        #create a subscription to the path
        self.path_sub = self.create_subscription(Path, "/a_star/path", self.path_callback, 10)
        
        #create a publisher to publish the computed cmd_vel
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        
        #create a publisher to publish the carrot pose 
        self.carrot_pose_pub = self.create_publisher(PoseStamped, "/pure_pursuit/carrot", 10)

        #to compute the tf 
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        #pd control logic that runs at 10Hz
        self.timer = self.create_timer(0.1, self.control_loop)

        #to store the plan (path)
        self.global_plan = None

    def path_callback(self, path: Path):
        self.global_plan = path
    

    def control_loop(self):
        #check if the global plan is valid and poses exist
        if not self.global_plan or not self.global_plan.poses:
            return
        
        #try to compute the current pose of the robot
        try:
            robot_pose_transform = self.tf_buffer.lookup_transform("odom", "base_footprint", rclpy.time.Time())
        except Exception as ex:
            self.get_logger().warn(f"Could not transform  : {ex}")
            return
        
        #since the global planner expressed with respect to /map, we transform each pose on the global plan with respect to the /odom
        if not self.transform_plan(robot_pose_transform.header.frame_id):
            self.get_logger().error("Unable to transform Plan in the robot's frame")
            return
        
        #convert the robot_pose_transform to PoseStamped Object
        robot_pose = PoseStamped()
        robot_pose.header.frame_id = robot_pose_transform.header.frame_id
        robot_pose.pose.position.x = robot_pose_transform.transform.translation.x
        robot_pose.pose.position.y = robot_pose_transform.transform.translation.y
        robot_pose.pose.orientation = robot_pose_transform.transform.rotation
        
        #compute the carrot pose along the path than is at the Lookahead Distance
        carrot_pose: PoseStamped = self.get_carrot_pose(robot_pose)

        #compute the error
        dx = carrot_pose.pose.position.x - robot_pose.pose.position.x
        dy = carrot_pose.pose.position.y - robot_pose.pose.position.y
        distance = math.sqrt(dx * dx + dy * dy) 

        if distance <=0.1:
            self.get_logger().info("Goal Reached!")
            self.global_plan.poses.clear() #Clear the Global Plan
            return
        
        #Publish the carrot pose 
        self.carrot_pose_pub.publish(carrot_pose)

        #Compute the robot_tf transformation matrix
        robot_tf = quaternion_matrix([
            robot_pose.pose.orientation.x, 
            robot_pose.pose.orientation.y,
            robot_pose.pose.orientation.z, 
            robot_pose.pose.orientation.w,  
        ])
        robot_tf[0][3] = robot_pose.pose.position.x
        robot_tf[1][3] = robot_pose.pose.position.y

        #Compute the carrot_pose transformation matrix
        carrot_pose_tf = quaternion_matrix([
            carrot_pose.pose.orientation.x, 
            carrot_pose.pose.orientation.y,
            carrot_pose.pose.orientation.z, 
            carrot_pose.pose.orientation.w,  
        ])
        carrot_pose_tf[0][3] = carrot_pose.pose.position.x
        carrot_pose_tf[1][3] = carrot_pose.pose.position.y

        #compute the required transformation to reach the carrot_pose from robot_pose
        carrot_pose_robot_tf = concatenate_matrices(inverse_matrix(robot_tf), carrot_pose_tf)

        #convert the required transformation matrix into PoseStamped (carrot_pose_robot_tf --> carrot_pose_robot)
        carrot_pose_robot = PoseStamped()
        carrot_pose_robot.pose.position.x = carrot_pose_robot_tf[0][3]
        carrot_pose_robot.pose.position.y = carrot_pose_robot_tf[1][3]
        carrot_pose_robot.pose.position.z = carrot_pose_robot_tf[2][3]
        quaternion = quaternion_from_matrix(carrot_pose_robot_tf)
        carrot_pose_robot.pose.orientation.x = quaternion[0]
        carrot_pose_robot.pose.orientation.y = quaternion[1]
        carrot_pose_robot.pose.orientation.z = quaternion[2]
        carrot_pose_robot.pose.orientation.w = quaternion[3]

        #call the function that finds the curvature of the arc that connects the current pose of the robot to the carrot pose
        curvature = self.get_curvature(carrot_pose_robot.pose)
        
        cmd_vel = Twist()
        cmd_vel.linear.x = self.max_linear_velocity # max along linear x
        cmd_vel.angular.z = curvature * self.max_angular_velocity # curvature * max along angular z

        self.cmd_pub.publish(cmd_vel)#publish the cmd velocity



    #function to trasnform the plan with respect to the specified frame
    def transform_plan(self, frame):
        if self.global_plan.header.frame_id == frame:
            return True
        
        #try to compute the transform
        try:
            transform = self.tf_buffer.lookup_transform(frame, self.global_plan.header.frame_id, rclpy.time.Time())
        except Exception as ex:
            self.get_logger().error(f"Couldn't trasnform plan from frame {self.global_plan.header.frame_id} to {frame}: {ex}")
            return False
        
        #convert the rotation component of transform (x, y, z, w) to a transformation matrix
        transform_matrix = quaternion_matrix([transform.transform.rotation.x,
                                              transform.transform.rotation.y, 
                                              transform.transform.rotation.z, 
                                              transform.transform.rotation.w])
        #include the translational components
        transform_matrix[0][3] = transform.transform.translation.x
        transform_matrix[1][3] = transform.transform.translation.y

        #iterate over each pose and apply the transformation
        for pose in self.global_plan.poses:
            
            #convert it into transformation matrix, too
            pose_matrix = quaternion_matrix([pose.pose.orientation.x, 
                                             pose.pose.orientation.y,
                                             pose.pose.orientation.z,
                                             pose.pose.orientation.w])
            #include the translational components
            pose_matrix[0][3] = pose.pose.position.x
            pose_matrix[1][3] = pose.pose.position.y

            #concatenate the matrices and store the resultant transformed pose 
            transformed_pose = concatenate_matrices(pose_matrix, transform_matrix)

            #update the pose
            #obtain orientation (quaternion) from the matrix
            [pose.pose.orientation.x, pose.pose.orientation.y, 
             pose.pose.orientation.z, pose.pose.orientation.w] = quaternion_from_matrix(transformed_pose)
            #obtain the translational components from the matrix
            [pose.pose.position.x, pose.pose.position.y, pose.pose.position.z] = translation_from_matrix(transformed_pose)
            
            #update the frame id
            pose.header.frame_id = frame
        
        #update the frame id of the global plan
        self.global_plan.header.frame_id = frame
        return True

    #function to compute the carrot pose along the path
    def get_carrot_pose(self, robot_pose: PoseStamped):
        carrot_pose = self.global_plan.poses[-1] #final pose along the path (Destination)
        for pose in reversed(self.global_plan.poses): #interate in reversed manner (last to first)
            dx = pose.pose.position.x - robot_pose.pose.position.x
            dy = pose.pose.position.y - robot_pose.pose.position.y
            distance = math.sqrt(dx * dx + dy * dy) #calculate the Eucleidian Distance
            #if the distance is greater than look ahead distance then keep on iterating
            if distance > self.look_ahead_distance:
                carrot_pose = pose
            else:
                break #distance <=look ahead distance, next pose is obtained
        return carrot_pose
    

    #function that finds the curvature of the arc that connects the current pose of the robot to the carrot pose
    def get_curvature(self, carrot_pose: Pose):
        #the pose received by this function is the Pose Corresponding to the transformation required to reach carrot pose from robot pose
        L = carrot_pose.position.x ** 2 + carrot_pose.position.y ** 2 #compute the eucleidian distance (L)

        #check for the threshold
        if L > 0.001:
            return 2.0 * carrot_pose.position.y / L
        else:
            return 0.0


def main():
    rclpy.init()
    pure_pursuit_motion_planner = PurePursuit()
    rclpy.spin(pure_pursuit_motion_planner)
    rclpy.shutdown()

if __name__ == "__main__":
    main()




