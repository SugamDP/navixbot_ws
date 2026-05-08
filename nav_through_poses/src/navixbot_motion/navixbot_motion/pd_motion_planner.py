#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path
from geometry_msgs.msg import Twist, PoseStamped
from tf2_ros import Buffer, TransformListener
import rclpy.time
from tf_transformations import quaternion_matrix, concatenate_matrices, quaternion_from_matrix, translation_from_matrix, inverse_matrix

class PDMotionPlanner(Node):
    def __init__(self):
        super().__init__("pd_motion_planner")
        
        #define the parameters for pd motion planning
        self.declare_parameter("kp", 2.0)
        self.declare_parameter("kd", 0.1)
        self.declare_parameter("step_size", 0.2)
        self.declare_parameter("max_linear_velocity", 0.3)
        self.declare_parameter("max_angular_velocity", 1.0)

        #read the runtime values of the parameters
        self.kp = self.get_parameter("kp").value
        self.kd = self.get_parameter("kd").value
        self.step_size = self.get_parameter("step_size").value
        self.max_linear_velocity = self.get_parameter("max_linear_velocity").value
        self.max_angular_velocity = self.get_parameter("max_angular_velocity").value

        #create a subscription to the path
        self.path_sub = self.create_subscription(Path, "/a_star/path", self.path_callback, 10)
        
        #create a publisher to publish the computed cmd_vel
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        
        #create a publisher to publish the next Pose
        self.next_pose_pub = self.create_publisher(PoseStamped, "/pd/next_pose", 10)

        #to compute the tf 
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        #pd control logic that runs at 10Hz
        self.timer = self.create_timer(0.1, self.control_loop)

        #to store the plan (path)
        self.global_plan = None

        #support variables for PD Motion Planner
        self.prev_angular_error = 0.0
        self.prev_linear_error = 0.0
        self.last_cycle_time = self.get_clock().now()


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
        
        #compute the next pose of the robot along the path than is less than the step size
        next_pose: PoseStamped = self.get_next_pose(robot_pose)

        #compute the error
        dx = next_pose.pose.position.x - robot_pose.pose.position.x
        dy = next_pose.pose.position.y - robot_pose.pose.position.y
        distance = math.sqrt(dx * dx + dy * dy) 

        if distance <=0.1:
            self.get_logger().info("Goal Reached!")
            self.global_plan.poses.clear() #Clear the Global Plan
            return
        
        #Publish the next pose 
        self.next_pose_pub.publish(next_pose)

        #Compute the robot_tf transformation matrix
        robot_tf = quaternion_matrix([
            robot_pose.pose.orientation.x, 
            robot_pose.pose.orientation.y,
            robot_pose.pose.orientation.z, 
            robot_pose.pose.orientation.w,  
        ])
        robot_tf[0][3] = robot_pose.pose.position.x
        robot_tf[1][3] = robot_pose.pose.position.y

        #Compute the next_pose transformation matrix
        next_pose_tf = quaternion_matrix([
            next_pose.pose.orientation.x, 
            next_pose.pose.orientation.y,
            next_pose.pose.orientation.z, 
            next_pose.pose.orientation.w,  
        ])
        next_pose_tf[0][3] = next_pose.pose.position.x
        next_pose_tf[1][3] = next_pose.pose.position.y

        #compute the required transformation to reach the next_pose from robot_pose
        next_pose_robot_tf = concatenate_matrices(inverse_matrix(robot_tf), next_pose_tf)

        #extract the errors (linear along x, angular along y)
        linear_error = next_pose_robot_tf[0][3]
        angular_error = next_pose_robot_tf[1][3]

        #derivative parameter of PD CONTROLLER
        dt = (self.get_clock().now() - self.last_cycle_time).nanoseconds * 1e-9
        linear_error_derivative = (linear_error - self.prev_linear_error) / dt
        angular_error_derivative = (angular_error - self.prev_angular_error) / dt

        #generate the command velocity
        cmd_vel = Twist()

        #bound the velocities to the limits
        cmd_vel.linear.x = max(
            -self.max_linear_velocity, 
            min(self.kp * linear_error + self.kd * linear_error_derivative, self.max_linear_velocity))
        
        cmd_vel.angular.z = max(
            -self.max_angular_velocity, 
            min(self.kp * angular_error + self.kd * angular_error_derivative, self.max_angular_velocity))
        
        self.cmd_pub.publish(cmd_vel)#publish the velocity

        #update the support variables
        self.prev_linear_error = linear_error
        self.prev_angular_error = angular_error
        self.last_cycle_time = self.get_clock().now()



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

    #function to compute the next pose along the path
    def get_next_pose(self, robot_pose: PoseStamped):
        next_pose = self.global_plan.poses[-1] #final pose along the path (Destination)
        for pose in reversed(self.global_plan.poses): #interate in reversed manner (last to first)
            dx = pose.pose.position.x - robot_pose.pose.position.x
            dy = pose.pose.position.y - robot_pose.pose.position.y
            distance = math.sqrt(dx * dx + dy * dy) #calculate the Eucleidian Distance
            #if the distance is greater than step size then keep on iterating
            if distance > self.step_size:
                next_pose = pose
            else:
                break #distance <=step size, next pose is obtained
        return next_pose



def main():
    rclpy.init()
    pd_motion_planner = PDMotionPlanner()
    rclpy.spin(pd_motion_planner)
    rclpy.shutdown()

if __name__ == "__main__":
    main()




