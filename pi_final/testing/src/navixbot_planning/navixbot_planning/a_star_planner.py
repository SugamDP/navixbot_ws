#!/usr/bin/env python3
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped, Pose
import rclpy.time
from tf2_ros import Buffer, TransformListener, LookupException
from queue import PriorityQueue

#define a class to assist Dijkstra's Algorithm, represents girds on the OccupancyGrid
class GraphNode:
    def __init__(self, x, y, cost=0, heuristic=0, prev=None):
        self.x = x
        self.y = y
        self.cost = cost
        self.heuristic = heuristic
        self.prev = prev
    
    #operator overloading 
    def __lt__(self, other):
        return (self.cost + self.heuristic) < (other.cost + other.heuristic)
    
    def __eq__(self, other):
        return self.x == other.x and self.y == other.y 
    
    def __hash__(self):
        return hash((self.x, self.y))
    
    def __add__(self, other):
        return GraphNode(self.x + other[0], self.y + other[1])



class AStarPlanner(Node):
    def __init__(self): 
        super().__init__("a_start_node")

        #set qos for subscriber to properly recveive the map 
        map_qos = QoSProfile(depth=10)
        map_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.map_sub = self.create_subscription(OccupancyGrid, "/costmap", self.map_callback, map_qos) #publisher to the map

        #create a subscriber to subscribe to the goal pose received
        self.pose_sub = self.create_subscription(PoseStamped, "/goal_pose", self.goal_callback, 10)

        #create a publisher to publish the path computed by Dijkstra's Algorithm
        self.path_pub = self.create_publisher(Path, "/a_star/path", 10)

        #create a publisher to publish the map
        self.map_pub = self.create_publisher(OccupancyGrid, "/a_star/visited_map", 10)


        self.map_ = None
        self.visited_map_ = OccupancyGrid()

        #to compute the current position of the robot
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)


    def map_callback(self, map_msg: OccupancyGrid):
        self.map_ = map_msg
        self.visited_map_.header.frame_id = map_msg.header.frame_id
        self.visited_map_.info = map_msg.info
        self.visited_map_.data = [-1] * (map_msg.info.height * map_msg.info.width) #initialize all the cells to unknown (-1)

    def goal_callback(self, pose: PoseStamped):

        #check if map is received
        if self.map_ is None:
            self.get_logger().error("No map received!")
            return
        
        #initialize again for a new goal 
        self.visited_map_.data = [-1] * (self.visited_map_.info.height * self.visited_map_.info.width)

        #try to compute the transform of the base_footprint from the map
        try:
            map_to_base_tf = self.tf_buffer.lookup_transform(self.map_.header.frame_id, "base_footprint", rclpy.time.Time())
        except LookupException:
            self.get_logger().error("Could not transform from map to base_footprint")
            return
        

        #convert it to a Pose object
        map_to_base_pose = Pose()
        map_to_base_pose.position.x = map_to_base_tf.transform.translation.x
        map_to_base_pose.position.y = map_to_base_tf.transform.translation.y
        map_to_base_pose.orientation = map_to_base_tf.transform.rotation


        #call the plan function
        path = self.plan(map_to_base_pose, pose.pose)

        #publish the path if the path is returned
        if path.poses:
           self.get_logger().info("Shortest path found")
           self.path_pub.publish(path)
        else:
            self.get_logger().warn("No path found to the goal.")
         


    def plan(self, start, goal):

        #define the neighbours (left, right, top, bottom)
        explore_directions = [(-1, 0), (1, 0), (0, 1), (0, -1)] 
        pending_nodes = PriorityQueue()
        visited_nodes = set() #to keep track of the visited nodes
        start_node = self.world_to_grid(start)
        goal_node = self.world_to_grid(goal)

        #compute the heuristic (manhattan distance)
        start_node.heuristic = self.manhattan_distance(start_node, goal_node)

        #put the starting node on the priority queue
        pending_nodes.put(start_node)

        #start exploring
        while not pending_nodes.empty() and rclpy.ok():
            #extract a node from the Priority Queue (automatically based on overloaded <)
            active_node = pending_nodes.get()

            #check if the active_node (Extracted from PQ) is the Goal Node
            if active_node == goal_node:
                break

            #if not, explore the neighbours that are in the explore_directions vector
            for dir_x, dir_y in explore_directions:
                new_node: GraphNode = active_node + (dir_x, dir_y) #create a new nodedon 
                #check if the new node hasn't been visited yet and is valid and is free (0)
                if (new_node not in visited_nodes and self.pose_on_map(new_node) and 
                    0 <= self.map_.data[self.pose_to_cell(new_node)] < 99):

                    new_node.cost = active_node.cost + 1 + self.map_.data[self.pose_to_cell(new_node)]#consider all the edges are of unit cost
                    new_node.heuristic = self.manhattan_distance(new_node, goal_node) # compute the heuristic
                    new_node.prev = active_node #set the parent node
                    pending_nodes.put(new_node) #put it on the PQ 
                    visited_nodes.add(new_node)
            
            #update the visited map
            self.visited_map_.data[self.pose_to_cell(active_node)] = -106
            self.map_pub.publish(self.visited_map_) #visit it


        #reconstruct the path, traverse backwards from the final destination (active_node)
        path = Path()
        path.header.frame_id = self.map_.header.frame_id

        #backward propagate from the destination to source
        while active_node and active_node.prev and rclpy.ok():
            last_pose: Pose = self.grid_to_world(active_node)
            last_pose_stamped = PoseStamped()
            last_pose_stamped.header.frame_id = self.map_.header.frame_id
            last_pose_stamped.pose = last_pose
            path.poses.append(last_pose_stamped)
            active_node = active_node.prev

        path.poses.reverse()
        return path


    #function to convert a pose on world coordinates to a grid on the OccupancyGrid
    def world_to_grid(self, pose:Pose) -> GraphNode:
        grid_x = int ((pose.position.x - self.map_.info.origin.position.x) / self.map_.info.resolution)
        grid_y = int ((pose.position.y - self.map_.info.origin.position.y) / self.map_.info.resolution)
        return GraphNode(grid_x, grid_y)
    
    #function to check if the grid actually lies inside the OccupancyGrid
    def pose_on_map(self, node: GraphNode):
        return 0 <= node.x <self.map_.info.width and 0 <= node.y < self.map_.info.height
    
    #function to return the actual cell corresponding to the grid
    def pose_to_cell(self, node: GraphNode):
        return node.y * self.map_.info.width + node.x
    
    #function to return the world coordinates Pose corresponding to a grid
    def grid_to_world(self, node: GraphNode) -> Pose:
        pose = Pose()
        pose.position.x = node.x * self.map_.info.resolution + self.map_.info.origin.position.x
        pose.position.y = node.y * self.map_.info.resolution + self.map_.info.origin.position.y
        return pose
    
    #function to calculate the manhattan distance for heuristic
    def manhattan_distance(self, node: GraphNode, goal_node: GraphNode):
        return abs(node.x - goal_node.x) + abs(node.y - goal_node.y)  #return the manhattan distance

def main():
    rclpy.init()
    node = AStarPlanner()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == "__main__":
    main()



