#!/usr/bin/env python
import rospy
import actionlib

# Messages
from move_base_msgs.msg import MoveBaseAction, MoveBaseResult
from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped, Point
import tf2_ros

import numpy as np
import heapq
import math

# Visualization
from visualization_msgs.msg import Marker


class AStarPlanner:
    def __init__(self):
        rospy.init_node('global_planner')

        # Parameters
        self.costmap_topic = rospy.get_param('~costmap_topic', '/global_costmap/costmap')
        self.path_topic = rospy.get_param('~path_topic', '/global_plan')
        self.global_frame = rospy.get_param('~global_frame', 'map')
        
        self.map_data = None
        self.map_info = None
        self.resolution = 0.05
        self.origin_x = 0.0
        self.origin_y = 0.0
        self.width = 0
        self.height = 0

        # ROS 1 Action Server setup
        self._action_server = actionlib.SimpleActionServer(
            'navigate_to_pose',
            MoveBaseAction,
            execute_cb=self.execute_callback,
            auto_start=False
        )
        self._action_server.start()

        # Subscribers & Publishers
        rospy.Subscriber(self.costmap_topic, OccupancyGrid, self.map_callback)
        self.path_pub = rospy.Publisher(self.path_topic, Path, queue_size=10)
        self.search_viz_pub = rospy.Publisher('/planner/search_space', Marker, queue_size=10)

        rospy.loginfo("A* Search Visualization enabled on /planner/search_space")

        # TF2 Setup for ROS 1
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        rospy.loginfo("Global Planner (A*) Ready. Waiting for map...")

    def map_callback(self, msg):
        self.map_info = msg.info
        self.resolution = msg.info.resolution
        self.origin_x = msg.info.origin.position.x
        self.origin_y = msg.info.origin.position.y
        self.width = msg.info.width
        self.height = msg.info.height
        self.map_data = np.array(msg.data).reshape((self.height, self.width))

    def world_to_grid(self, wx, wy):
        gx = int((wx - self.origin_x) / self.resolution)
        gy = int((wy - self.origin_y) / self.resolution)
        return gx, gy

    def grid_to_world(self, gx, gy):
        wx = (gx * self.resolution) + self.origin_x + (self.resolution / 2.0)
        wy = (gy * self.resolution) + self.origin_y + (self.resolution / 2.0)
        return wx, wy

    def run_astar(self, start_grid, goal_grid):
        def heuristic(a, b):
            dx = abs(a[0] - b[0])
            dy = abs(a[1] - b[1])
            h = max(dx, dy) + (math.sqrt(2) - 1) * min(dx, dy)
            return h * 1.001
            
        open_set = []
        heapq.heappush(open_set, (0, start_grid))
        came_from = {}
        
        g_score = {start_grid: 0}
        f_score = {start_grid: heuristic(start_grid, goal_grid)}

        iterations = 0
        explored_for_viz = []

        while open_set:
            if rospy.is_shutdown():
                break

            current = heapq.heappop(open_set)[1]
            explored_for_viz.append((current[0], current[1]))
            iterations += 1

            if iterations % 50 == 0:
                self.publish_search_progress(
                    explored_for_viz, 
                    self.origin_x, 
                    self.origin_y, 
                    self.resolution
                )

            if current == goal_grid:
                clear_marker = Marker()
                clear_marker.header.frame_id = self.global_frame
                clear_marker.ns = "a_star_search"
                clear_marker.id = 0
                clear_marker.action = Marker.DELETEALL
                self.search_viz_pub.publish(clear_marker)

                return self.reconstruct_path(came_from, current)

            neighbors = [(0,1), (0,-1), (1,0), (-1,0), (1,1), (1,-1), (-1,1), (-1,-1)]
            
            for dx, dy in neighbors:
                neighbor = (current[0] + dx, current[1] + dy)
                
                # Check Bounds
                if not (0 <= neighbor[0] < self.width and 0 <= neighbor[1] < self.height):
                    continue
                
                cell_val = self.map_data[neighbor[1], neighbor[0]]
                
                # Strictly reject any cell that is NOT exactly 0 (free space)
                # This automatically handles weights of 100 and unknown space (-1)
                if cell_val != 0: 
                    continue
                
                dist = math.hypot(dx, dy)
                step_cost = dist
                tentative_g_score = g_score[current] + step_cost

                if neighbor not in g_score or tentative_g_score < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g_score
                    f_score[neighbor] = tentative_g_score + heuristic(neighbor, goal_grid)
                    heapq.heappush(open_set, (f_score[neighbor], neighbor))

        return None

    def reconstruct_path(self, came_from, current):
        path = [current]
        while current in came_from:
            current = came_from[current]
            path.append(current)
        path.reverse() 
        return path

    def publish_search_progress(self, explored_nodes, origin_x, origin_y, resolution):
        marker = Marker()
        marker.header.frame_id = self.global_frame
        marker.header.stamp = rospy.Time.now()
        marker.ns = "a_star_search"
        marker.id = 0
        marker.type = Marker.SPHERE_LIST 
        marker.action = Marker.ADD

        marker.scale.x = resolution * 0.6
        marker.scale.y = resolution * 0.6
        marker.scale.z = 0.01 

        marker.color.r = 0.8
        marker.color.g = 0.1
        marker.color.b = 1.0
        marker.color.a = 0.6

        for (cx, cy) in explored_nodes:
            p = Point()
            p.x = origin_x + (cx + 0.5) * resolution
            p.y = origin_y + (cy + 0.5) * resolution
            p.z = 0.025
            marker.points.append(p)

        self.search_viz_pub.publish(marker)

    def execute_callback(self, goal):
        rospy.loginfo("Received Nav Goal. Computing Path...")
        
        # ROS 1 MoveBaseAction format for goals
        goal_wx = goal.target_pose.pose.position.x
        goal_wy = goal.target_pose.pose.position.y
        rospy.loginfo("RAW Goal Received - World X: {}, World Y: {}".format(goal_wx, goal_wy))

        # Clear previous path
        empty_path = Path()
        empty_path.header.frame_id = self.global_frame
        empty_path.header.stamp = rospy.Time.now()
        self.path_pub.publish(empty_path)

        if self.map_data is None:
            rospy.logwarn("No Map received yet!")
            self._action_server.set_aborted()
            return

        # Get Start Position
        try:
            t = self.tf_buffer.lookup_transform(self.global_frame, 'base_link', rospy.Time(0), rospy.Duration(1.0))
            start_wx = t.transform.translation.x
            start_wy = t.transform.translation.y
        except Exception as e:
            rospy.logwarn("TF Lookup Failed: {}".format(e))
            start_wx, start_wy = 0.0, 0.0

        start_grid = self.world_to_grid(start_wx, start_wy)
        goal_grid = self.world_to_grid(goal_wx, goal_wy)

        # Immediate Goal Safety Check (No searching for nearest safe point)
        try:
            current_goal_cost = self.map_data[goal_grid[1]][goal_grid[0]]
            if current_goal_cost != 0:
                rospy.logwarn("Aborting: Goal cell ({}, {}) is occupied or unknown (Cost: {}).".format(
                    goal_grid[0], goal_grid[1], current_goal_cost))
                self._action_server.set_aborted()
                return
        except IndexError:
            rospy.logerr("Goal is outside map bounds!")
            self._action_server.set_aborted()
            return

        rospy.loginfo("Running A*: {} -> {}".format(start_grid, goal_grid))
        pixel_path = self.run_astar(start_grid, goal_grid)

        if not pixel_path:
            rospy.logwarn("A* failed to find a path!")
            self._action_server.set_aborted()
            return

        # Build ROS Path
        ros_path = Path()
        ros_path.header.frame_id = self.global_frame
        ros_path.header.stamp = rospy.Time.now()

        for (px, py) in pixel_path:
            wx, wy = self.grid_to_world(px, py)
            
            pose = PoseStamped()
            pose.header = ros_path.header
            pose.pose.position.x = wx
            pose.pose.position.y = wy
            pose.pose.position.z = 0.0 
            pose.pose.orientation.w = 1.0
            ros_path.poses.append(pose)
        
        # Check if preempted before publishing
        if self._action_server.is_preempt_requested():
            rospy.loginfo("Client requested cancel during math computation! Yielding to new goal.")
            self._action_server.set_preempted()
            return
            
        # Publish to APF
        self.path_pub.publish(ros_path)
        rospy.loginfo("Published Path with {} waypoints to APF.".format(len(ros_path.poses)))

        safe_goal_x = ros_path.poses[-1].pose.position.x
        safe_goal_y = ros_path.poses[-1].pose.position.y

        rospy.loginfo("Tracking robot progress to destination...")
        
        rate = rospy.Rate(5) # 5 Hz control loop
        while not rospy.is_shutdown():
            
            # Check for new goals while tracking
            if self._action_server.is_preempt_requested():
                rospy.loginfo("New goal received during tracking! Preempting current routine.")
                self._action_server.set_preempted()
                return
            
            try:
                # Get real-time robot physical position
                t = self.tf_buffer.lookup_transform(self.global_frame, 'base_link', rospy.Time(0))
                current_x = t.transform.translation.x
                current_y = t.transform.translation.y
                
                # Calculate distance to final goal
                dist = math.hypot(safe_goal_x - current_x, safe_goal_y - current_y)
                
                if dist <= 0.35: 
                    rospy.loginfo("Robot arrived at goal! (Accuracy: {:.2f}m)".format(dist))
                    break  
            except Exception:
                pass 
            
            rate.sleep() 

        rospy.loginfo("Sending Success signal to Action Client.")
        result = MoveBaseResult()
        self._action_server.set_succeeded(result)


if __name__ == '__main__':
    try:
        planner = AStarPlanner()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass