#!/usr/bin/env python
import rospy
import actionlib
import numpy as np
import random

# Messages
from nav_msgs.msg import OccupancyGrid
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal

def create_test_node():
    rospy.init_node('planner_tester')

    # 1. Setup Map Publisher
    map_pub = rospy.Publisher('/global_costmap/costmap', OccupancyGrid, queue_size=1, latch=True)
    
    # 2. Setup Action Client (Wait for your planner node)
    client = actionlib.SimpleActionClient('navigate_to_pose', MoveBaseAction)
    rospy.loginfo("Waiting for planner action server...")
    client.wait_for_server()

    # 3. Generate a Random Map (200x200 cells at 0.05 resolution = 10mx10m)
    width, height = 200, 200
    res = 0.05
    
    grid = OccupancyGrid()
    grid.header.frame_id = "map"
    grid.header.stamp = rospy.Time.now()
    grid.info.resolution = res
    grid.info.width = width
    grid.info.height = height
    grid.info.origin.position.x = -5.0 # Center the map at 0,0
    grid.info.origin.position.y = -5.0

    # Fill with 0s (free) and add 5% random obstacles (100)
    data = np.zeros(width * height, dtype=np.int8)
    for i in range(len(data)):
        if random.random() < 0.05: # 5% chance of a wall
            data[i] = 100
            
    grid.data = data.tolist()
    
    # Publish once (latched)
    map_pub.publish(grid)
    rospy.loginfo("Published 10x10m random map.")

    # 4. Create and Send a Goal
    goal = MoveBaseGoal()
    goal.target_pose.header.frame_id = "map"
    goal.target_pose.header.stamp = rospy.Time.now()
    
    # Choose a random goal coordinate
    goal.target_pose.pose.position.x = random.uniform(-4.0, 4.0)
    goal.target_pose.pose.position.y = random.uniform(-4.0, 4.0)
    goal.target_pose.pose.orientation.w = 1.0

    rospy.loginfo("Sending Goal: x=%.2f, y=%.2f", 
                 goal.target_pose.pose.position.x, 
                 goal.target_pose.pose.position.y)
    
    client.send_goal(goal)
    client.wait_for_result()
    
    result = client.get_state()
    rospy.loginfo("Planner finished with state: %s", client.get_goal_status_text())

if __name__ == '__main__':
    try:
        create_test_node()
    except rospy.ROSInterruptException:
        pass