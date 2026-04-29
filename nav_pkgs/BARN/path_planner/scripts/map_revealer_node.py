#!/usr/bin/env python
import math

import rospy
from nav_msgs.msg import OccupancyGrid
from nav_msgs.msg import Odometry


class MapRevealerNode(object):
    def __init__(self):
        rospy.init_node("map_revealer_node")

        self.width = rospy.get_param("~width", 320)
        self.height = rospy.get_param("~height", 320)
        self.resolution = rospy.get_param("~resolution", 0.05)
        self.origin_x = rospy.get_param("~origin_x", -8.0)
        self.origin_y = rospy.get_param("~origin_y", -8.0)
        self.reveal_radius_m = rospy.get_param("~reveal_radius", 2.0)
        self.robot_clear_radius_m = rospy.get_param("~robot_clear_radius", 0.5)
        self.publish_rate = rospy.get_param("~publish_rate", 6.0)

        self.map_pub = rospy.Publisher("/map", OccupancyGrid, queue_size=1, latch=True)
        rospy.Subscriber("/odom", Odometry, self.odom_cb, queue_size=1)

        self.true_grid = [0] * (self.width * self.height)
        self.revealed_grid = [-1] * (self.width * self.height)
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.have_odom = False

        self._build_tight_maze()

    def _index(self, mx, my):
        return my * self.width + mx

    def _world_to_map(self, wx, wy):
        mx = int((wx - self.origin_x) / self.resolution)
        my = int((wy - self.origin_y) / self.resolution)
        return mx, my

    def _set_wall_rect(self, x0, y0, x1, y1):
        min_x = max(0, min(x0, x1))
        max_x = min(self.width - 1, max(x0, x1))
        min_y = max(0, min(y0, y1))
        max_y = min(self.height - 1, max(y0, y1))
        for my in range(min_y, max_y + 1):
            base = my * self.width
            for mx in range(min_x, max_x + 1):
                self.true_grid[base + mx] = 100

    def _build_tight_maze(self):
        self._set_wall_rect(0, 0, self.width - 1, 4)
        self._set_wall_rect(0, self.height - 5, self.width - 1, self.height - 1)
        self._set_wall_rect(0, 0, 4, self.height - 1)
        self._set_wall_rect(self.width - 5, 0, self.width - 1, self.height - 1)

        corridors = [
            (30, 35, 280, 45),
            (30, 85, 260, 95),
            (60, 135, 290, 145),
            (30, 185, 250, 195),
            (70, 235, 290, 245),
            (30, 285, 260, 295),
        ]
        for wall in corridors:
            self._set_wall_rect(*wall)

        blockers = [
            (80, 45, 90, 120),
            (180, 95, 190, 170),
            (120, 145, 130, 220),
            (240, 195, 250, 270),
            (160, 245, 170, 315),
        ]
        for wall in blockers:
            self._set_wall_rect(*wall)

        # Keep a navigable channel from bottom-left to upper-right.
        for mx in range(12, 40):
            for my in range(12, 48):
                self.true_grid[self._index(mx, my)] = 0
        for mx in range(250, 305):
            for my in range(255, 305):
                self.true_grid[self._index(mx, my)] = 0

    def odom_cb(self, msg):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        self.have_odom = True

    def _reveal(self):
        if not self.have_odom:
            return

        mx, my = self._world_to_map(self.robot_x, self.robot_y)
        reveal_cells = int(self.reveal_radius_m / self.resolution)
        clear_cells = int(self.robot_clear_radius_m / self.resolution)

        for dy in range(-reveal_cells, reveal_cells + 1):
            for dx in range(-reveal_cells, reveal_cells + 1):
                nx = mx + dx
                ny = my + dy
                if nx < 0 or ny < 0 or nx >= self.width or ny >= self.height:
                    continue
                dist = math.hypot(dx, dy) * self.resolution
                if dist <= self.reveal_radius_m:
                    self.revealed_grid[self._index(nx, ny)] = self.true_grid[self._index(nx, ny)]
                if dist <= self.robot_clear_radius_m:
                    self.revealed_grid[self._index(nx, ny)] = 0

    def _publish_map(self):
        msg = OccupancyGrid()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "map"
        msg.info.resolution = self.resolution
        msg.info.width = self.width
        msg.info.height = self.height
        msg.info.origin.position.x = self.origin_x
        msg.info.origin.position.y = self.origin_y
        msg.info.origin.orientation.w = 1.0
        msg.data = self.revealed_grid
        self.map_pub.publish(msg)

    def run(self):
        rate = rospy.Rate(self.publish_rate)
        while not rospy.is_shutdown():
            self._reveal()
            self._publish_map()
            rate.sleep()


if __name__ == "__main__":
    node = MapRevealerNode()
    node.run()
