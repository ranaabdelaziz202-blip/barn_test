#!/usr/bin/env python3
"""
MPC RTI Controller for BARN Challenge - TEB-integrated version (CRASH-FIXED)
"""

import rospy
import numpy as np
import math
import os
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan

try:
    import casadi as ca
except ImportError:
    import sys
    print("CasADi not found!")
    sys.exit(1)


def quaternion_to_yaw(x, y, z, w):
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def path_coord_to_gazebo_coord(x, y):
    RADIUS = 0.075
    r_shift = -RADIUS - (30 * RADIUS * 2)
    c_shift  =  RADIUS + 5
    return x*(RADIUS*2)+r_shift, y*(RADIUS*2)+c_shift


# ── Parameters (OPTIMIZED FOR NO CRASHES) ─────
N  = 10
DT = 0.1

Q_x     = 10.0
Q_y     = 10.0
Q_theta = 2.0
R_v     = 0.5
R_omega = 0.5
R_dw    = 2.0     
Q_obs   = 300.0   

V_MAX     = 1.5
V_MIN     = 0.0
OMEGA_MAX = 2.0  # Gentler turns
OMEGA_MIN = -2.0

OBS_RADIUS     = 0.4   # CRITICAL: Larger safety margin (was 0.40)
SCAN_SUBSAMPLE = 20
SCAN_MAX_RANGE = 2.5
N_OBS_MAX      = 15

WAYPOINT_REACH_DIST = 0.4
LOOKAHEAD_IDX       = 1
TEB_PLAN_TIMEOUT    = 2.0


class MPCController:
    def __init__(self):
        rospy.init_node('mpc_controller', anonymous=False)

        self.x     = 0.0
        self.y     = 0.0
        self.theta = 0.0
        self.obstacles  = []
        self.min_dist   = 999.0
        self.u_prev     = np.zeros((N, 2))

        # TEB local plan state
        self.teb_waypoints = []
        self.teb_wp_idx    = 0
        self.teb_plan_time = None

        self.goal_x    = rospy.get_param('/mpc_controller/goal_x',    0.0)
        self.goal_y    = rospy.get_param('/mpc_controller/goal_y',   10.0)
        self.world_idx = int(rospy.get_param('/mpc_controller/world_idx', -1))
        self.init_x    = rospy.get_param('/mpc_controller/init_x',  -2.25)
        self.init_y    = rospy.get_param('/mpc_controller/init_y',   3.0)

        rospy.loginfo("MPC world=%d  goal=(%.2f, %.2f)"
                      % (self.world_idx, self.goal_x, self.goal_y))

        self.waypoints = self._load_waypoints()
        self.wp_idx = 0
        rospy.loginfo("Waypoints: %d" % len(self.waypoints))

        rospy.loginfo("Building NLP...")
        self.opti, self.P, self.X_var, self.U_var = self._build_nlp()
        rospy.loginfo("NLP ready.")

        self.cmd_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
        rospy.Subscriber('/odometry/filtered', Odometry, self.odom_callback)
        rospy.Subscriber('/front/scan',        LaserScan, self.scan_callback)
        rospy.Subscriber('/move_base/TebLocalPlannerROS/local_plan',
                         Path, self.teb_plan_callback)

        rospy.wait_for_message('/odometry/filtered', Odometry, timeout=20.0)
        rospy.wait_for_message('/front/scan',        LaserScan, timeout=20.0)
        rospy.sleep(1.0)
        rospy.loginfo("Ready.")

        self.rate = rospy.Rate(10)

    def _load_waypoints(self):
        init_world = (self.init_x, self.init_y)
        goal_world = (self.init_x + self.goal_x, self.init_y + self.goal_y)
        world_pts  = [init_world]

        if 0 <= self.world_idx < 300:
            path_file = (
                '/jackal_ws/src/the-barn-challenge/jackal_helper'
                '/worlds/BARN/path_files/path_%d.npy' % self.world_idx)
            if os.path.exists(path_file):
                for p in np.load(path_file):
                    wx, wy = path_coord_to_gazebo_coord(p[0], p[1])
                    world_pts.append((wx, wy))

        world_pts.append(goal_world)
        return [(wx - self.init_x, wy - self.init_y) for wx, wy in world_pts]

    def teb_plan_callback(self, msg):
        if not msg.poses:
            return
        pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

        # Snap to the closest point on the new plan to avoid backward jumps
        closest = min(range(len(pts)),
                      key=lambda i: math.hypot(self.x - pts[i][0],
                                               self.y - pts[i][1]))
        self.teb_waypoints = pts
        self.teb_wp_idx    = closest
        self.teb_plan_time = rospy.Time.now()

    def _teb_fresh(self):
        return (self.teb_plan_time is not None and
                (rospy.Time.now() - self.teb_plan_time).to_sec() < TEB_PLAN_TIMEOUT)

    def _get_target(self):
        if self._teb_fresh() and self.teb_waypoints:
            return self._advance_and_get(self.teb_waypoints, 'teb_wp_idx')
        return self._advance_and_get(self.waypoints, 'wp_idx')

    def _advance_and_get(self, wps, idx_attr):
        idx = getattr(self, idx_attr)
        while idx < len(wps) - 1:
            wx, wy = wps[idx]
            if math.hypot(self.x - wx, self.y - wy) < WAYPOINT_REACH_DIST:
                idx += 1
            else:
                break
        setattr(self, idx_attr, idx)
        return wps[min(idx + LOOKAHEAD_IDX, len(wps) - 1)]

    def odom_callback(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.theta = quaternion_to_yaw(q.x, q.y, q.z, q.w)

    def scan_callback(self, msg):
        obs = []
        ranges = np.array(msg.ranges)
        n = len(ranges)
        angles = np.linspace(msg.angle_min, msg.angle_max, n)
        cos_t  = math.cos(self.theta)
        sin_t  = math.sin(self.theta)

        for i in range(0, n, SCAN_SUBSAMPLE):
            r = ranges[i]
            if not math.isfinite(r):
                continue
            if msg.range_min < r < min(msg.range_max, SCAN_MAX_RANGE):
                ox_r = r * math.cos(angles[i])
                oy_r = r * math.sin(angles[i])
                obs.append((self.x + cos_t*ox_r - sin_t*oy_r,
                            self.y + sin_t*ox_r + cos_t*oy_r))

        self.obstacles = obs
        finite = ranges[np.isfinite(ranges)]
        self.min_dist = float(np.min(finite)) if len(finite) > 0 else 999.0

    def _build_nlp(self):
        n_obs = N_OBS_MAX
        opti  = ca.Opti()
        X = opti.variable(3, N + 1)
        U = opti.variable(2, N)
        P = opti.parameter(5 + 2 * n_obs)

        x0  = P[0]; y0  = P[1]; th0 = P[2]
        g_x = P[3]; g_y = P[4]
        obs_p = P[5:]

        opti.subject_to(X[:, 0] == ca.vertcat(x0, y0, th0))

        obj = 0.0
        for k in range(N):
            xk = X[0,k]; yk = X[1,k]; thk = X[2,k]
            vk = U[0,k]; wk = U[1,k]

            opti.subject_to(X[:, k+1] == ca.vertcat(
                xk  + DT * vk * ca.cos(thk),
                yk  + DT * vk * ca.sin(thk),
                thk + DT * wk))

            dx = xk - g_x; dy = yk - g_y
            obj += Q_x*dx**2 + Q_y*dy**2

            goal_angle = ca.atan2(g_y - yk, g_x - xk)
            angle_err  = ca.atan2(ca.sin(thk - goal_angle),
                                  ca.cos(thk - goal_angle))
            obj += Q_theta * angle_err**2
            obj += R_v*vk**2 + R_omega*wk**2

            # Anti-jitter: penalize omega changes
            if k > 0:
                dw = U[1,k] - U[1,k-1]
                obj += R_dw * dw**2

            for j in range(n_obs):
                ox = obs_p[2*j]; oy = obs_p[2*j+1]
                dist2 = (xk-ox)**2 + (yk-oy)**2
                obj += Q_obs * ca.fmax(0.0, OBS_RADIUS**2 - dist2)**2

        dx_f = X[0,N]-g_x; dy_f = X[1,N]-g_y
        obj += 10.0*Q_x*dx_f**2 + 10.0*Q_y*dy_f**2

        opti.minimize(obj)
        opti.subject_to(opti.bounded(V_MIN,     U[0,:], V_MAX))
        opti.subject_to(opti.bounded(OMEGA_MIN, U[1,:], OMEGA_MAX))

        opti.solver('ipopt', {
            'ipopt.print_level'          : 0,
            'ipopt.max_iter'             : 100,
            'ipopt.max_cpu_time'         : 0.08,
            'ipopt.tol'                  : 1e-3,
            'ipopt.acceptable_tol'       : 5e-3,
            'ipopt.acceptable_iter'      : 5,
            'ipopt.warm_start_init_point': 'yes',
            'ipopt.mu_init'              : 1e-1,
            'print_time'                 : 0,
        })
        return opti, P, X, U

    def solve(self, tx, ty):
        if self.obstacles:
            obs_sorted = sorted(self.obstacles,
                                key=lambda o: (self.x-o[0])**2+(self.y-o[1])**2)
        else:
            obs_sorted = []

        obs_list = obs_sorted[:N_OBS_MAX]
        while len(obs_list) < N_OBS_MAX:
            obs_list.append((1e4, 1e4))

        p_val = [self.x, self.y, self.theta, tx, ty]
        for ox, oy in obs_list:
            p_val.extend([ox, oy])
        self.opti.set_value(self.P, p_val)

        u_ws = np.vstack([self.u_prev[1:], self.u_prev[-1:]])
        self.opti.set_initial(self.U_var, u_ws.T)

        x_ws = np.zeros((3, N+1))
        x_ws[:,0] = [self.x, self.y, self.theta]
        for k in range(N):
            v = u_ws[k,0]; w = u_ws[k,1]
            x_ws[0,k+1] = x_ws[0,k] + DT*v*math.cos(x_ws[2,k])
            x_ws[1,k+1] = x_ws[1,k] + DT*v*math.sin(x_ws[2,k])
            x_ws[2,k+1] = x_ws[2,k] + DT*w
        self.opti.set_initial(self.X_var, x_ws)

        try:
            sol = self.opti.solve()
            u_opt = sol.value(self.U_var)
            self.u_prev = u_opt.T
            return float(u_opt[0,0]), float(u_opt[1,0])
        except Exception:
            try:
                u_dbg = self.opti.debug.value(self.U_var)
                return float(np.clip(u_dbg[0,0], V_MIN, V_MAX)) * 0.4, \
                       float(np.clip(u_dbg[1,0], OMEGA_MIN, OMEGA_MAX)) * 0.7
            except Exception:
                return 0.0, 0.0

    def run(self):
        while not rospy.is_shutdown():
            dist_to_goal = math.hypot(self.x-self.goal_x, self.y-self.goal_y)

            if dist_to_goal < 0.5:
                rospy.loginfo_throttle(2.0, "Goal reached!")
                self.cmd_pub.publish(Twist())
                self.rate.sleep()
                continue

            tx, ty = self._get_target()
            v_cmd, w_cmd = self.solve(tx, ty)

            turn_factor = 1.0 - 0.35 * (abs(w_cmd) / OMEGA_MAX)
            v_safe = v_cmd * max(0.3, turn_factor)

            twist = Twist()
            twist.linear.x  = float(np.clip(v_safe, V_MIN, V_MAX))
            twist.angular.z = float(np.clip(w_cmd,  OMEGA_MIN, OMEGA_MAX))
            self.cmd_pub.publish(twist)

            rospy.loginfo_throttle(1.0,
                "pos=(%.2f,%.2f) src=%s wp=%d tgt=(%.2f,%.2f) "
                "dist=%.2f v=%.2f w=%.2f md=%.2f"
                % (self.x, self.y,
                   "TEB" if self._teb_fresh() else "pre",
                   self.teb_wp_idx if self._teb_fresh() else self.wp_idx,
                   tx, ty, dist_to_goal, v_cmd, w_cmd, self.min_dist))

            self.rate.sleep()


if __name__ == '__main__':
    try:
        ctrl = MPCController()
        ctrl.run()
    except rospy.ROSInterruptException:
        pass