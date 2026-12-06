#!/usr/bin/env python3
"""
Autonomous LiDAR-based obstacle avoidance, stuck-detector recovery, and
optional corner-to-corner waypoint navigation for mybot.
Listens to /scan, /gazebo/model_states, and /robot_mode ("AUTO" or "MANUAL").
Only publishes /cmd_vel when mode == "AUTO".
"""
import math
import rospy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from gazebo_msgs.msg import ModelStates


def normalize_angle(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class AutonomousDriver:
    def __init__(self):
        rospy.init_node('autonomous_driver')

        self.mode = rospy.get_param('~start_mode', 'AUTO').upper()
        self.linear_speed = rospy.get_param('~linear_speed', 0.40)
        self.angular_speed = rospy.get_param('~angular_speed', 0.72)
        self.safe_dist = rospy.get_param('~safe_dist', 1.00)
        self.stop_dist = rospy.get_param('~stop_dist', 0.60)
        self.backup_dist = rospy.get_param('~backup_dist', 0.42)
        self.side_clear_dist = rospy.get_param('~side_clear_dist', 0.55)

        # Stuck detector parameters
        self.stuck_window = rospy.get_param('~stuck_window', 2.5)
        self.stuck_min_move = rospy.get_param('~stuck_min_move', 0.08)
        self.last_check_time = rospy.Time(0)
        self.last_check_x = None
        self.last_check_y = None
        self.escape_until = rospy.Time(0)
        self.escape_turn_until = rospy.Time(0)

        # Optional waypoint navigation (Pojok Kiri Atas -> Pojok Kanan Bawah)
        self.use_goal = rospy.get_param('~use_goal', True)
        default_waypoints = [
            [5.0, 13.0],  # Lorong tengah arena utara
            [5.0, 8.8],   # Pintu penghubung antar 2 arena
            [2.0, 3.3],   # Lorong depan forklift selatan
            [8.2, 1.6],   # Pojok kanan bawah (Goal akhir)
        ]
        self.waypoints = rospy.get_param('~waypoints', default_waypoints)
        self.wp_idx = 0
        self.goal_tol = rospy.get_param('~goal_tolerance', 0.55)
        self.goal_reached = False

        self.pose_x = None
        self.pose_y = None
        self.pose_yaw = 0.0

        self.turn_dir = 1.0
        self.is_turning = False

        self.cmd_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
        self.mode_sub = rospy.Subscriber('/robot_mode', String, self.mode_cb)
        self.model_sub = rospy.Subscriber('/gazebo/model_states', ModelStates, self.model_cb)
        self.scan_sub = rospy.Subscriber('/scan', LaserScan, self.scan_cb)

        rospy.loginfo("autonomous_driver started (mode=%s, use_goal=%s, stuck_detector=ON)",
                      self.mode, self.use_goal)

    def mode_cb(self, msg):
        new_mode = msg.data.strip().upper()
        if new_mode in ('AUTO', 'MANUAL') and new_mode != self.mode:
            self.mode = new_mode
            rospy.loginfo("Robot mode switched to: %s", self.mode)
            if self.mode == 'MANUAL':
                self.is_turning = False
                self.escape_until = rospy.Time(0)
                self.escape_turn_until = rospy.Time(0)
                self.last_check_x = None

    def model_cb(self, msg):
        try:
            idx = msg.name.index('mybot')
        except ValueError:
            return
        p = msg.pose[idx].position
        q = msg.pose[idx].orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.pose_x = p.x
        self.pose_y = p.y
        self.pose_yaw = math.atan2(siny_cosp, cosy_cosp)

    def _sector_min(self, ranges, angle_min, angle_inc, deg_start, deg_end):
        n = len(ranges)
        vals = []
        for i in range(n):
            ang_deg = math.degrees(angle_min + i * angle_inc)
            while ang_deg > 180.0:
                ang_deg -= 360.0
            while ang_deg < -180.0:
                ang_deg += 360.0
            if deg_start <= ang_deg <= deg_end:
                r = ranges[i]
                if not math.isnan(r) and not math.isinf(r) and r > 0.05:
                    vals.append(r)
        return min(vals) if vals else 12.0

    def _trigger_escape(self, now, left_open, right_open, reason):
        self.turn_dir = 1.0 if left_open >= right_open else -1.0
        self.escape_until = now + rospy.Duration(1.2)
        self.escape_turn_until = now + rospy.Duration(2.4)
        self.last_check_time = now
        self.last_check_x = self.pose_x
        self.last_check_y = self.pose_y
        rospy.logwarn("Unstuck recovery triggered (%s) -> backup 1.2s + rotate %s",
                      reason, "LEFT" if self.turn_dir > 0 else "RIGHT")

    def scan_cb(self, msg):
        if self.mode != 'AUTO':
            return

        twist = Twist()
        now = rospy.Time.now()

        # Check waypoint progress
        if self.use_goal and self.pose_x is not None and not self.goal_reached:
            gx, gy = self.waypoints[self.wp_idx]
            dist = math.hypot(gx - self.pose_x, gy - self.pose_y)
            if dist < self.goal_tol:
                rospy.loginfo("Reached waypoint %d (%.2f, %.2f)", self.wp_idx + 1, gx, gy)
                if self.wp_idx < len(self.waypoints) - 1:
                    self.wp_idx += 1
                else:
                    self.goal_reached = True
                    rospy.loginfo("FINAL GOAL REACHED (%.2f, %.2f)!", gx, gy)
                    self.cmd_pub.publish(twist)
                    return

        if self.use_goal and self.goal_reached:
            self.cmd_pub.publish(twist)
            return

        ranges = msg.ranges
        amin = msg.angle_min
        ainc = msg.angle_increment

        # Wide sectors to protect robot_radius = 0.38m
        front = self._sector_min(ranges, amin, ainc, -35.0, 35.0)
        front_left = self._sector_min(ranges, amin, ainc, 35.0, 85.0)
        front_right = self._sector_min(ranges, amin, ainc, -85.0, -35.0)
        side_left = self._sector_min(ranges, amin, ainc, 70.0, 110.0)
        side_right = self._sector_min(ranges, amin, ainc, -110.0, -70.0)
        rear = min(
            self._sector_min(ranges, amin, ainc, 145.0, 180.0),
            self._sector_min(ranges, amin, ainc, -180.0, -145.0),
        )

        # Stuck detector based on world pose movement
        if self.pose_x is not None and now >= self.escape_turn_until:
            if self.last_check_x is None:
                self.last_check_x = self.pose_x
                self.last_check_y = self.pose_y
                self.last_check_time = now
            elif (now - self.last_check_time).to_sec() >= self.stuck_window:
                moved = math.hypot(self.pose_x - self.last_check_x, self.pose_y - self.last_check_y)
                self.last_check_x = self.pose_x
                self.last_check_y = self.pose_y
                self.last_check_time = now
                if moved < self.stuck_min_move:
                    self._trigger_escape(now, front_left + side_left, front_right + side_right,
                                         f"moved only {moved:.2f}m in {self.stuck_window:.1f}s")

        # Execute escape maneuver (phase 1: backup, phase 2: rotate away)
        if now < self.escape_until:
            if rear > 0.38:
                twist.linear.x = -0.24
                twist.angular.z = self.turn_dir * 0.35
            else:
                twist.linear.x = 0.0
                twist.angular.z = self.turn_dir * self.angular_speed
            self.cmd_pub.publish(twist)
            return

        if now < self.escape_turn_until:
            twist.linear.x = 0.0
            twist.angular.z = self.turn_dir * self.angular_speed
            self.cmd_pub.publish(twist)
            return

        # Immediate backup if too close to front obstacle
        if front < self.backup_dist:
            self._trigger_escape(now, front_left + side_left, front_right + side_right,
                                 f"front too close ({front:.2f}m)")
            return

        # Obstacle avoidance + goal steering
        if front < self.stop_dist:
            if not self.is_turning:
                self.turn_dir = 1.0 if (front_left + side_left) >= (front_right + side_right) else -1.0
                self.is_turning = True
            twist.linear.x = 0.0
            twist.angular.z = self.turn_dir * self.angular_speed
        elif front < self.safe_dist:
            self.is_turning = False
            turn = 1.0 if (front_left + side_left) >= (front_right + side_right) else -1.0
            twist.linear.x = self.linear_speed * 0.42
            twist.angular.z = turn * (self.angular_speed * 0.90)
        else:
            self.is_turning = False
            twist.linear.x = self.linear_speed

            # Priority: protect side clearance (prevent corner clipping)
            if min(front_left, side_left) < self.side_clear_dist and front_right > front_left:
                twist.angular.z = -0.45
            elif min(front_right, side_right) < self.side_clear_dist and front_left > front_right:
                twist.angular.z = 0.45
            elif self.use_goal and self.pose_x is not None:
                gx, gy = self.waypoints[self.wp_idx]
                target_yaw = math.atan2(gy - self.pose_y, gx - self.pose_x)
                err_yaw = normalize_angle(target_yaw - self.pose_yaw)
                twist.angular.z = max(-0.55, min(0.55, 0.85 * err_yaw))

        self.cmd_pub.publish(twist)


if __name__ == '__main__':
    try:
        AutonomousDriver()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
