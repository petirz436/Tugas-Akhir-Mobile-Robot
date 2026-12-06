#!/usr/bin/env python3
"""
Smart Full Autonomous Frontier Exploration & Mapping Node for mybot (Cartographer & GMapping).
Features:
- Distance-transform obstacle clearance (goals stay well outside inflation radius)
- Real-time stuck detection during move_base execution (checks every 5s)
- Active LiDAR-guided escape maneuver + /move_base/clear_costmaps recovery
- Region-switching alternate-route selection (pivots to another area when a corridor is blocked)
- Manual override support via /robot_mode ("AUTO" / "MANUAL")
- Auto-save map via map_saver + Return to Home when exploration completes
"""
import math
import subprocess
import numpy as np
from scipy.ndimage import binary_dilation, distance_transform_edt, label

import rospy
import tf
import actionlib
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from std_srvs.srv import Empty
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from actionlib_msgs.msg import GoalStatus


class FrontierExplorer:
    def __init__(self):
        rospy.init_node('frontier_explorer')

        self.mode = rospy.get_param('~start_mode', 'AUTO').upper()
        self.map_save_path = rospy.get_param(
            '~map_save_path',
            '/home/fathir/proyek_mobile_robot/src/mybot/maps/peta_arena',
        )
        self.min_frontier_cells = rospy.get_param('~min_frontier_cells', 10)
        self.obs_clearance_m = rospy.get_param('~obs_clearance_m', 0.60)
        self.blacklist_radius = rospy.get_param('~blacklist_radius', 1.50)
        self.goal_timeout = rospy.get_param('~goal_timeout', 28.0)
        self.stuck_check_sec = rospy.get_param('~stuck_check_sec', 7.0)
        self.stuck_min_move = rospy.get_param('~stuck_min_move', 0.12)
        self.min_goal_dist = rospy.get_param('~min_goal_dist', 0.65)

        self.latest_map = None
        self.latest_scan = None
        self.blacklist = []
        self.blacklist_resets = 0
        self.recent_stuck_poses = []
        self.consecutive_fails = 0
        self.home_pose = None
        self.no_frontier_streak = 0
        self.done = False

        self.status_pub = rospy.Publisher('/exploration_status', String, queue_size=1, latch=True)
        self.cmd_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
        self.map_sub = rospy.Subscriber('/map', OccupancyGrid, self.map_cb, queue_size=1)
        self.scan_sub = rospy.Subscriber('/scan', LaserScan, self.scan_cb, queue_size=1)
        self.mode_sub = rospy.Subscriber('/robot_mode', String, self.mode_cb)

        self.tf_listener = tf.TransformListener()
        self.client = actionlib.SimpleActionClient('move_base', MoveBaseAction)

        self.status_pub.publish(String(data="WAITING_FOR_MOVE_BASE"))
        rospy.loginfo("frontier_explorer waiting for move_base action server...")
        self.client.wait_for_server()
        rospy.loginfo("frontier_explorer connected to move_base (mode=%s, smart_recovery=ON)", self.mode)
        self.status_pub.publish(String(data="EXPLORING"))

    def map_cb(self, msg):
        self.latest_map = msg

    def scan_cb(self, msg):
        self.latest_scan = msg

    def mode_cb(self, msg):
        new_mode = msg.data.strip().upper()
        if new_mode in ('AUTO', 'MANUAL') and new_mode != self.mode:
            self.mode = new_mode
            rospy.loginfo("frontier_explorer mode switched to: %s", self.mode)
            if self.mode == 'MANUAL':
                self.client.cancel_all_goals()
                self.status_pub.publish(String(data="PAUSED_MANUAL"))
            else:
                self.status_pub.publish(String(data="EXPLORING"))

    def get_robot_pose(self):
        try:
            self.tf_listener.waitForTransform('map', 'base_footprint', rospy.Time(0), rospy.Duration(1.0))
            (trans, _) = self.tf_listener.lookupTransform('map', 'base_footprint', rospy.Time(0))
            return trans[0], trans[1]
        except (tf.Exception, tf.ConnectivityException, tf.LookupException):
            return None

    def clear_costmaps(self):
        try:
            rospy.wait_for_service('/move_base/clear_costmaps', timeout=2.0)
            srv = rospy.ServiceProxy('/move_base/clear_costmaps', Empty)
            srv()
            rospy.loginfo("Costmaps cleared via /move_base/clear_costmaps")
        except Exception as e:
            rospy.logwarn("Could not clear costmaps: %s", str(e))

    def _sector_min(self, scan, deg_start, deg_end):
        if scan is None:
            return 1.0
        vals = []
        amin = scan.angle_min
        ainc = scan.angle_increment
        min_valid = max(0.24, scan.range_min + 0.03)
        for i, r in enumerate(scan.ranges):
            if math.isnan(r) or math.isinf(r) or r <= min_valid:
                continue
            ang = math.degrees(amin + i * ainc)
            while ang > 180.0:
                ang -= 360.0
            while ang < -180.0:
                ang += 360.0
            if deg_start <= ang <= deg_end:
                vals.append(r)
        return min(vals) if vals else 12.0

    def active_escape(self):
        """Pull robot away from wall/corner using LiDAR before choosing an alternate frontier."""
        if self.mode != 'AUTO':
            return
        self.client.cancel_all_goals()
        self.clear_costmaps()

        scan = self.latest_scan
        front = self._sector_min(scan, -40.0, 40.0)
        left = self._sector_min(scan, 40.0, 120.0)
        right = self._sector_min(scan, -120.0, -40.0)
        rear = min(self._sector_min(scan, 140.0, 180.0), self._sector_min(scan, -180.0, -140.0))

        turn_dir = 1.0 if left >= right else -1.0
        rospy.logwarn("Active escape: front=%.2fm rear=%.2fm left=%.2fm right=%.2fm -> %s",
                      front, rear, left, right, "LEFT" if turn_dir > 0 else "RIGHT")

        rate = rospy.Rate(15)
        twist = Twist()

        # Phase 1: Back up if rear is clear, or creep forward slightly if rear is blocked
        if rear > 0.42:
            twist.linear.x = -0.22
            twist.angular.z = turn_dir * 0.30
        elif front > 0.48:
            twist.linear.x = 0.18
            twist.angular.z = turn_dir * 0.45
        else:
            twist.linear.x = 0.0
            twist.angular.z = turn_dir * 0.70

        t_end = rospy.Time.now() + rospy.Duration(1.3)
        while not rospy.is_shutdown() and rospy.Time.now() < t_end and self.mode == 'AUTO':
            self.cmd_pub.publish(twist)
            rate.sleep()

        # Phase 2: Rotate toward wider open side to face alternate corridor
        twist = Twist()
        twist.angular.z = turn_dir * 0.75
        t_end = rospy.Time.now() + rospy.Duration(1.1)
        while not rospy.is_shutdown() and rospy.Time.now() < t_end and self.mode == 'AUTO':
            self.cmd_pub.publish(twist)
            rate.sleep()

        self.cmd_pub.publish(Twist())
        rospy.sleep(0.3)

    def is_blacklisted(self, x, y):
        for bx, by in self.blacklist:
            if math.hypot(x - bx, y - by) < self.blacklist_radius:
                return True
        return False

    def stuck_penalty(self, x, y):
        """Penalize frontiers near recent stuck locations so robot explores other regions first."""
        pen = 0.0
        for sx, sy in self.recent_stuck_poses[-6:]:
            d = math.hypot(x - sx, y - sy)
            if d < 4.5:
                pen += (4.5 - d) * 2.5
        return pen

    def find_best_frontier(self, rx, ry):
        msg = self.latest_map
        if msg is None:
            return None, 0.0

        w = msg.info.width
        h = msg.info.height
        res = msg.info.resolution
        ox = msg.info.origin.position.x
        oy = msg.info.origin.position.y

        if w == 0 or h == 0:
            return None, 0.0

        grid = np.array(msg.data, dtype=np.int16).reshape((h, w))

        # Compatible with Cartographer (continuous 0..100 probabilities) and GMapping (0/100)
        # In Cartographer, far-ray edges have mid-band probabilities (39..54) before unknown (-1).
        free = (grid >= 0) & (grid <= 42)
        unknown = (grid == -1)
        uncertain = (grid > 42) & (grid < 58)
        occupied = (grid >= 58)

        free_area_m2 = float(free.sum()) * (res ** 2)

        # Distance transform in meters from nearest occupied cell
        obs_dist_m = distance_transform_edt(~occupied) * res

        # Free cells adjacent to unknown OR Cartographer's uncertain boundary band
        unexplored_adj = binary_dilation(unknown | uncertain, iterations=2)
        frontier_raw = free & unexplored_adj & (obs_dist_m >= 0.42)
        labeled, num_features = label(frontier_raw)

        if num_features == 0:
            return None, free_area_m2

        candidates = []
        pull_radius_cells = max(4, int(round(0.90 / res)))

        for cid in range(1, num_features + 1):
            ys, xs = np.where(labeled == cid)
            size = len(xs)
            if size < self.min_frontier_cells:
                continue

            # Cluster centroid cell
            cx = int(round(xs.mean()))
            cy = int(round(ys.mean()))

            # Pull goal back to highest-clearance FREE cell within 0.90m of cluster centroid
            y0 = max(0, cy - pull_radius_cells)
            y1 = min(h, cy + pull_radius_cells + 1)
            x0 = max(0, cx - pull_radius_cells)
            x1 = min(w, cx + pull_radius_cells + 1)

            patch_free = free[y0:y1, x0:x1]
            patch_dist = obs_dist_m[y0:y1, x0:x1]
            safe_mask = patch_free & (patch_dist >= self.obs_clearance_m)

            if safe_mask.any():
                # Choose safest open cell in patch
                score_patch = np.where(safe_mask, patch_dist, -1.0)
                best_flat = int(np.argmax(score_patch))
                py, px = np.unravel_index(best_flat, score_patch.shape)
                gx_cell = x0 + px
                gy_cell = y0 + py
                clearance = float(patch_dist[py, px])
            else:
                # Fallback: pick safest cell inside cluster itself if >= 0.48m
                c_dists = obs_dist_m[ys, xs]
                best_i = int(np.argmax(c_dists))
                clearance = float(c_dists[best_i])
                if clearance < 0.48:
                    continue
                gx_cell = int(xs[best_i])
                gy_cell = int(ys[best_i])

            wx = ox + (gx_cell + 0.5) * res
            wy = oy + (gy_cell + 0.5) * res

            dist = math.hypot(wx - rx, wy - ry)
            if dist < self.min_goal_dist:
                continue
            if self.is_blacklisted(wx, wy):
                continue

            # Scoring:
            # Normal mode: prefer nearby, large, high-clearance frontiers away from stuck spots
            # Region-switch mode (after >=2 fails): jump to a DIFFERENT open region (larger & farther from stuck)
            s_pen = self.stuck_penalty(wx, wy)
            if self.consecutive_fails >= 2:
                score = -0.05 * min(size, 250) - 0.8 * clearance + s_pen - 0.15 * min(dist, 12.0)
            else:
                score = dist - 0.03 * min(size, 200) - 0.6 * min(clearance, 2.0) + s_pen

            candidates.append((score, wx, wy, size, dist, clearance))

        if not candidates:
            return None, free_area_m2

        candidates.sort(key=lambda item: item[0])
        _, wx, wy, size, dist, clearance = candidates[0]
        return (wx, wy, size, dist, clearance), free_area_m2

    def send_goal_and_wait(self, gx, gy, timeout_sec):
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = 'map'
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = gx
        goal.target_pose.pose.position.y = gy
        goal.target_pose.pose.orientation.w = 1.0

        self.client.send_goal(goal)
        start = rospy.Time.now()
        last_check = start
        last_pose = self.get_robot_pose()
        rate = rospy.Rate(5)

        while not rospy.is_shutdown():
            if self.mode != 'AUTO':
                self.client.cancel_all_goals()
                return 'PAUSED'

            state = self.client.get_state()
            if state == GoalStatus.SUCCEEDED:
                return 'SUCCEEDED'
            if state in (GoalStatus.ABORTED, GoalStatus.REJECTED, GoalStatus.PREEMPTED):
                return 'FAILED'

            now = rospy.Time.now()
            if (now - start).to_sec() > timeout_sec:
                self.client.cancel_goal()
                return 'TIMEOUT'

            # Active stuck detection every stuck_check_sec seconds
            if (now - last_check).to_sec() >= self.stuck_check_sec:
                cur_pose = self.get_robot_pose()
                if cur_pose is not None and last_pose is not None:
                    moved = math.hypot(cur_pose[0] - last_pose[0], cur_pose[1] - last_pose[1])
                    if moved < self.stuck_min_move:
                        rospy.logwarn("Robot stuck (moved %.2fm in %.1fs) -> canceling goal & escaping!",
                                      moved, self.stuck_check_sec)
                        self.client.cancel_goal()
                        return 'STUCK'
                last_pose = cur_pose
                last_check = now

            rate.sleep()

        return 'SHUTDOWN'

    def save_map(self):
        rospy.loginfo("Menyimpan peta otomatis ke: %s (.pgm & .yaml)...", self.map_save_path)
        self.status_pub.publish(String(data="SAVING_MAP"))
        try:
            res = subprocess.run(
                ['rosrun', 'map_server', 'map_saver', '-f', self.map_save_path],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                timeout=30,
            )
            if res.returncode == 0:
                rospy.loginfo("Peta berhasil disimpan: %s.pgm & %s.yaml", self.map_save_path, self.map_save_path)
                return True
            rospy.logerr("map_saver gagal (code %d): %s", res.returncode, res.stderr)
        except Exception as e:
            rospy.logerr("Gagal menjalankan map_saver: %s", str(e))
        return False

    def return_to_home(self):
        if self.home_pose is None:
            return
        hx, hy = self.home_pose
        rospy.loginfo("Kembali ke posisi awal (Return to Home): (%.2f, %.2f)...", hx, hy)
        self.status_pub.publish(String(data="RETURNING_HOME"))
        result = self.send_goal_and_wait(hx, hy, timeout_sec=90.0)
        if result in ('STUCK', 'FAILED'):
            self.active_escape()
            result = self.send_goal_and_wait(hx, hy, timeout_sec=90.0)
        rospy.loginfo("Status Return to Home: %s", result)

    def run(self):
        rate = rospy.Rate(1.0)
        rospy.sleep(3.0)

        while not rospy.is_shutdown() and not self.done:
            if self.mode != 'AUTO':
                rate.sleep()
                continue

            pose = self.get_robot_pose()
            if pose is None or self.latest_map is None:
                rospy.loginfo_throttle(5.0, "Menunggu TF map->base_footprint dan topic /map...")
                rate.sleep()
                continue

            rx, ry = pose
            if self.home_pose is None:
                self.home_pose = (rx, ry)
                rospy.loginfo("Posisi Home tercatat: (%.2f, %.2f)", rx, ry)

            res_cand = self.find_best_frontier(rx, ry)
            if res_cand is None:
                candidate, free_area_m2 = None, 0.0
            else:
                candidate, free_area_m2 = res_cand

            if candidate is None:
                # General retry: reset blacklist once to re-check previously unreachable frontiers from new angles
                if self.blacklist and self.blacklist_resets < 1:
                    self.blacklist_resets += 1
                    rospy.logwarn("Frontier tersisa sempat ter-blacklist -> reset blacklist (#%d) untuk cek ulang jalur!",
                                  self.blacklist_resets)
                    self.blacklist = []
                    self.consecutive_fails = 0
                    rospy.sleep(1.0)
                    continue

                self.no_frontier_streak += 1
                rospy.loginfo("Tidak ada frontier tersisa (%d/3) | Luas free=%.1f m2...",
                              self.no_frontier_streak, free_area_m2)
                if self.no_frontier_streak >= 3:
                    self.save_map()
                    self.return_to_home()
                    self.status_pub.publish(String(data="MAPPING_DONE"))
                    rospy.loginfo("============================================================")
                    rospy.loginfo("  FULL AUTONOMOUS CARTOGRAPHER MAPPING SELESAI!")
                    rospy.loginfo("  Luas free space terpetakan: %.1f m2", free_area_m2)
                    rospy.loginfo("  Peta tersimpan di: %s.yaml", self.map_save_path)
                    rospy.loginfo("  Robot kembali ke Home & siap roslaunch mybot navigation.launch")
                    rospy.loginfo("============================================================")
                    self.done = True
                    break
                rospy.sleep(2.0)
                continue

            self.no_frontier_streak = 0
            gx, gy, size, dist, clearance = candidate
            mode_tag = "ALT-REGION" if self.consecutive_fails >= 2 else "NORMAL"
            rospy.loginfo("[%s] Menuju frontier (%.2f, %.2f) | jarak=%.2fm | clr=%.2fm | sel=%d | free=%.1fm2",
                          mode_tag, gx, gy, dist, clearance, size, free_area_m2)
            result = self.send_goal_and_wait(gx, gy, self.goal_timeout)

            if result in ('STUCK', 'FAILED', 'TIMEOUT'):
                self.consecutive_fails += 1
                self.blacklist.append((gx, gy))
                cur = self.get_robot_pose()
                if cur is not None:
                    self.recent_stuck_poses.append(cur)
                rospy.logwarn("Frontier (%.2f, %.2f) %s (fail #%d) -> escape & cari area lain!",
                              gx, gy, result, self.consecutive_fails)
                self.active_escape()
            elif result == 'SUCCEEDED':
                self.consecutive_fails = 0
                rospy.loginfo("Frontier (%.2f, %.2f) tercapai!", gx, gy)

            rate.sleep()


if __name__ == '__main__':
    try:
        explorer = FrontierExplorer()
        explorer.run()
    except rospy.ROSInterruptException:
        pass
