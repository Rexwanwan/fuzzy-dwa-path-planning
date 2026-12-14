#!/usr/bin/env python
# -*- coding: utf-8 -*-

# ===========================================================================
# File Name:fuzzydwa_main_re
# Author:Rex Wan
# Version:v4
# Description: 結合 Fuzzy Logic 與 DWA 的導航
#  修正重點：
#  改用 Local Costmap 作為輸入，確保與 DWA 看到的世界一致。

# ===========================================================================

from __future__ import division, print_function, absolute_import

import os, time, math, csv
import numpy as np
import rospy
import tf
from geometry_msgs.msg import Twist, PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry, OccupancyGrid
from tf.transformations import euler_from_quaternion
from std_msgs.msg import String
from std_srvs.srv import SetBool, SetBoolResponse

# 抓取決策邏輯
from fuzzydecision_v2 import fuzzify_inputs, infer_strengths, defuzz_sugeno

# 參數定義(python2)
class FuzzyDWANode(object):
    def __init__(self):
        
        # 基本參數
        rospy.init_node('fuzzydwa_node', anonymous = False)
        
        self.use_fuzzy         = rospy.get_param('~use_fuzzy', False)
        self.pub_rate_hz       = rospy.get_param('~publish_rate_hz', 20.0)
        self.raw_timeout_s     = rospy.get_param('~raw_cmd_timeout', 0.5)
         
        self.v_max             = rospy.get_param('~v_max', 0.5)    # 實車 max_vel_x
        self.w_max             = rospy.get_param('~w_max', 2.0)    # 實車 max_rot_vel
        self.dv_max            = rospy.get_param('~dv_max', 1.0)   # 實車 acc_lim_x
        self.dw_max            = rospy.get_param('~dw_max', 10.0)  # 實車 acc_lim_theta

        # topic
        self.costmap_topic  = rospy.get_param('~costmap_topic', '/move_base/local_costmap/costmap')
        self.pose_topic     = rospy.get_param('~pose_topic', '/amcl_pose')
        self.goal_topic     = rospy.get_param('~goal_topic', '/move_base_simple/goal')
        self.odom_topic     = rospy.get_param('~odom_topic', '/odom')
        self.cmd_out_topic  = rospy.get_param('~cmd_out_topic', '/cmd_vel')
        self.robot_frame    = rospy.get_param('~robot_frame', 'base_link')
        
        # 狀態
        self.costmap_data   = None
        self.costmap_info   = None
        self.costmap_header = None     
        self.current_pose   = None  # (x,y,yaw)
        self.goal           = None  # (x,y)
        self.goal_thresh    = rospy.get_param('~goal_threshold', 0.1)

        self.prev_v      = 0.0
        self.prev_w      = 0.0
        self.last_cmd_ts = rospy.Time.now().to_sec()

        self.steer_lp    = 0.0  # 方向（抗抖）

        # 原始速度：primary=/move_base/cmd_vel, fallback=/cmd_vel
        self._raw_cmd_primary  = Twist(); self._raw_t_primary  = -1.0
        self._raw_cmd_fallback = Twist(); self._raw_t_fallback = -1.0
        self._last_pub_cmd     = Twist()

        # 座標轉換TF Listener
        self.tf_listener = tf.TransformListener()
        
        # 計時/距離
        self.move_start_thresh = rospy.get_param("~move_start_thresh", 0.02)
        self.goal_active       = False
        self.armed_for_timing  = False
        self.started_moving    = False
        self.start_time_ros    = None
        self.start_time_wall   = None
        self.last_xy           = None
        self.anchor_xy         = None
        self.cum_dist          = 0.0

        # pub/sub
        self.cmd_pub    = rospy.Publisher(self.cmd_out_topic, Twist, queue_size=10)
        self.status_pub = rospy.Publisher("~status", String, queue_size=10)
        
        # 訂閱
        rospy.Subscriber(self.costmap_topic, OccupancyGrid, self.costmap_callback)
        rospy.Subscriber(self.pose_topic, PoseWithCovarianceStamped, self.pose_callback)
        rospy.Subscriber(self.goal_topic, PoseStamped, self.goal_callback)
        rospy.Subscriber(self.odom_topic, Odometry, self._odom_cb, queue_size=50)
        rospy.Subscriber("/move_base/cmd_vel", Twist, self._raw_cmd_cb, queue_size=1)
        rospy.Subscriber("/cmd_vel",           Twist, self._raw_cmd_fallback_cb, queue_size=1)

        self.set_use_fuzzy_srv = rospy.Service("~set_use_fuzzy", SetBool, self._set_use_fuzzy_cb)
        self._csv_open()
        self._pub_timer = rospy.Timer(rospy.Duration(1.0/self.pub_rate_hz), self._pub_loop)

        rospy.loginfo("[INIT] use_fuzzy=%s, rate=%.1fHz", self.use_fuzzy, self.pub_rate_hz)

    def costmap_callback(self, msg):
        self.costmap_data   = msg.data
        self.costmap_info   = msg.info
        self.costmap_header = msg.header
    
    def _get_costmap_dist(self, angle_min_deg, angle_max_deg, max_dist=1.2, step_dist=0.05, step_angle=5):
        if self.costmap_data is None or self.costmap_info is None or self.costmap_header is None:
            return float('nan')
        
        min_d = max_dist
        found_obstacle = False
        COST_THRESHOLD = 90

        resolution  = self.costmap_info.resolution
        origin_x    = self.costmap_info.origin.position.x
        origin_y    = self.costmap_info.origin.position.y
        width       = self.costmap_info.width
        height      = self.costmap_info.height

        map_frame   = self.costmap_header.frame_id 
        robot_frame = self.robot_frame                  

        try:
            (trans, rot) = self.tf_listener.lookupTransform(map_frame, robot_frame, rospy.Time(0))
            robot_map_x = trans[0]
            robot_map_y = trans[1]
            _, _, robot_map_yaw = euler_from_quaternion(rot)
        except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
            return float('nan')

        for deg in range(angle_min_deg, angle_max_deg, step_angle):
            global_angle = robot_map_yaw + math.radians(deg)
            cos_a = math.cos(global_angle)
            sin_a = math.sin(global_angle)

            for d in np.arange(0.0, max_dist, step_dist):
                if d >= min_d: break 
                mx = robot_map_x + d * cos_a
                my = robot_map_y + d * sin_a

                gx = int((mx - origin_x) / resolution)
                gy = int((my - origin_y) / resolution)

                if 0 <= gx < width and 0 <= gy < height:
                    index = gy * width + gx
                    cost = self.costmap_data[index]

                    if cost >= COST_THRESHOLD: 
                        if d < min_d: min_d = d
                        found_obstacle = True
                        break 
                else: pass 
        if not found_obstacle: return float(max_dist)
        return float(min_d)
    
    def _now(self): return rospy.Time.now().to_sec()

    def _twist_almost_equal(self, a, b, eps_lin=1e-4, eps_ang=1e-4):
        return (abs(a.linear.x-b.linear.x)<=eps_lin and abs(a.angular.z-b.angular.z)<=eps_ang)

    def _raw_cmd_cb(self, msg):
        self._raw_cmd_primary = msg
        self._raw_t_primary   = self._now()

    def _raw_cmd_fallback_cb(self, msg):
        if self._twist_almost_equal(msg, self._last_pub_cmd): return
        self._raw_cmd_fallback = msg
        self._raw_t_fallback   = self._now()

    def _get_raw(self):
        now = self._now()
        if self._raw_t_primary>0 and (now-self._raw_t_primary)<=self.raw_timeout_s: return self._raw_cmd_primary
        if self._raw_t_fallback>0 and (now-self._raw_t_fallback)<=self.raw_timeout_s: return self._raw_cmd_fallback
        return Twist() 

    def pose_callback(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        _,_,yaw = euler_from_quaternion([q.x,q.y,q.z,q.w])
        self.current_pose = (p.x,p.y,yaw)

    def goal_callback(self, msg):
        self.goal             = (msg.pose.position.x, msg.pose.position.y)
        self.goal_active      = True
        self.armed_for_timing = True
        self.started_moving   = False
        self.start_time_ros   = None
        self.start_time_wall  = None
        self.cum_dist         = 0.0
        self.last_xy          = None
        self.anchor_xy        = None

    def _pub_loop(self, _evt):
        if rospy.is_shutdown():return
        raw = self._get_raw()
        
        if raw is None:
            stop = Twist(); self.cmd_pub.publish(stop)
            self._last_pub_cmd = stop; self.prev_v = self.prev_w = 0.0; return

        v_raw = raw.linear.x
        w_raw = raw.angular.z

        a = b = g = 1.0
        has_rules = False
        front = left = right = float('nan')
        x = y = theta = ""

        self._init_advisor_if_needed()

        v_cmd = float(v_raw)
        w_cmd = float(w_raw)

        if self.costmap_data is not None:
            try:
                front = self._get_costmap_dist(-30, 31, max_dist=1.2)
                left  = self._get_costmap_dist(15, 101,  max_dist=1.2)
                right = self._get_costmap_dist(-100, -14, max_dist=1.2)
            except Exception as e:
                rospy.logwarn_throttle(1.0, "[SENSOR] read failed: %s", repr(e))
            
        if self.use_fuzzy and not np.isnan(front):
            fw                  = fuzzify_inputs(front, left, right)
            strengths           = infer_strengths(fw, verbose=False)
            a, b, g, has_rules  = defuzz_sugeno(strengths)
            self._apply_advisor(a, b, g, has_rules, front, left, right)
        else: 
            self._apply_advisor(0, 0, 0, False, front, left, right)
        
        w_cmd = np.clip(w_cmd, -self.w_max, self.w_max)

        now_ts = rospy.Time.now().to_sec()
        dt     = max(1e-3, min(0.2, now_ts - self.last_cmd_ts)) 
        self.last_cmd_ts = now_ts

        v_out = self.prev_v + np.clip(v_raw - self.prev_v, -self.dv_max * dt, self.dv_max * dt)
        w_out = self.prev_w + np.clip(w_raw - self.prev_w, -self.dw_max * dt, self.dw_max * dt)
        
        cmd = Twist(); cmd.linear.x = v_out; cmd.angular.z = w_out
        try:
            self.cmd_pub.publish(cmd)
        except rospy.ROSException:
            pass

        self._last_pub_cmd       = cmd
        self.prev_v, self.prev_w = v_out, w_out

        if self.current_pose: x, y, theta = self.current_pose
        self._csv_write(raw, cmd, a, b, g, front, left, right, x, y, theta)

    def _init_advisor_if_needed(self):      
        if not hasattr(self, "_advisor_ready"):
            self._advisor_ready = True
            self.use_advisor = rospy.get_param("~use_advisor", False)
            self.dwa_ns = rospy.get_param("~dwa_ns", "/move_base/DWAPlannerROS")
            
            self.advisor_rate_hz = float(rospy.get_param("~advisor_rate_hz", 3.0)) 
            self.advisor_thres   = float(rospy.get_param("~advisor_update_threshold", 0.05))
            
            self.v_lo, self.v_hi = rospy.get_param("~max_trans_vel_range", [0.2, 0.5])
            self.g_lo, self.g_hi = rospy.get_param("~goal_bias_range",     [10.0, 30.0])
            self.o_lo, self.o_hi = rospy.get_param("~occdist_scale_range", [0.1, 0.8])

            self._a_f = self._b_f = self._g_f = None
            self._lp_k = 0.3
            
            self._dr = None

            try:
                import dynamic_reconfigure.client as _drcli
                if self.use_advisor:
                    self._dr = _drcli.Client(self.dwa_ns, timeout=2.0)
            except Exception: pass
            
            self._last_push_t = 0.0; self._last_cfg = {}
            self._param_keys_list = [
                dict(v="max_vel_x", a="goal_distance_bias", b="occdist_scale"),
                dict(v="max_vel_x", a="path_distance_bias", b="occdist_scale"), 
            ]
            self._param_keys_idx = 0

    def _apply_advisor(self, a, b, g, has_rules, front, left, right):    
        if self._dr is None: return
        
        if not self.use_fuzzy:
            defaults = {
                "max_vel_x"         : 0.5,   
                "min_vel_x"         : 0.2, 
                "goal_distance_bias": 20.0,  
                "path_distance_bias": 10.0,   
                "occdist_scale"     : 0.5   
            }
            need_reset = False
            for k, v in defaults.items():
                if abs(self._last_cfg.get(k, -999) - v) > 1e-4:
                    need_reset = True
                    break
            if need_reset:
                try:
                    self._dr.update_configuration(defaults)
                    self._last_cfg.update(defaults)
                except Exception: pass
            return
        
        def _lp(prev, x, k): return (1-k)*prev + k*x if prev is not None else float(x)
        self._a_f = _lp(self._a_f, a, self._lp_k)
        self._b_f = _lp(self._b_f, b, self._lp_k)
        self._g_f = _lp(self._g_f, g, self._lp_k)

        a_eff, b_eff, g_eff = self._a_f, self._b_f, self._g_f

        if (not has_rules) or (np.isnan(front) or np.isnan(left) or np.isnan(right)):
            a_eff, b_eff, g_eff = 1.0, 1.0, 1.0

        def _lerp(u, lo, hi): return lo + float(max(0.0, min(1.0, u)))*(hi-lo)
        cfg_vals = dict(
            v=_lerp(g_eff, self.v_lo, self.v_hi), 
            a=_lerp(a_eff, self.g_lo, self.g_hi), 
            b=_lerp(b_eff, self.o_lo, self.o_hi), 
        )
        now = rospy.Time.now().to_sec()
        if now - self._last_push_t >= 1.0/max(1e-3, self.advisor_rate_hz):
            keys = self._param_keys_list[self._param_keys_idx]
            to_push = {}
            for tag, val in cfg_vals.items():
                name = keys[tag]
                old  = self._last_cfg.get(name, None)
                if old is None: to_push[name] = float(val)
                else:
                    denom = max(1e-6, abs(old))
                    if abs(val-old)/denom > self.advisor_thres: to_push[name] = float(val)
            if to_push:
                try:
                    self._dr.update_configuration(to_push)
                    self._last_cfg.update(to_push)
                    self._last_push_t = now
                except Exception:
                    if self._param_keys_idx + 1 < len(self._param_keys_list):
                        self._param_keys_idx += 1

    def _odom_cb(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        if not self.goal_active:
            self.anchor_xy = None; self.last_xy = None
            return
        if self.armed_for_timing and not self.started_moving:
            if self.anchor_xy is None:
                self.anchor_xy = (x,y); return
            if math.hypot(x-self.anchor_xy[0], y-self.anchor_xy[1]) >= self.move_start_thresh:
                self.started_moving   = True
                self.armed_for_timing = False
                self.start_time_ros   = rospy.Time.now().to_sec()
                self.start_time_wall  = time.time()
                self.last_xy          = (x,y)
            return
        if self.started_moving and self.last_xy is not None:
            step = math.hypot(x-self.last_xy[0], y-self.last_xy[1])
            if step > 1e-6: self.cum_dist += step
        self.last_xy = (x,y)
        if self.goal and math.hypot(x-self.goal[0], y-self.goal[1]) <= self.goal_thresh:
            self._on_goal_reached()

    def _on_goal_reached(self):
        self.goal_active = self.armed_for_timing = self.started_moving = False

    def _set_use_fuzzy_cb(self, req):
        self.use_fuzzy = bool(req.data)
        return SetBoolResponse(success=True, message="use_fuzzy set")
    
    def _csv_open(self):
        self.log_csv = rospy.get_param("~log_csv", True)
        self.log_dir = rospy.get_param("~log_dir", "/home/jetson/Test_log")
        self.csv_fp, self.csv_writer = None, None
        if not self.log_csv: return
        try:
            if not os.path.exists(self.log_dir): os.makedirs(self.log_dir)
            path = os.path.join(self.log_dir, "fuzzydwa_final_{}.csv".format(time.strftime("%Y%m%d-%H%M%S")))
            
            # csv log 定義
            self.csv_fp = open(path, "wb")
            self.csv_writer = csv.writer(self.csv_fp)
            self.csv_writer.writerow(["wall","sim","v_raw","w_raw","v_out","w_out","alpha","beta","gamma","front","left","right","x","y","theta","cum_dist","use_fuzzy"])
        except Exception: pass

    def _csv_write(self, raw, out, a,b,g, front,left,right, x,y,theta):
        if self.csv_writer:
            try:
                self.csv_writer.writerow([time.time(), rospy.Time.now().to_sec(), getattr(raw.linear,"x",""), getattr(raw.angular,"z",""), getattr(out.linear,"x",""), getattr(out.angular,"z",""), a,b,g, front,left,right, x,y,theta, self.cum_dist, int(self.use_fuzzy)])
            except Exception: pass

    def _close_csv(self):
        if self.csv_fp: self.csv_fp.close()

if __name__ == "__main__":
    try:
        node = FuzzyDWANode()
        rospy.on_shutdown(node._close_csv)
        rospy.on_shutdown(lambda: node.cmd_pub.publish(Twist()))
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
