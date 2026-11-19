#!/usr/bin/env python3
"""Obstacolele din lidar pentru MPC si stratul de siguranta (v2).

    /scan (RPLIDAR, ~8 Hz) + /odom --> puncte in teren --> /obstacles (PointCloud2, odom)
                                   \\-> siguranta     --> /safety/state ("ok,..." / "stop,...")

- Fiecare punct al scanarii e pus in teren dupa pozitia robotului de la momentul lui
  (scanarea dureaza ~0.13 s; la 30 cm/s robotul se muta ~4 cm intre primul si ultimul punct).
- Punctele care cad pe robot se scot; se pastreaza cele pana la keep_radius, cate unul
  pe celula de voxel x voxel.
- Siguranta: daca vreun punct intra in dreptunghiul robotului (marit cu safety_margin)
  mutat cu viteza de acum pe urmatoarele safety_horizon secunde -> "stop". Puntea trimite
  atunci STOP la ESP32. Fara mesaj nou de la nodul asta, puntea opreste si ea (lidar cazut).
"""

import math
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from std_msgs.msg import String

from mpc_controller import obstacles as O


def stamp_s(st):
    return st.sec + st.nanosec * 1e-9


def cloud(points, stamp, frame):
    msg = PointCloud2()
    msg.header.stamp = stamp
    msg.header.frame_id = frame
    msg.height, msg.width = 1, len(points)
    msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                  for i, n in enumerate('xyz')]
    msg.is_bigendian = False
    msg.point_step, msg.row_step = 12, 12 * len(points)
    msg.is_dense = True
    xyz = np.zeros((len(points), 3), np.float32)
    if len(points):
        xyz[:, :2] = points
    msg.data = xyz.tobytes()
    return msg


class ObstacleNode(Node):

    def __init__(self):
        super().__init__('obstacle_node')
        d = self.declare_parameter
        d('laser_yaw', 0.0)          # rad: unghiul laserului fata de fata robotului (de calibrat)
        d('laser_flip', False)       # unghiurile laserului cresc in sens orar
        d('r_max', 3.0)              # m: mai departe nu ne intereseaza
        d('keep_radius', 2.5)        # m fata de robot, pentru MPC
        d('voxel', 0.05)             # m
        d('self_margin', 0.03)       # m in jurul robotului: puncte ignorate (robotul insusi)
        d('safety_horizon', 0.3)     # s
        d('safety_margin', 0.03)     # m
        d('isolated_radius', 0.05)   # m: un punct cu mai putin de isolated_min vecini la atat
        d('isolated_min', 2)         # e zgomot si se ignora (si pentru siguranta)
        d('ignore_behind', 0.25)     # m: in spate (opus mersului), mai departe de marginea
                                     # robotului decat atat -> nu merge la MPC (-1 = toate)
        d('odom_frame', 'odom')
        d('log_file', '')
        g = lambda n: self.get_parameter(n).value
        self.laser_yaw, self.laser_flip = float(g('laser_yaw')), bool(g('laser_flip'))
        self.r_max, self.keep = float(g('r_max')), float(g('keep_radius'))
        self.vox, self.self_margin = float(g('voxel')), float(g('self_margin'))
        self.s_hor, self.s_marg = float(g('safety_horizon')), float(g('safety_margin'))
        self.frame = g('odom_frame')
        self.ignore_behind = float(g('ignore_behind'))
        self.iso_r, self.iso_n = float(g('isolated_radius')), int(g('isolated_min'))
        self.n_iso = 0

        self.hist = O.PoseHistory()
        self.vel = (0.0, 0.0, 0.0)    # in cadrul terenului
        self.n_scan = 0
        self.ms = []
        self.log = None
        self.snap = []                # (t, x, y, h robot, puncte) pentru NUME_obs.npz
        self.snap_path = None
        if g('log_file'):
            self.snap_path = g('log_file').rsplit('.', 1)[0] + '.npz'
            self.log = open(g('log_file'), 'w')
            self.log.write('t,n_pts,n_obs,dmin_edge,hit,ms\n')

        self.obs_pub = self.create_publisher(PointCloud2, '/obstacles', 5)
        self.safe_pub = self.create_publisher(String, '/safety/state', 10)
        self.create_subscription(Odometry, '/odom', self.cb_odom, 50)
        self.create_subscription(LaserScan, '/scan', self.cb_scan, qos_profile_sensor_data)
        self.get_logger().info('Obstacole: laser_yaw %.1f grd, flip %s, siguranta %.2f s + %.0f cm'
                               % (math.degrees(self.laser_yaw), self.laser_flip, self.s_hor,
                                  self.s_marg * 100))

    def cb_odom(self, msg):
        q = msg.pose.pose.orientation
        h = 2.0 * math.atan2(q.z, q.w)
        self.hist.add(stamp_s(msg.header.stamp), msg.pose.pose.position.x,
                      msg.pose.pose.position.y, h)
        tw = msg.twist.twist                      # cadrul robotului (ROS)
        c, s = math.cos(h), math.sin(h)
        self.vel = (c * tw.linear.x - s * tw.linear.y, s * tw.linear.x + c * tw.linear.y,
                    tw.angular.z)

    def cb_scan(self, msg):
        t0 = time.perf_counter()
        xy, idx = O.scan_points(msg.ranges, msg.angle_min, msg.angle_increment,
                                self.laser_yaw, self.laser_flip, max(msg.range_min, 0.10),
                                min(msg.range_max, self.r_max))
        xy, keep = O.remove_self(xy, self.self_margin)
        idx = idx[keep]
        xy, keep = O.remove_isolated(xy, self.iso_r, self.iso_n)
        self.n_iso += int((~keep).sum())
        idx = idx[keep]
        n_pts = len(xy)

        # Siguranta, in cadrul robotului (cu pozitia de acum); vede toate punctele
        pose_now = self.hist.at([self.hist.t[-1]])[0] if self.hist.t else None
        vb = (0.0, 0.0)
        if pose_now is not None:
            c, s = math.cos(pose_now[2]), math.sin(pose_now[2])
            vb = (c * self.vel[0] + s * self.vel[1], -s * self.vel[0] + c * self.vel[1])
            hit, dmin = O.swept_hit(xy, vb, self.vel[2], self.s_hor, 0.05, self.s_marg)
        else:
            hit, dmin = O.swept_hit(xy, (0.0, 0.0), 0.0, self.s_hor, 0.05, self.s_marg)
        self.safe_pub.publish(String(data='%s,%.3f' % ('stop' if hit else 'ok', dmin)))
        if hit:
            self.get_logger().warn('SIGURANTA: obstacol in calea robotului (%.0f cm de margine)'
                                   % (dmin * 100), throttle_duration_sec=0.5)

        # Obstacolele pentru MPC, in teren
        n_obs = 0
        if self.hist.t and n_pts:
            ts = stamp_s(msg.header.stamp) + idx * msg.time_increment
            field = O.to_field(xy, self.hist.at(ts))
            near = (np.hypot(xy[:, 0], xy[:, 1]) < self.keep) & O.drop_behind(xy, vb, self.ignore_behind)
            pts = O.voxel(field[near], self.vox)
            n_obs = len(pts)
            self.obs_pub.publish(cloud(pts, msg.header.stamp, self.frame))
            if self.snap_path:
                self.snap.append((stamp_s(msg.header.stamp), pose_now, pts.astype(np.float32)))
        ms = (time.perf_counter() - t0) * 1e3
        self.ms.append(ms)
        self.n_scan += 1
        if self.log:
            self.log.write('%.4f,%d,%d,%.3f,%d,%.2f\n' % (stamp_s(msg.header.stamp), n_pts, n_obs,
                                                          dmin, int(hit), ms))
        if self.n_scan % 40 == 0:
            self.get_logger().info('%d scanari, %d puncte, %d obstacole pentru MPC, %.1f ms/scanare, '
                                   '%d puncte izolate ignorate' % (self.n_scan, n_pts, n_obs,
                                                                  float(np.median(self.ms[-40:])), self.n_iso))


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node.log:
            node.log.close()
        if node.snap_path and node.snap:
            np.savez(node.snap_path, t=np.array([a[0] for a in node.snap]),
                     pose=np.array([a[1] for a in node.snap], dtype=object),
                     pts=np.array([a[2] for a in node.snap], dtype=object))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
