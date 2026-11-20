#!/usr/bin/env python3
"""MPC pe Jetson pentru Strafer: la fiecare Ts calculeaza traseul pe orizontul urmator si
il trimite ESP32-ului ca plan (prin esp32_bridge).

    /odom (de la esp32_bridge) --> MPC (QP, mpc_core.py) --> /mpc/plan --> ESP32
                                                         --> /mpc/predicted, /mpc/ref (RViz)

ESP32 urmareste planul la 200 Hz, cu corectia PD dupa Pinpoint. MPC-ul se ocupa de ce nu
poate face ESP32: se uita inainte pe orizont (2 s), respecta limitele rotilor, ale
vitezei si ale accelerarii, si aduce robotul pe referinta dupa o abatere.

Punctul de plecare al fiecarui plan (init_from_plan): starea prezisa de planul anterior
la momentul de acum, nu starea masurata. Corectia abaterilor mici o face ESP32-ul (azi:
0.4 cm pe elipsa); daca MPC-ul ar porni din masurare, eroarea ESP32-ului ar deveni la
fiecare pas noul punct de plecare si ar ramane necorectata (in simulare: 1.5 cm in loc
de 0.2 cm). Daca robotul e mai departe de plan decat reset_pos / reset_h, MPC-ul
porneste din masurare.

Siguranta: daca ESP32 iese din stream (abatere, Pinpoint, timeout, cablu), MPC-ul se
opreste si nu mai trimite nimic: altfel puntea ar reintra in stream si robotul ar sari
spre locul unde ar fi trebuit sa fie pe traseu. Pentru o rulare noua se reporneste nodul.
"""

import math
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PoseStamped, Quaternion, Transform, Twist
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import PointCloud2
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from trajectory_msgs.msg import MultiDOFJointTrajectory, MultiDOFJointTrajectoryPoint

from mpc_controller.mpc_core import MpcQP, PlacedRef, TimeGovernor, make_reference, path_ahead, wrap_pi


def yaw_q(yaw):
    q = Quaternion()
    q.z = math.sin(yaw * 0.5)
    q.w = math.cos(yaw * 0.5)
    return q


def stamp_s(st):
    return st.sec + st.nanosec * 1e-9


def to_stamp(t):
    sec = int(math.floor(t))
    return rclpy.time.Time(seconds=sec, nanoseconds=int((t - sec) * 1e9)).to_msg()


class MpcNode(Node):

    def __init__(self):
        super().__init__('mpc_node')
        d = self.declare_parameter
        d('Ts', 0.1)
        d('N', 20)                    # orizontul: N * Ts = 2 s
        d('n_send', 10)               # cate puncte merg la ESP32 (max 10)
        d('solver', 'qpoases')        # sau 'osqp'
        # Referinta, ca la comenzile din firmware: elipsa a b ture mod | cerc r ture mod |
        # linie dx dy du | tine. Lungimi in cm, unghiuri in grade; v cm/s, acc cm/s^2.
        d('traj', 'elipsa')
        d('traj_args', [60.0, 35.0, 1.0, 0.0])
        d('traj_file', '/root/ros2_ws/trasee/suzuka_spline.npy')   # pentru traj 'traseu'
        d('v', 30.0)
        d('acc', 60.0)
        d('start_delay', 1.0)         # s de stat pe loc inainte de traseu
        d('settle', 1.5)              # s de tinut capatul dupa traseu, apoi gata
        d('init_from_plan', True)
        d('reset_pos', 0.05)          # m
        d('reset_h', 0.15)            # rad
        d('odom_timeout', 0.3)        # s
        # Ponderi [x, y, unghi]
        d('q_pos', [40.0, 40.0, 10.0])
        d('q_vel', [1.0, 1.0, 0.3])
        d('r_acc', [0.05, 0.05, 0.01])
        d('r_jerk', [0.2, 0.2, 0.05])
        d('terminal', 5.0)
        # Limite. rpm_max: la 60 % putere (MAX_POWER din firmware) roata ajunge pe la
        # 217 RPM; raman ~27 RPM pentru corectia PD de pe ESP32 (10 cm/s si 15 grd/s).
        d('rpm_max', 190.0)
        d('v_max', 0.6)               # m/s pe axa, cadrul terenului
        d('w_max', 2.5)               # rad/s
        d('a_max', 1.5)               # m/s^2 pe axa (rampa rotilor ~1.6)
        d('alpha_max', 4.0)           # rad/s^2
        # v2: obstacole din lidar (/obstacles, de la obstacle_node). n_obs 0 = ca in v1.
        d('n_obs', 0)                 # semiplane pe pas (0 = fara obstacole)
        d('d_safe', 0.42)             # m: centrul robotului fata de orice punct (0.315 + 10.5 cm)
        d('obs_timeout', 0.5)         # s: obstacole mai vechi -> nu mai planific (ESP32 opreste)
        d('max_detour', 0.9)          # m: ocolire mai lata = blocaj, robotul se opreste in fata
        d('governor', True)           # referinta asteapta robotul ramas in urma
        d('v_lat_max', 0.30)          # m/s, cu obstacole: viteza laterala fata de traseu (ocoliri line)
        d('a_max_obs', 1.0)           # m/s^2 pe axa, cu obstacole (in loc de a_max)
        d('log_file', '')

        g = lambda n: self.get_parameter(n).value
        self.Ts, self.N = float(g('Ts')), int(g('N'))
        self.n_send = min(int(g('n_send')), 10, self.N + 1)
        self.mpc = MpcQP(N=self.N, dt=self.Ts, q_pos=g('q_pos'), q_vel=g('q_vel'),
                         r_acc=g('r_acc'), r_jerk=g('r_jerk'), terminal=float(g('terminal')),
                         rpm_max=float(g('rpm_max')), v_max=float(g('v_max')),
                         w_max=float(g('w_max')),
                         a_max=float(g('a_max_obs')) if int(g('n_obs')) > 0 else float(g('a_max')),
                         v_lat_max=float(g('v_lat_max')) if int(g('n_obs')) > 0 else None,
                         alpha_max=float(g('alpha_max')), solver=g('solver'),
                         n_obs=int(g('n_obs')), d_safe=float(g('d_safe')))
        self.mpc.max_detour = float(g('max_detour'))
        self.n_obs = int(g('n_obs'))
        self.obs_timeout = float(g('obs_timeout'))
        self.obs = None               # (t, puncte M x 2)
        self.gov = TimeGovernor() if bool(g('governor')) else None
        self.blocked_since = None
        args = list(g('traj_args'))
        self.ref_shape = make_reference(g('traj'), args, float(g('v')), float(g('acc')), g('traj_file'))
        self.start_delay, self.settle = float(g('start_delay')), float(g('settle'))
        self.init_from_plan = bool(g('init_from_plan'))
        self.reset_pos, self.reset_h = float(g('reset_pos')), float(g('reset_h'))
        self.odom_timeout = float(g('odom_timeout'))

        self.odom = None              # (t, x, y, h_cont, vx, vy, w) cadrul terenului
        self.h_cont = None
        self.ref = None
        self.t_start = None
        self.plan = None              # (t0, traiectoria (N+1) x 6)
        self.state = 'astept'         # astept -> merg -> gata | oprit
        self.solve_ms = []
        self.resets = 0
        self.esp_status = None
        self.done_at = None           # dupa gata / oprit nodul se inchide (si launch-ul)

        self.log = None
        if g('log_file'):
            self.log = open(g('log_file'), 'w')
            self.log.write('t,tau,mx,my,mh,x0,y0,h0,rx,ry,rh,px,py,ph,pvx,pvy,pw,'
                           'solve_ms,used,rpm,reset,n_obs_pts,slack,blocked,tau_wall\n')

        latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.plan_pub = self.create_publisher(MultiDOFJointTrajectory, '/mpc/plan', 10)
        self.path_pub = self.create_publisher(Path, '/mpc/predicted', 10)
        self.ref_pub = self.create_publisher(PoseStamped, '/mpc/ref', 10)
        self.status_pub = self.create_publisher(String, '/mpc/status', latched)
        self.create_subscription(Odometry, '/odom', self.cb_odom, 20)
        self.create_subscription(String, '/esp32/status', self.cb_esp_status, latched)
        if self.n_obs > 0:
            self.create_subscription(PointCloud2, '/obstacles', self.cb_obs, 5)
        self.timer = self.create_timer(self.Ts, self.step)

        self.get_logger().info(
            'MPC: Ts %.2f s, N %d (%.1f s), %d variabile, solver %s; traseu %s %s, %.0f cm/s, %.1f s'
            % (self.Ts, self.N, self.N * self.Ts, 3 * self.N, g('solver'), g('traj'), args,
               float(g('v')), self.ref_shape.T))
        self.set_status('astept')

    # ------------------------------------------------------------------
    def set_status(self, s):
        self.state = s.split(',')[0]
        self.status_pub.publish(String(data=s))

    def cb_esp_status(self, msg):
        self.esp_status = msg.data
        if msg.data.startswith('stop') and self.state == 'merg':
            self.get_logger().error('ESP32 a iesit din stream (%s): MPC oprit. '
                                    'Reporneste nodul pentru o rulare noua.' % msg.data)
            self.finish('oprit,' + msg.data)

    def cb_obs(self, msg):
        pts = np.frombuffer(bytes(msg.data), np.float32).reshape(-1, 3)[:, :2].astype(float)
        self.obs = (time.time(), pts)

    def cb_odom(self, msg):
        h = 2.0 * math.atan2(msg.pose.pose.orientation.z, msg.pose.pose.orientation.w)
        h = wrap_pi(h)
        self.h_cont = h if self.h_cont is None else self.h_cont + wrap_pi(h - self.h_cont)
        tw = msg.twist.twist
        c, s = math.cos(h), math.sin(h)
        self.odom = (stamp_s(msg.header.stamp), msg.pose.pose.position.x, msg.pose.pose.position.y,
                     self.h_cont, c * tw.linear.x - s * tw.linear.y,
                     s * tw.linear.x + c * tw.linear.y, tw.angular.z)

    # ------------------------------------------------------------------
    def plan_at(self, t):
        """Starea din planul anterior la momentul t (interpolare liniara)."""
        t0, traj = self.plan
        u = (t - t0) / self.Ts
        if u < 0 or u > self.N:
            return None
        k = min(int(u), self.N - 1)
        a = u - k
        return traj[k] + a * (traj[k + 1] - traj[k])

    def step(self):
        if self.state in ('gata', 'oprit'):
            return
        if self.odom is None:
            return
        now = time.time()
        od = self.odom
        if now - od[0] > self.odom_timeout:
            if self.state == 'merg':
                self.get_logger().warn('/odom vechi de %.0f ms: nu trimit plan' % ((now - od[0]) * 1e3),
                                       throttle_duration_sec=1.0)
            return
        if self.esp_status is not None and not self.esp_status.startswith('stream'):
            return    # ESP32 inca nu e in stream (puntea reintra singura la pornire)

        t_meas = od[0]
        meas = np.array(od[1:])
        if self.ref is None:
            self.ref = PlacedRef(self.ref_shape, meas[0], meas[1], meas[2])
            self.t_start = t_meas + self.start_delay
            self.set_status('merg')
            self.get_logger().info('Start de la (%.3f, %.3f, %.1f grd), traseul porneste in %.1f s'
                                   % (meas[0], meas[1], math.degrees(meas[2]), self.start_delay))
        tau_wall = t_meas - self.t_start
        obs = None
        if self.n_obs > 0:
            if self.obs is None or now - self.obs[0] > self.obs_timeout:
                self.get_logger().warn('Obstacole lipsa sau vechi: nu trimit plan (ESP32 se opreste)',
                                       throttle_duration_sec=1.0)
                return
            obs = self.obs[1]
        if self.gov is not None:
            pos = self.plan_at(t_meas) if self.plan is not None else None
            tau = self.gov.step(self.ref, tau_wall, self.Ts, (pos if pos is not None else meas)[:2],
                                hold=self.blocked_since is not None)
        else:
            tau = tau_wall
        if tau > self.ref.T + self.settle:
            self.finish('gata')
            return

        x0, reset = meas, 1
        if self.init_from_plan and self.plan is not None:
            pred = self.plan_at(t_meas)
            if pred is not None and math.hypot(pred[0] - meas[0], pred[1] - meas[1]) < self.reset_pos \
                    and abs(pred[2] - meas[2]) < self.reset_h:
                x0, reset = pred, 0
        if reset and self.plan is not None:
            self.resets += 1
            self.mpc.reset()

        blk = self.ref.block(tau, self.N, self.Ts)
        t0 = time.perf_counter()
        ahead = path_ahead(self.ref, tau, self.N, self.Ts) if obs is not None else None
        traj, _, info = self.mpc.solve(x0, blk, obs, ahead)
        ms = (time.perf_counter() - t0) * 1e3
        self.solve_ms.append(ms)
        if traj is None:
            self.get_logger().error('QP esuat: nu trimit plan (ESP32 se opreste dupa 300 ms)')
            self.plan = None
            return
        if info.get('blocked'):
            if self.blocked_since is None:
                self.blocked_since = now
                self.get_logger().warn('Drum blocat: robotul asteapta in fata obstacolului')
        elif self.blocked_since is not None:
            self.get_logger().info('Drum liber dupa %.1f s' % (now - self.blocked_since))
            self.blocked_since = None
        if ms > 0.8 * self.Ts * 1e3:
            self.get_logger().warn('Rezolvarea a durat %.0f ms (Ts %.0f ms)' % (ms, self.Ts * 1e3))
        self.plan = (t_meas, traj)
        self.publish_plan(t_meas, traj)
        self.publish_debug(t_meas, traj, blk)

        if self.log:
            p = traj[1]
            self.log.write('%.4f,%.3f,%s,%s,%s,%s,%.2f,%s,%.0f,%d,%d,%.4f,%d,%.3f\n' % (
                t_meas, tau, ','.join('%.5f' % v for v in meas[:3]),
                ','.join('%.5f' % v for v in x0[:3]), ','.join('%.5f' % v for v in blk[0, :3]),
                ','.join('%.5f' % v for v in p), ms, info['used'], info.get('rpm_max', 0), reset,
                0 if obs is None else len(obs), info.get('slack', 0.0), int(bool(info.get('blocked'))),
                tau_wall))

    # ------------------------------------------------------------------
    def publish_plan(self, t0, traj):
        msg = MultiDOFJointTrajectory()
        msg.header.stamp = to_stamp(t0)
        msg.header.frame_id = 'odom'
        msg.joint_names = ['base_link']
        for k in range(self.n_send):
            x, y, h, vx, vy, w = traj[k]
            pt = MultiDOFJointTrajectoryPoint()
            tr = Transform()
            tr.translation.x, tr.translation.y = float(x), float(y)
            tr.rotation = yaw_q(h)
            tw = Twist()
            tw.linear.x, tw.linear.y, tw.angular.z = float(vx), float(vy), float(w)
            pt.transforms.append(tr)
            pt.velocities.append(tw)
            pt.accelerations.append(Twist())
            tk = k * self.Ts
            pt.time_from_start = Duration(sec=int(tk), nanosec=int(round((tk - int(tk)) * 1e9)))
            msg.points.append(pt)
        self.plan_pub.publish(msg)

    def publish_debug(self, t0, traj, blk):
        path = Path()
        path.header.stamp = to_stamp(t0)
        path.header.frame_id = 'odom'
        for k, row in enumerate(traj):
            ps = PoseStamped()
            ps.header.frame_id = 'odom'
            ps.header.stamp = to_stamp(t0 + k * self.Ts)
            ps.pose.position.x, ps.pose.position.y = float(row[0]), float(row[1])
            ps.pose.orientation = yaw_q(row[2])
            path.poses.append(ps)
        self.path_pub.publish(path)
        r = PoseStamped()
        r.header = path.header
        r.pose.position.x, r.pose.position.y = float(blk[0, 0]), float(blk[0, 1])
        r.pose.orientation = yaw_q(blk[0, 2])
        self.ref_pub.publish(r)

    def finish(self, why):
        if self.state in ('gata', 'oprit'):
            return
        self.set_status(why)
        if self.solve_ms:
            s = np.array(self.solve_ms)
            self.get_logger().info('MPC %s: %d planuri, rezolvare mediana %.1f ms, max %.1f ms, '
                                   'porniri din masurare %d' % (why, len(s), np.median(s), s.max(), self.resets))
        if self.log:
            self.log.flush()
        self.done_at = time.time() + 1.0


def main(args=None):
    rclpy.init(args=args)
    node = MpcNode()
    try:
        while rclpy.ok() and (node.done_at is None or time.time() < node.done_at):
            rclpy.spin_once(node, timeout_sec=0.05)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node.log:
            node.log.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
