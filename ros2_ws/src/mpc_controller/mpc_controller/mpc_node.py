#!/usr/bin/env python3
"""NMPC pentru sasiu mecanum, bucla exterioara a controlului in cascada.

Ce s-a schimbat fata de versiunea diferentiala
----------------------------------------------
Vechiul model avea intrari la nivel de FORTA si o dinamica de tip dublu
integrator, pentru ca MPC-ul comanda direct puterea motoarelor:

    v1' = (u1 + u2) cos(th)      u in [-2.6, 2.6], doua motoare cuplate
    w'  = alfa*u1 - beta*u2

Acum ESP32-ul inchide o bucla PID de viteza pe fiecare roata, deci planta
vazuta de MPC nu mai e la nivel de forta, ci de VITEZA. Intrarile devin
comenzi de twist, iar dinamica se reduce la cinematica plus intarzierea buclei
interioare:

    x'  = vx cos(th) - vy sin(th)
    y'  = vx sin(th) + vy cos(th)
    th' = wz
    vx' = (vx_cmd - vx) / tau_v      <- lag de ordinul 1 al PID-ului de viteza
    vy' = (vy_cmd - vy) / tau_v
    wz' = (wz_cmd - wz) / tau_w

Sasiul e holonom, deci vy e o intrare independenta - directia de deplasare nu
mai e legata de orientare. Asta inseamna si ca traiectoria de referinta veche
NU mai e valida: fusese generata pentru un model nonholonom, unde theta era
determinat de directia vitezei.

De ce 3 variabile de decizie si nu 4
-------------------------------------
Mecanum are 4 roti pentru 3 grade de libertate. Daca ai lua vitezele rotilor ca
variabile de decizie, solverul ar avea la dispozitie o directie in plus in
spatiul nul - una care corespunde patinarii rolelor una impotriva alteia. Ar
gasi solutii care arata bine in cost, dar pe care sasiul nu le poate executa.
Asa ca optimizam twist-ul (3 variabile) si impunem limitele rotilor ca 4
constrangeri liniare prin cinematica inversa.
"""

import math
import os
import threading
import time

import casadi as cas
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from scipy.io import loadmat

from robot_core.mecanum import MecanumKinematics


class MecanumNMPC(Node):

    def __init__(self):
        super().__init__('mpc_node')

        # ---------------- Parametri ----------------
        self.declare_parameter('Ts', 0.1)
        self.declare_parameter('N', 10)
        self.declare_parameter('wheel_radius', 0.048)
        self.declare_parameter('lx', 0.10)
        self.declare_parameter('ly', 0.10)
        self.declare_parameter('wheel_speed_max', 32.6)
        self.declare_parameter('tau_v', 0.15)   # DE MASURAT, vezi README
        self.declare_parameter('tau_w', 0.15)
        self.declare_parameter('trajectory_file', '')
        self.declare_parameter('max_solve_time', 0.0)  # 0 = 80% din Ts
        self.declare_parameter('Q', [200.0, 200.0, 400.0, 5.0, 5.0, 5.0])
        self.declare_parameter('R', [1.0, 1.0, 1.0])
        self.declare_parameter('P_scale', 5.0)

        p = self.get_parameter
        self.Ts = float(p('Ts').value)
        self.N = int(p('N').value)
        self.tau_v = float(p('tau_v').value)
        self.tau_w = float(p('tau_w').value)
        self.wheel_speed_max = float(p('wheel_speed_max').value)
        self.kin = MecanumKinematics(
            p('wheel_radius').value, p('lx').value, p('ly').value
        )

        self.nx, self.nu = 6, 3

        max_solve = float(p('max_solve_time').value) or 0.8 * self.Ts
        self.max_solve_time = max_solve

        self.load_reference()
        self.build_dynamics()
        self.build_opti()

        # ---------------- Stare ----------------
        self.lock = threading.Lock()
        self.state = None
        self.ref_index = 0
        self.u_warm = np.zeros((self.nu, self.N))
        self.x_warm = np.zeros((self.nx, self.N))
        self.overruns = 0

        # ---------------- ROS ----------------
        self.create_subscription(Odometry, '/odom', self.cb_odom, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.curr_pose_pub = self.create_publisher(Pose, '/curr_pose', 10)
        self.ref_pose_pub = self.create_publisher(Pose, '/ref_pose', 10)

        self.timer = self.create_timer(self.Ts, self.control_loop)
        self.get_logger().info(
            f"NMPC mecanum pornit: Ts={self.Ts}s, N={self.N}, "
            f"{(self.nx + self.nu) * self.N} variabile de decizie"
        )

    # ------------------------------------------------------------------
    def load_reference(self):
        traj = self.get_parameter('trajectory_file').value
        if not traj:
            traj = os.path.join(
                get_package_share_directory('mpc_controller'),
                'data', 'Trajectory_data_8.mat',
            )
        data = loadmat(traj)
        self.ref = data['x_aux'][:, 1:]
        self.steps = self.ref.shape[1]

        mat_ts = float(data['Ts']) if 'Ts' in data else None
        if mat_ts is not None and abs(mat_ts - self.Ts) > 1e-9:
            self.get_logger().warn(
                f"Traiectoria a fost generata cu Ts={mat_ts}s, dar MPC-ul ruleaza "
                f"la Ts={self.Ts}s. Reesantioneaza referinta, altfel robotul o va "
                f"parcurge de {mat_ts / self.Ts:.1f}x mai repede decat s-a intentionat."
            )
        self.get_logger().warn(
            "Referinta incarcata a fost generata pentru sasiul DIFERENTIAL vechi, "
            "unde theta era legat de directia vitezei. Pe mecanum orientarea e un "
            "grad de libertate independent - regenereaza traiectoria pentru modelul "
            "holonom inainte sa te astepti la o urmarire buna."
        )

    # ------------------------------------------------------------------
    def build_dynamics(self):
        x, y, th = cas.MX.sym('x'), cas.MX.sym('y'), cas.MX.sym('th')
        vx, vy, wz = cas.MX.sym('vx'), cas.MX.sym('vy'), cas.MX.sym('wz')
        ux, uy, uw = cas.MX.sym('ux'), cas.MX.sym('uy'), cas.MX.sym('uw')

        state = cas.vertcat(x, y, th, vx, vy, wz)
        ctrl = cas.vertcat(ux, uy, uw)

        dyn = cas.vertcat(
            vx * cas.cos(th) - vy * cas.sin(th),
            vx * cas.sin(th) + vy * cas.cos(th),
            wz,
            (ux - vx) / self.tau_v,
            (uy - vy) / self.tau_v,
            (uw - wz) / self.tau_w,
        )

        ode = {'x': state, 'p': ctrl, 'ode': dyn}
        self.F = cas.integrator('F', 'rk', ode, 0, self.Ts)

    # ------------------------------------------------------------------
    def build_opti(self):
        N, nx, nu = self.N, self.nx, self.nu
        opti = cas.Opti()

        x_v = opti.variable(nx, N)
        u_v = opti.variable(nu, N)
        x_ref = opti.parameter(nx, N)
        x0 = opti.parameter(nx, 1)

        Q = np.diag(self.get_parameter('Q').value)
        R = np.diag(self.get_parameter('R').value)
        P = float(self.get_parameter('P_scale').value) * Q

        obj = 0
        for i in range(N - 1):
            e = x_v[:, i] - x_ref[:, i]
            obj += e.T @ Q @ e
            du = u_v[:, i + 1] - u_v[:, i]
            obj += du.T @ R @ du
        e_N = x_v[:, -1] - x_ref[:, -1]
        obj += e_N.T @ P @ e_N
        opti.minimize(obj)

        # Dinamica
        opti.subject_to(x_v[:, 0] == self.F(x0=x0, p=u_v[:, 0])['xf'])
        for i in range(1, N):
            opti.subject_to(x_v[:, i] == self.F(x0=x_v[:, i - 1], p=u_v[:, i])['xf'])

        # Limitele rotilor, ca 4 constrangeri liniare pe twist. NU se pun
        # margini separate pe vx/vy/wz: o combinatie de inainte + strafe +
        # rotatie satureaza o roata mult inainte ca oricare componenta luata
        # separat sa-si atinga maximul.
        M = cas.DM(self.kin.M)
        for i in range(N):
            w_i = M @ u_v[:, i]
            opti.subject_to(opti.bounded(-self.wheel_speed_max, w_i, self.wheel_speed_max))

        opti.solver('ipopt', {'expand': True}, {
            'print_level': 0,
            'sb': 'yes',
            'max_iter': 60,
            'max_cpu_time': self.max_solve_time,
            'warm_start_init_point': 'yes',
            'tol': 1e-4,
            'acceptable_tol': 1e-3,
        })

        self.opti, self.x_v, self.u_v = opti, x_v, u_v
        self.x_ref, self.x0 = x_ref, x0

    # ------------------------------------------------------------------
    def cb_odom(self, msg: Odometry):
        q = msg.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        with self.lock:
            self.state = np.array([
                msg.pose.pose.position.x,
                msg.pose.pose.position.y,
                yaw,
                msg.twist.twist.linear.x,
                msg.twist.twist.linear.y,
                msg.twist.twist.angular.z,
            ])

    # ------------------------------------------------------------------
    def send_twist(self, vx=0.0, vy=0.0, wz=0.0):
        cmd = Twist()
        cmd.linear.x = float(vx)
        cmd.linear.y = float(vy)
        cmd.angular.z = float(wz)
        self.cmd_pub.publish(cmd)

    # ------------------------------------------------------------------
    def control_loop(self):
        with self.lock:
            state = None if self.state is None else self.state.copy()

        if state is None:
            return

        if self.ref_index + self.N >= self.steps:
            self.get_logger().info("Referinta terminata")
            self.send_twist()
            return

        x0_val = state.reshape(self.nx, 1)
        ref_block = self.ref[:, self.ref_index:self.ref_index + self.N]

        try:
            self.opti.set_initial(self.u_v, self.u_warm)
            self.opti.set_initial(self.x_v, self.x_warm)
            self.opti.set_value(self.x0, x0_val)
            self.opti.set_value(self.x_ref, ref_block)

            t0 = time.perf_counter()
            sol = self.opti.solve()
            dt = time.perf_counter() - t0

            u_full = sol.value(self.u_v)
            u = u_full[:, 0]
            self.send_twist(*u)
            self.ref_index += 1

            # Shift warm start: solutia de la pasul k e o prezicere foarte buna
            # pentru pasul k+1, decalata cu o pozitie. Conteaza mult mai mult
            # acum decat inainte, pentru ca N e mai mare.
            self.u_warm = np.roll(u_full, -1, axis=1)
            self.u_warm[:, -1] = u_full[:, -1]
            x_full = sol.value(self.x_v)
            self.x_warm = np.roll(x_full, -1, axis=1)
            self.x_warm[:, -1] = x_full[:, -1]

            if dt > self.Ts:
                self.overruns += 1
                self.get_logger().warn(
                    f"Solve-ul a durat {dt * 1000:.0f} ms > Ts={self.Ts * 1000:.0f} ms "
                    f"(depasirea nr. {self.overruns}). Micsoreaza N sau mareste Ts."
                )
            else:
                self.get_logger().debug(f"solve {dt * 1000:.1f} ms, pas {self.ref_index}")

            self.publish_debug(state, ref_block)

        except Exception as exc:
            # Un solve esuat NU trebuie sa lase ultima comanda activa - inertia
            # ar duce robotul mai departe orbeste.
            self.get_logger().error(f"NMPC a esuat: {exc}")
            self.send_twist()

    # ------------------------------------------------------------------
    def publish_debug(self, state, ref_block):
        curr = Pose()
        curr.position.x = float(state[0])
        curr.position.y = float(state[1])
        curr.orientation.z = math.sin(state[2] / 2.0)
        curr.orientation.w = math.cos(state[2] / 2.0)
        self.curr_pose_pub.publish(curr)

        ref = Pose()
        ref.position.x = float(ref_block[0, 0])
        ref.position.y = float(ref_block[1, 0])
        ref.orientation.z = math.sin(float(ref_block[2, 0]) / 2.0)
        ref.orientation.w = math.cos(float(ref_block[2, 0]) / 2.0)
        self.ref_pose_pub.publish(ref)


def main(args=None):
    rclpy.init(args=args)
    node = MecanumNMPC()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.send_twist()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
